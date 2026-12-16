#include "chassis_drive.h"
#include "Emm_V5.h"
#include "PID_Mod.h"
#include "imu_filter.h"
#include "bmi088.h"
#include "math.h"
#include "FreeRTOS.h"
#include "task.h"

//静态存储期变量由启动代码清零；初值在 contract_Init() 中显式赋值
__IO ChassisDrive_t chassisDrive;		//底盘里程计与运动学状态
__IO ChassisMotor_t chassisMotor[CHASSIS_MOTOR_NUM];	//四台电机的反馈槽位

/*---- 姿态环 PID 实例 ----*/
//四轮闭环在驱动器内部完成，MCU 只做底盘级姿态修正：yaw 误差叠加到 w
//⚠ 调度器启动前不调用 PID_Calculate()，避免 xTaskGetTickCount() 未就绪
static PID_TypeDef s_yawPid;			//航向姿态环 PID 实例
static uint16_t s_zuptCnt;				//静止冻结计数：达到门限则停止航向积分
static uint16_t s_slipHold;				//打滑退让剩余拍数：>0 时横移分量减半
static float    s_z1p;					//MMAC 模型+（b=+1）状态1：估计角速度(°/s)
static float    s_z2p;					//MMAC 模型+ 状态2：估计扰动(°/s)
static float    s_z1m;					//MMAC 模型−（b=−1）状态1：估计角速度(°/s)
static float    s_z2m;					//MMAC 模型− 状态2：估计扰动(°/s)
static float    s_Ep;					//模型+ 的预测误差低通(°/s)
static float    s_Em;					//模型− 的预测误差低通(°/s)
static uint8_t  s_mmacSel;				//当前选中的模型：1 = +，0 = −
static uint16_t s_mmacWinCnt;			//负模型连续占优的拍数：够久才真正切换
static float    s_esoU;					//上一拍实际下发角速度(°/s)：两个 ESO 共用的模型输入

/* 轮子方向符号表：索引同轮序，-1 = 该轮装反（下发与反馈同时取反） */
static const float s_wheelSign[CHASSIS_MOTOR_NUM] = {
	CHASSIS_WHEEL_SIGN_FL,	//左前
	CHASSIS_WHEEL_SIGN_FR,	//右前
	CHASSIS_WHEEL_SIGN_RL,	//左后
	CHASSIS_WHEEL_SIGN_RR	//右后
};

static uint8_t s_wheelTxIdx;	//启动窗口内的逐轮放行下标
static uint8_t s_brakeTxIdx;	//停机逐轮放行下标

#define YAW_PID_KP			(80.0f)		//姿态环比例增益：误差 >7° 时制动曲线已占主导，本项只管最后几度，取小以免带滞后时来回摆
#define YAW_PID_KI			(0.0f)		//姿态环积分增益（当前未启用）
#define YAW_PID_KD			(2000.0f)	//姿态环微分增益：按测量值微分，约合 1.0×(°/s) 速率阻尼，吃掉到位段的回摆
#define YAW_PID_OUT_MAX		(2400.0f)	//角速度上限(0.1度/s 单位) = 240°/s ≈ 224 RPM，也是制动曲线的封顶
#define YAW_BRAKE_DEG_S2	(110.0f)	//转向制动曲线角减速度(度/s²)：按实车可达角速度整定（实测命令 235°/s 只转出 130°/s，麦轮原地转打滑约 45%）
#define YAW_FINE_DEG		(20.0f)		//末段蠕行区(度)：须覆盖实测超调量(约 13~15°)，否则该段仍按开方曲线冲过去
#define YAW_FINE_DEG_S		(15.0f)		//末段蠕行允许角速度(度/s)：降到位速度，轮子才来得及在窗口内停住
#define YAW_STRAFE_FIX_MAX	(400.0f)	//纯横移时的航向修正上限(0.1度/s)=40°/s：26 时压不住扰动（实测 YAW 仍爬到 115），放宽到 40
#define YAW_STRAFE_FIX_ENABLE	(1)		//1 = 横移期间也纠航向（受 YAW_STRAFE_FIX_MAX 限幅，航向有界）；0 = 屏蔽（无反馈，偏差会累积，只作短测）
#define YAW_SLIP_ENABLE		(1)			//1 = 横移判滑退让（偏差判据 + 比例退让）；0 = 关闭
#define YAW_SLIP_RATE_DEG	(8.0f)		//横移甩尾判据：|实测−指令| 角速度超过此值(°/s)即判滑
#define YAW_SLIP_HOLD_MS	(150u)		//打滑退让保持时间(ms)
#define YAW_SLIP_GAIN		(0.6f)		//退让期间横移分量的下限比例
#define YAW_STRAFE_SLOW_DEG	(4.0f)		//横移退让起点(°)：航向误差超过它开始降横移速度
#define YAW_STRAFE_STOP_DEG	(20.0f)		//横移退让终点(°)：误差到这里降到最小横移比例
#define YAW_STRAFE_SLOW_MIN	(0.35f)		//横移退让下限：再多也只是这个比例，不至于完全停住
#define YAW_STRAFE_FB_SCALE	(0.8f)		//横移期间反馈部分的缩放：小误差时修正太猛会打滑
#define YAW_MMAC_WO			(6.0f)		//MMAC 两个 ESO 的带宽(rad/s)：L1=2ωo、L2=ωo²
#define YAW_MMAC_TAU_S		(0.1f)		//车体角速度对差速的一阶惯性时间(s)
#define YAW_MMAC_MAX		(20.0f)		//扰动估计上限(°/s)
#define YAW_MMAC_BETA		(5.0f)		//模型优度指标低通带宽(rad/s)：|预测误差| 的低通
#define YAW_MMAC_HYST		(0.5f)		//模型切换滞回(°/s)：优度差超过此值才换，防抖
#define YAW_MMAC_POOR		(2.0f)		//正模型"明显对不上"的门槛(°/s)：低于它不允许切到负模型
#define YAW_MMAC_DWELL		(40u)		//负模型须连续占优的拍数(40×5ms=200ms)才真正切换

/*---- 内部换算 ----*/

/**
 * @brief  底盘线速度(mm/s) → 轮子转速(RPM)
 * @param  v_mm_s 轮子线速度(mm/s)
 * @retval 转速(RPM)，带符号
 * @note   周长 = π × 直径；转速 = 线速度 / 周长 × 60 × 减速比
 * @author camelliahm
 */
static int16_t chassis_VelToRpm(float v_mm_s)
{
	float circumference = 3.14159265f * CHASSIS_WHEEL_DIAMETER_MM;
	float rpm           = (v_mm_s / circumference) * 60.0f * CHASSIS_GEAR_RATIO;

	//限幅：防止逆解算出的极端值打爆电机
	if (rpm >  (float)CHASSIS_DRIVE_VEL_MAX_RPM) { rpm =  (float)CHASSIS_DRIVE_VEL_MAX_RPM; }
	if (rpm < -(float)CHASSIS_DRIVE_VEL_MAX_RPM) { rpm = -(float)CHASSIS_DRIVE_VEL_MAX_RPM; }

	return (int16_t)rpm;
}

/**
 * @brief  轮子转速(RPM) → 轮子线速度(mm/s)
 * @param  rpm 转速(RPM)，带符号
 * @retval 线速度(mm/s)
 * @author camelliahm
 */
static float chassis_RpmToVel(int16_t rpm)
{
	float circumference = 3.14159265f * CHASSIS_WHEEL_DIAMETER_MM;

	return ((float)rpm / CHASSIS_GEAR_RATIO) * circumference / 60.0f;
}

/*---- 四台电机的动作与上报 ----*/

/**
 * @brief  向四台驱动器广播一条"无参数"动作命令
 * @param  action 序号 0=断使能 1=使能 2=立即停止
 * @note   必须整段包在 can_TxLock/Unlock 内：Emm_V5_* 用的是
 *         文件级 static 缓冲，跨任务并发会互相覆盖
 * @author camelliahm
 */
void chassis_DriveBroadcast(uint8_t action)
{
	uint8_t i;
	uint8_t addr;

	can_TxLock();
	can_SetTxGapUs(CAN_CMD_GAP_US);		//一次性命令，给驱动器留解析余量
	for (i = 0; i < CHASSIS_MOTOR_NUM; i++)
	{
		addr = (uint8_t)(CHASSIS_ADDR_MOTOR_BASE + i);

		if (action == 2)
		{
			Emm_V5_Stop_Now(addr, false);
		}
		else
		{
			Emm_V5_En_Control(addr, (action == 1) ? true : false, false);
		}
	}
	can_SetTxGapUs(0u);
	can_TxUnlock();
}

/**
 * @brief  向一台驱动器下发零速（软停），由驱动器按 acc 斜率自行减速
 * @note   Emm_V5_Vel_Control 的 vel=0 是合法命令，效果是"目标速度 0"而非急停；
 *         与 chassis_DriveBroadcast(2)（Stop_Now 立即停止）区分。
 *         逐轮放行：每调用一次只停一台，四拍走完整圈（与启动窗口同一套路数），
 *         不给总线制造四帧突发。BRAKING 期间控制环逐周期调用本函数，天然轮询；
 *         单次调用只停一轮，调用方须连发够 CHASSIS_MOTOR_NUM 次才能覆盖四轮
 * @author camelliahm
 */
void chassis_BrakeWheels(void)
{
	uint8_t addr;

	addr = (uint8_t)(CHASSIS_ADDR_MOTOR_BASE + s_brakeTxIdx);
	s_brakeTxIdx = (uint8_t)((s_brakeTxIdx + 1u) % CHASSIS_MOTOR_NUM);

	can_TxLock();
	Emm_V5_Vel_Control(addr, 0, 0, CHASSIS_DRIVE_ACC_DEFAULT, false);
	can_TxUnlock();
}

/**
 * @brief  打开四台驱动器的定时上报（掉线检测与停稳判断的依据）
 * @note   上报周期 CHASSIS_FB_PERIOD_MS，4 台合计约 200 帧/s，
 *         在 500 kbit/s 总线上约占 5% 带宽
 * @author camelliahm
 */
void chassis_EnableFeedback(void)
{
	uint8_t i;

	can_TxLock();
	can_SetTxGapUs(CAN_CMD_GAP_US);		//一次性命令，给驱动器留解析余量
	for (i = 0; i < CHASSIS_MOTOR_NUM; i++)
	{
		Emm_V5_Auto_Return_Sys_Params_Timed((uint8_t)(CHASSIS_ADDR_MOTOR_BASE + i),
											S_VEL,
											CHASSIS_FB_PERIOD_MS);
	}
	can_SetTxGapUs(0u);
	can_TxUnlock();
}

/**
 * @brief  把所有电机心跳重置为"现在"并清在线标志
 * @note   进入 READY 时调用：给每台电机一个完整的超时窗口等第一帧上报。
 *         online 只由收帧置位，窗口内保持 0 —— 屏幕位图从 0000 起步，
 *         收到帧的台逐位点亮
 * @author camelliahm
 */
void chassis_ResetHeartbeat(void)
{
	uint32_t now = xTaskGetTickCount();
	uint8_t  i;

	for (i = 0; i < CHASSIS_MOTOR_NUM; i++)
	{
		chassisMotor[i].online   = 0;
		chassisMotor[i].lastTick = now;
	}
}

/**
 * @brief  清全部在线标志
 * @note   进入 IDLE（未使能）时调用：此时不该期待任何反馈
 * @author camelliahm
 */
void chassis_ClearOnline(void)
{
	uint8_t i;

	for (i = 0; i < CHASSIS_MOTOR_NUM; i++)
	{
		chassisMotor[i].online = 0;
	}
}

/*---- 反馈处理 ----*/

/**
 * @brief  解析电机反馈帧
 * @param  idx 电机序号 0~3
 * @param  f   收到的帧
 * @note   Data[0] 为信息功能码，与读取命令的功能码相同：
 *           0x35 = S_VEL 实时转速（2 字节，有符号）
 *           0x36 = S_CPOS 实时位置（4 字节，有符号）
 *           0x3A = S_FLAG 状态标志位（1 字节）
 *         ⚠ 0x35 / 0x36 的回包可能是"符号 + 数据"（手册写法）也可能是纯数据，
 *           本函数按 DLC 兼容两种；解析错会让里程计不动，直线段永远走不到头
 * @author camelliahm
 */
void chassis_HandleFeedback(uint8_t idx, const CAN_Frame_t *f)
{
	volatile ChassisMotor_t *m = &chassisMotor[idx];

	m->lastTick = xTaskGetTickCount();
	m->online   = 1;
	m->rxCount++;

	switch (f->Data[0])
	{
	case 0x35:	//S_VEL 实时转速
		/* ZDT 手册的回包是"符号 + 高字节 + 低字节"（符号 00 = 正、非 0 = 负），
		 * 但实车 CAN 帧可能省略符号位。按 DLC 兼容两种：>=4 视为带符号位，
		 * ==3 视为两字节补码。⚠ 里程计与停稳判据都吃这个值，解析错会导致走不完 */
		if (f->DLC >= 4u)
		{
			int16_t v = (int16_t)(((uint16_t)f->Data[2] << 8) | (uint16_t)f->Data[3]);

			if (f->Data[1] != 0u)
			{
				v = (int16_t)(-v);
			}

			m->vel = (s_wheelSign[idx] < 0.0f) ? (int16_t)(-v) : v;
		}
		else if (f->DLC >= 3u)
		{
			int16_t v = (int16_t)(((uint16_t)f->Data[1] << 8) | (uint16_t)f->Data[2]);

			m->vel = (s_wheelSign[idx] < 0.0f) ? (int16_t)(-v) : v;
		}
		break;

	case 0x36:	//S_CPOS 实时位置
		if (f->DLC >= 6u)
		{
			int32_t p = (int32_t)(((uint32_t)f->Data[2] << 24) |
								  ((uint32_t)f->Data[3] << 16) |
								  ((uint32_t)f->Data[4] <<  8) |
								   (uint32_t)f->Data[5]);

			if (f->Data[1] != 0u)
			{
				p = -p;
			}

			m->pos = (s_wheelSign[idx] < 0.0f) ? -p : p;
		}
		else if (f->DLC >= 5u)
		{
			int32_t p = (int32_t)(((uint32_t)f->Data[1] << 24) |
								  ((uint32_t)f->Data[2] << 16) |
								  ((uint32_t)f->Data[3] <<  8) |
								   (uint32_t)f->Data[4]);

			m->pos = (s_wheelSign[idx] < 0.0f) ? -p : p;
		}
		break;

	case 0x3A:	//S_FLAG 状态标志位
		if (f->DLC >= 2)
		{
			m->flag = f->Data[1];
		}
		break;

	default:
		break;
	}
}

/*---- 周期任务 ----*/

/**
 * @brief  反馈看门狗：刷新四轮在线标志，车已开动时掉线即报故障
 * @note   仅在 READY / RUNNING / BRAKING 下判定。
 *         online 只由 chassis_HandleFeedback() 收到真帧时置 1，本函数只负责
 *         超时清零 —— 进 READY 后位图从 0000 逐台点亮，不会出现"心跳刚重置
 *         就算在线"的假读数。
 *         READY 只观测、不投事件：留出操作者确认哪台没上线的窗口，缺台的
 *         启动请求由 contract_Step() 拦下。
 *         RUNNING / BRAKING 下只在"在线 → 掉线"的跳变沿投递一次 EV_FAULT：
 *         否则每个控制周期都会投递，把 8 深的队列刷爆并淹没真正的事件。
 * @author camelliahm
 */
void chassis_DriveWatchdog(void)
{
	uint32_t now = xTaskGetTickCount();
	uint8_t  i;
	uint8_t  lost = 0;
	uint8_t  armed;		//1 = 掉线要报故障：车已开动才报

	if ((chassis.state != CHS_READY) &&
		(chassis.state != CHS_RUNNING) &&
		(chassis.state != CHS_BRAKING))
	{
		return;
	}

	armed = ((chassis.state == CHS_RUNNING) ||
			 (chassis.state == CHS_BRAKING)) ? 1u : 0u;

	for (i = 0; i < CHASSIS_MOTOR_NUM; i++)
	{
		if ((now - chassisMotor[i].lastTick) > pdMS_TO_TICKS(CHASSIS_FB_TIMEOUT_MS))
		{
			if (chassisMotor[i].online)
			{
				lost++;		//本周期刚从在线变掉线
			}
			chassisMotor[i].online = 0;
		}
	}

	//只在跳变沿投递；已掉线状态下无需重复投递
	if ((armed != 0u) && (lost > 0))
	{
		contract_PostEvent(EV_FAULT, lost);
	}
}

/**
 * @brief  停稳判断：BRAKING 下四轮转速持续接近 0 即认为停稳
 * @note   只判四轮。升降轴有自己的到位判据（aux_LiftStep），
 *         且丝杆运动与底盘停车无关，把它算进来会让底盘永远停不下来。
 * @author camelliahm
 */
void chassis_CheckBraking(void)
{
	static uint32_t holdMs = 0;	//停稳计时(ms)（静态，跨周期保留）
	uint8_t  i;
	uint8_t  moving = 0;
	int16_t  v;

	if (chassis.state != CHS_BRAKING)
	{
		holdMs = 0;
		return;
	}

	for (i = 0; i < CHASSIS_MOTOR_NUM; i++)
	{
		v = chassisMotor[i].vel;
		if (v < 0)
		{
			v = (int16_t)(-v);
		}
		if (v > CHASSIS_STOP_VEL_TH)
		{
			moving = 1;
			break;
		}
	}

	if (moving)
	{
		holdMs = 0;
	}
	else
	{
		holdMs += CHASSIS_CTRL_PERIOD_MS;
	}

	if (holdMs >= CHASSIS_STOP_HOLD_MS)
	{
		holdMs = 0;
		contract_PostEvent(EV_ARRIVED, 0);
	}
}

/**
 * @brief  里程计推算：由四轮反馈转速反推车体位移与偏航
 * @note   轮序约定：0=左前 1=右前 2=左后 3=右后；用"反馈转速 × 周期"估算每轮位移。
 *         航向输出两个版本：odomYawCont 连续（航向误差一律用它），
 *         odomYaw 是它的归一化副本（仅供内部泰勒展开近似）。
 *         ⚠ 骨架实现：轮径/减速比/轮距均为占位值，轮序与符号必须与实车装配一致，
 *           未标定前里程计不可依赖（否则方向相反、距离失准）
 * @author camelliahm
 */
static void chassis_UpdateOdom(void)
{
	float d[CHASSIS_MOTOR_NUM];
	float vLeft;
	float vRight;
	float dx;
	float dy;
	float dyaw;
	float yawRad;
	float c;
	float s;
	float gyrInc;		//本拍陀螺实测转角(度)
	uint8_t hasGyr;		//1 = 陀螺在线，航向用陀螺积分
	uint8_t i;

	/* 各轮本周期位移(mm) = 线速度(mm/s) × 周期(s)。
	 * 先做打滑剔除：某轮 |转速| 明显高于其余三轮的平均（说明它在空转），
	 * 就用其余三轮的平均值代替它，别把空转量计进里程。正常前进/转向/横移时
	 * 四轮 |转速| 基本相同，不会触发 */
	{
		float v[CHASSIS_MOTOR_NUM];
		float sum = 0.0f;

		for (i = 0; i < CHASSIS_MOTOR_NUM; i++)
		{
			float m = (float)chassisMotor[i].vel;

			v[i] = m;
			if (m < 0.0f) { m = -m; }
			sum += m;
		}

		for (i = 0; i < CHASSIS_MOTOR_NUM; i++)
		{
			float m   = (v[i] < 0.0f) ? -v[i] : v[i];
			float ref = (sum - m) / 3.0f;	//其余三轮的平均绝对值

			if ((ref > CHASSIS_ODOM_SLIP_MIN_RPM) &&
				(m > (ref * CHASSIS_ODOM_SLIP_RATIO)))
			{
				v[i] = (v[i] < 0.0f) ? -ref : ref;	//按其余三轮折算，保留方向
			}
		}

		for (i = 0; i < CHASSIS_MOTOR_NUM; i++)
		{
			d[i] = chassis_RpmToVel((int16_t)v[i]) * ((float)CHASSIS_CTRL_PERIOD_MS / 1000.0f);
		}
	}

	/* 车体坐标系位移（简化正解）：
	 *   dy(纵向) = 四轮平均
	 *   dx(横向) = (左前 + 右后 - 右前 - 左后) / 4
	 * 轮序：0=左前 1=右前 2=左后 3=右后
	 * ⚠ 横向项的符号必须与逆解一致：右移时 v0/v3 为正、v1/v2 为负，正解取
	 *   (v0+v3-v1-v2)/4 才得 +x；反了会让横移段的里程计往反方向涨，
	 *   "剩余位移"越走越大，段永远判不到头 */
	dy = (d[0] + d[1] + d[2] + d[3]) * 0.25f;
	dx = (d[0] + d[3] - d[1] - d[2]) * 0.25f;

	/* 偏航（轮速差）：只作打滑判据，不再作为航向源 */
	vLeft  = (d[0] + d[2]) * 0.5f;
	vRight = (d[1] + d[3]) * 0.5f;
	dyaw   = ((vRight - vLeft) / (2.0f * (CHASSIS_LX_MM + CHASSIS_LY_MM))) * (180.0f / 3.14159265f);

	/* 陀螺本拍实际转角（去零偏 + 比例标定） */
	gyrInc = 0.0f;
	hasGyr = 0u;

	if (bmi088Ok != 0u)
	{
		float gyr[3];
		float bias[3];

		imu_filter_GetGyrRaw(gyr);
		imu_filter_GetGyrBias(bias);
		gyrInc = IMU_YAW_SIGN * (gyr[2] - bias[2]) * IMU_GYR_SCALE
				 * (180.0f / 3.14159265f) * ((float)CHASSIS_CTRL_PERIOD_MS / 1000.0f);
		hasGyr = 1u;
	}

	/* 静止冻结（ZUPT）：四轮无指令、实测转速都很小并持续 200 ms → 航向不再积分，
	 * 避免零偏在停车期间继续累积 */
	if ((chassis.vx == 0) && (chassis.vy == 0) && (chassis.w == 0)
		&& (chassisMotor[0].vel < CHASSIS_ZUPT_RPM) && (chassisMotor[0].vel > -CHASSIS_ZUPT_RPM)
		&& (chassisMotor[1].vel < CHASSIS_ZUPT_RPM) && (chassisMotor[1].vel > -CHASSIS_ZUPT_RPM)
		&& (chassisMotor[2].vel < CHASSIS_ZUPT_RPM) && (chassisMotor[2].vel > -CHASSIS_ZUPT_RPM)
		&& (chassisMotor[3].vel < CHASSIS_ZUPT_RPM) && (chassisMotor[3].vel > -CHASSIS_ZUPT_RPM))
	{
		if (s_zuptCnt < CHASSIS_ZUPT_CNT) { s_zuptCnt++; }
	}
	else
	{
		s_zuptCnt = 0u;
	}

	if (s_zuptCnt >= CHASSIS_ZUPT_CNT)
	{
		gyrInc = 0.0f;
	}

	/* 打滑比值：轮子说转了多少 vs 陀螺实际转了多少。
	 * 轮子猛转、陀螺几乎不转 → 原地打滑 → 本拍平动位移同样不可信，按比例压掉。
	 * 只在"确实在转"（|dyaw| 超过门限）时判 */
	if ((hasGyr != 0u) && (dyaw > CHASSIS_ODOM_SLIP_TURN))
	{
		float r = gyrInc / dyaw;

		if (r > 1.0f) { r = 1.0f; }
		if (r < CHASSIS_ODOM_SLIP_MIN) { r = CHASSIS_ODOM_SLIP_MIN; }
		dy *= r;
		dx *= r;
	}
	else if ((hasGyr != 0u) && (dyaw < -CHASSIS_ODOM_SLIP_TURN))
	{
		float r = (-gyrInc) / (-dyaw);

		if (r > 1.0f) { r = 1.0f; }
		if (r < CHASSIS_ODOM_SLIP_MIN) { r = CHASSIS_ODOM_SLIP_MIN; }
		dy *= r;
		dx *= r;
	}

	/* 把位移增量投影到世界坐标系（用当前 yaw 旋转）。
	 * ⚠ 必须用真 sinf/cosf：这里取的是归一化到 −180~180° 的 odomYaw，
	 *   在 180° 附近泰勒展开完全失真（sin π 近似成 0.5、cos π 近似成 0.1），
	 *   会让 180° 航向下的前进里程被算到错误轴上，导航段永远判不到头。 */
	yawRad = chassisDrive.odomYaw * 3.14159265f / 180.0f;
	s      = sinf(yawRad);
	c      = cosf(yawRad);

	chassisDrive.odomX += dx * c - dy * s;
	chassisDrive.odomY += dx * s + dy * c;

	/* 航向只由陀螺仪积分（去零偏、乘比例、静止冻结）。轮速差 dyaw 只在陀螺掉线时兜底 */
	if (hasGyr != 0u)
	{
		chassisDrive.odomYawCont += gyrInc;
	}
	else
	{
		chassisDrive.odomYawCont += dyaw;
	}

	//归一化副本：内部三角函数近似与对外显示用
	chassisDrive.odomYaw = chassisDrive.odomYawCont;
	while (chassisDrive.odomYaw >  180.0f) { chassisDrive.odomYaw -= 360.0f; }
	while (chassisDrive.odomYaw < -180.0f) { chassisDrive.odomYaw += 360.0f; }
}

/**
 * @brief  麦轮逆运动学：车体速度(vx, vy, w) → 四轮目标转速(RPM)
 * @note   轮序约定：0=左前 1=右前 2=左后 3=右后；车体坐标 +x 向右、+y 向前、w 逆时针为正。
 *         标准麦轮逆解（wz = (lx+ly) × w，w 已由 0.1 度/s 换算为 rad/s）：
 *           v0(左前)=vy+vx-wz  v1(右前)=vy-vx+wz  v2(左后)=vy-vx-wz  v3(右后)=vy+vx+wz
 *         ⚠ 辊子旋向须与上式配套；若实车装配是另一种对角组合，需交换 vx 的符号
 * @param  vx 横向速度(mm/s)  vy 纵向速度(mm/s)  w 角速度(0.1度/s)
 * @author camelliahm
 */
static void chassis_InverseKinematics(int16_t vx, int16_t vy, int16_t w)
{
	float lxly;
	float wz;
	float v[CHASSIS_MOTOR_NUM];
	uint8_t i;

	lxly = CHASSIS_LX_MM + CHASSIS_LY_MM;

	//0.1度/s → rad/s，再 × 半径和 → 轮子线速度(mm/s)
	wz = ((float)w / 10.0f) * (3.14159265f / 180.0f) * lxly;

	v[0] = (float)vy + (float)vx - wz;	//左前
	v[1] = (float)vy - (float)vx + wz;	//右前
	v[2] = (float)vy - (float)vx - wz;	//左后
	v[3] = (float)vy + (float)vx + wz;	//右后

	for (i = 0; i < CHASSIS_MOTOR_NUM; i++)
	{
		chassisDrive.wheelTarget[i] = chassis_VelToRpm(v[i]);
	}
}

/**
 * @brief  把四轮目标转速下发到驱动器
 * @note   必须整段包在 can_TxLock/Unlock 内（Emm_V5_* 用文件级 static 缓冲）。
 *         Emm_V5_Vel_Control 的 dir 只取 0 或非 0，速度值本身必须为正，
 *         故这里按符号拆出 dir 与绝对值。
 * @author camelliahm
 */
static void chassis_SendWheelVel(void)
{
	__IO uint8_t cmd[8];	//速度命令帧：[addr, 0xF6, dir, velH, velL, acc, snF, 0x6B]
	uint8_t retry;
	uint8_t addr;
	uint8_t dir;
	uint8_t first;			//本轮发送的起始轮
	uint8_t last;			//本轮发送的结束轮（不含）
	uint8_t i;
	int32_t v;
	uint16_t vel;

	//启动窗口内逐轮放行：四轮依次起步，避免同时启动把电源拉垮；窗口过后四轮同发
	if ((xTaskGetTickCount() - chassis.stateTick) < pdMS_TO_TICKS(CHASSIS_SOFTSTART_MS))
	{
		first = s_wheelTxIdx;
		s_wheelTxIdx = (uint8_t)((first + 1u) % CHASSIS_MOTOR_NUM);
		last  = (uint8_t)(first + 1u);
	}
	else
	{
		first = 0u;
		last  = (uint8_t)CHASSIS_MOTOR_NUM;
	}

	can_TxLock();
	/* 周期速度帧也必须留 500µs 帧间余量：驱动器要时间解析上一帧，
	 * 去掉后自转/直行都会丢命令（实测连自转都废）。虽然这让四轮指令
	 * 拉开约 2.4 ms，但可靠性优先，不要为省时间删掉 */
	can_SetTxGapUs(CAN_CMD_GAP_US);

	for (i = first; i < last; i++)
	{
		addr = (uint8_t)(CHASSIS_ADDR_MOTOR_BASE + i);
		v    = (int32_t)chassisDrive.wheelTarget[i];

		if (s_wheelSign[i] < 0.0f)
		{
			v = -v;		//该轮装反：下发符号取反，与反馈解析保持同一约定
		}

		if (v < 0)
		{
			dir = 1;
			vel = (uint16_t)(-v);
		}
		else
		{
			dir = 0;
			vel = (uint16_t)v;
		}

		cmd[0] = addr;
		cmd[1] = 0xF6u;				//速度模式
		cmd[2] = dir;
		cmd[3] = (uint8_t)(vel >> 8);
		cmd[4] = (uint8_t)(vel & 0xFFu);
		cmd[5] = CHASSIS_DRIVE_ACC_DEFAULT;
		cmd[6] = 0u;				//多机同步
		cmd[7] = 0x6Bu;				//校验字节

		//逐帧确认：发送失败重试一次
		for (retry = 0u; retry < 2u; retry++)
		{
			if (can_SendCmd(cmd, 8u) == CAN_TxStatus_Ok)
			{
				break;
			}
		}
	}

	can_SetTxGapUs(0u);
	can_TxUnlock();
}

/**
 * @brief  底盘控制环：仅在 RUNNING 下被调用
 * @note   流程：里程计 → 姿态环 PID 修正 w → 逆运动学 → 下发。
 *         四轮的位置/速度闭环在驱动器内部完成，故 MCU 这一环
 *         只做"底盘级"运动学与姿态修正，5ms 节拍足够。
 * @author camelliahm
 */
void chassis_DriveStep(void)
{
	float yawFix;
	int16_t wCmd;

	//1. 里程计：由四轮反馈推算当前位姿
	chassis_UpdateOdom();

	/* 2. 姿态环：给定航向由编排层写在黑板（chassis.yawTarget），误差在
	 *    连续航向域上计算，跨 ±180 不会算出整圈的假误差。
	 *    PID_Calculate 按 Err = target - measure 计算 */
	yawFix = PID_Calculate(&s_yawPid, chassisDrive.odomYawCont, chassis.yawTarget);
	//3. 姿态修正量叠加到角速度指令上（限幅，防止修正量盖过用户指令）
	if (yawFix >  YAW_PID_OUT_MAX) { yawFix =  YAW_PID_OUT_MAX; }
	if (yawFix < -YAW_PID_OUT_MAX) { yawFix = -YAW_PID_OUT_MAX; }

	/* 4. 制动曲线：允许角速度按剩余角度开方衰减 w_allow = sqrt(2·a·|e|)。
	 *    只靠 P 项时误差 15° 内仍要求 240°/s，驱动器按 acc 斜坡根本减不下来，
	 *    必然冲过目标再往回拉 —— 上板表现就是到位后刹不住、来回摆头。
	 *    注意只限"朝目标冲"的方向：反向制动若也限成这么小，回摆的能量就
	 *    压不住，要来回好几下才收得住（实测就是这样）。
	 *    末段再叠一条蠕行上限：到位前 YAW_FINE_DEG 只给 YAW_FINE_DEG_S，否则轮子还没
	 *    减速到零就已经到目标，必然冲过去（实测：到位瞬间轮子仍在转）。 */
	{
		float eDeg = chassis.yawTarget - chassisDrive.odomYawCont;
		float eAbs = (eDeg < 0.0f) ? -eDeg : eDeg;
		float allow;	//本拍允许的角速度(0.1度/s)

		allow = sqrtf(2.0f * YAW_BRAKE_DEG_S2 * eAbs) * 10.0f;	//度/s → 0.1度/s
		if (eAbs < YAW_FINE_DEG)
		{
			float fine = YAW_FINE_DEG_S * 10.0f;	//末段蠕行：降到位速度，滞后与机械滑移都按比例缩小

			if (allow > fine) { allow = fine; }
		}
		if (allow > YAW_PID_OUT_MAX) { allow = YAW_PID_OUT_MAX; }

		if ((yawFix * eDeg) > 0.0f)
		{
			if (yawFix >  allow) { yawFix =  allow; }
			if (yawFix < -allow) { yawFix = -allow; }
		}
	}

	/* 5. 纯横移（vx≠0、vy=0）时的航向修正：逆解里姿态和横移是**代数相加**的，
	 *    纠偏份额太大会把一组轮压停（分组发力/甩头甩尾），所以必须限幅。
	 *    用扩张状态观测器(ESO)估扰动并抵消；**b 的符号由积分在线判**：
	 *    只积"指令变化 Δu × 响应变化 Δw"，同号 → b=+1，异号 → b=−1（带滞回防抖）。 */
	if ((chassis.vx != 0) && (chassis.vy == 0))
	{
#if YAW_STRAFE_FIX_ENABLE
		float gyr[3];
		float wMeas;
		float e;
		float dt;
		float u0;

		/* 反馈打折：小误差时 KP 给的修正太猛，轮子为了纠一点点偏差把输出顶上去，
		 * 反而打滑、把车身摆大 */
		yawFix *= YAW_STRAFE_FB_SCALE;
		u0 = yawFix;	//PID 输出（MMAC 的两种补偿都基于它）

		imu_filter_GetGyrRaw(gyr);
		wMeas = IMU_YAW_SIGN * gyr[2] * 57.29578f;	//实测角速度(°/s)
		dt    = (float)CHASSIS_CTRL_PERIOD_MS / 1000.0f;

		/* 两个模型并行预测同一实测角速度：
		 *   模型+：τ·ẇ + w = +u + f
		 *   模型−：τ·ẇ + w = −u + f
		 * 各自估 f，计 |预测误差| 的低通作为优度，误差小者胜 */
		e = wMeas - s_z1p;
		s_z1p += (((s_esoU + s_z2p - s_z1p) / YAW_MMAC_TAU_S) + (2.0f * YAW_MMAC_WO) * e) * dt;
		s_z2p += (YAW_MMAC_WO * YAW_MMAC_WO * e) * dt;
		if (s_z2p >  YAW_MMAC_MAX) { s_z2p =  YAW_MMAC_MAX; }
		if (s_z2p < -YAW_MMAC_MAX) { s_z2p = -YAW_MMAC_MAX; }
		s_Ep += ((e < 0.0f) ? -e : e) * (YAW_MMAC_BETA * dt) - s_Ep * (YAW_MMAC_BETA * dt);

		e = wMeas - s_z1m;
		s_z1m += (((-s_esoU + s_z2m - s_z1m) / YAW_MMAC_TAU_S) + (2.0f * YAW_MMAC_WO) * e) * dt;
		s_z2m += (YAW_MMAC_WO * YAW_MMAC_WO * e) * dt;
		if (s_z2m >  YAW_MMAC_MAX) { s_z2m =  YAW_MMAC_MAX; }
		if (s_z2m < -YAW_MMAC_MAX) { s_z2m = -YAW_MMAC_MAX; }
		s_Em += ((e < 0.0f) ? -e : e) * (YAW_MMAC_BETA * dt) - s_Em * (YAW_MMAC_BETA * dt);

		/* 选模型：默认永远跑正模型（PID 能工作就说明 b=+1）。
		 * 只有"正模型明显对不上(Ep > 2°/s)"且"负模型连续 200 ms 更优"才真正切过去，
		 * 否则任何一点点优度差都被忽略 —— 防止误切到 − 把 PID 一起反号、变成完全不修正 */
		if (((s_Em + YAW_MMAC_HYST) < s_Ep) && (s_Ep > YAW_MMAC_POOR))
		{
			if (s_mmacWinCnt < (uint16_t)YAW_MMAC_DWELL)
			{
				s_mmacWinCnt++;
			}
		}
		else
		{
			s_mmacWinCnt = 0u;
		}

		if (s_mmacWinCnt >= (uint16_t)YAW_MMAC_DWELL)
		{
			s_mmacSel = 0u;		//负模型持续占优：切过去
		}
		else if ((s_Ep + YAW_MMAC_HYST) < s_Em)
		{
			s_mmacSel = 1u;		//正模型明显更优：立即回正
		}

		/* 实测验证：取反后 YAWFIX 为正、YAW 从 90 爬到 130，越推越偏 —— 说明原方向是对的。
		 * 横移期间不取反，按 PID 原方向纠偏 */
		yawFix = u0;

		if (yawFix >  YAW_STRAFE_FIX_MAX) { yawFix =  YAW_STRAFE_FIX_MAX; }
		if (yawFix < -YAW_STRAFE_FIX_MAX) { yawFix = -YAW_STRAFE_FIX_MAX; }
#else
		yawFix = 0.0f;
#endif
	}
	else
	{
		s_z1p     = 0.0f;		//出横移清零：不跨段继承
		s_z2p     = 0.0f;
		s_z1m     = 0.0f;
		s_z2m     = 0.0f;
		s_Ep      = 0.0f;
		s_Em      = 0.0f;
		s_mmacSel = 1u;
		s_esoU    = 0.0f;
	}

	wCmd = (int16_t)((float)chassis.w + yawFix);
	chassisDrive.yawFix = yawFix;	//诊断：OLED 显示姿态环输出
	s_esoU = (float)wCmd / 10.0f;	//本拍实际下发角速度，下一拍 ESO 模型输入

	/* 6. 横移退让：航向误差越大，横移速度按比例降得越多。
	 *    扰动与横移速度成正比，横移慢下来扰动自然变小，纠偏才追得上；
	 *    误差回落后自动恢复，不需要额外状态 */
	{
		int16_t vxOut = chassis.vx;

#if YAW_SLIP_ENABLE
		if ((chassis.vx != 0) && (chassis.vy == 0))
		{
			float gyr[3];
			float rate;
			float cmd;
			float dev;
			float k;

			imu_filter_GetGyrRaw(gyr);
			rate = IMU_YAW_SIGN * gyr[2] * 57.29578f;	//实测角速度(°/s)
			cmd  = (float)chassis.w / 10.0f;			//指令角速度(°/s)
			dev  = rate - cmd;							//判"指令之外"的转动：横移时 cmd≈0

			if (dev < 0.0f) { dev = -dev; }

			if (dev > YAW_SLIP_RATE_DEG)
			{
				s_slipHold = (uint16_t)(YAW_SLIP_HOLD_MS / CHASSIS_CTRL_PERIOD_MS);

				/* 比例退让：偏得越多退得越多，下限 YAW_SLIP_GAIN */
				k = 1.0f - (dev - YAW_SLIP_RATE_DEG) * 0.02f;
				if (k < YAW_SLIP_GAIN) { k = YAW_SLIP_GAIN; }
				vxOut = (int16_t)((float)vxOut * k);
			}
			else if (s_slipHold > 0u)
			{
				s_slipHold--;
				vxOut = (int16_t)((float)vxOut * YAW_SLIP_GAIN);
			}
		}
		else
		{
			s_slipHold = 0u;
		}
#else
		s_slipHold = 0u;
#endif

		if ((chassis.vx != 0) && (chassis.vy == 0))
		{
			float eDeg = chassis.yawTarget - chassisDrive.odomYawCont;
			float eAbs = (eDeg < 0.0f) ? -eDeg : eDeg;
			float k;

			if (eAbs > YAW_STRAFE_SLOW_DEG)
			{
				k = 1.0f - (eAbs - YAW_STRAFE_SLOW_DEG)
						  / (YAW_STRAFE_STOP_DEG - YAW_STRAFE_SLOW_DEG);

				if (k < YAW_STRAFE_SLOW_MIN) { k = YAW_STRAFE_SLOW_MIN; }

				vxOut = (int16_t)((float)vxOut * k);
			}
		}

		//7. 麦轮逆解 + 下发
		chassis_InverseKinematics(vxOut, chassis.vy, wCmd);
	}
	chassis_SendWheelVel();
}

/**
 * @brief  重置底盘驱动层状态（在 contract_Init() 中调用）
 * @note   里程计清零、PID 实例初始化、心跳置零
 * @author camelliahm
 */
void chassis_DriveInit(void)
{
	uint8_t i;

	for (i = 0; i < CHASSIS_MOTOR_NUM; i++)
	{
		chassisMotor[i].online   = 0;
		chassisMotor[i].flag     = 0;
		chassisMotor[i].vel      = 0;
		chassisMotor[i].pos      = 0;
		chassisMotor[i].rxCount  = 0;
		chassisMotor[i].lastTick = xTaskGetTickCount();

		chassisDrive.wheelTarget[i] = 0;
	}

	chassis_ResetOdom();

	/* 姿态环必开积分限幅（抗饱和）+ 微分先行（避免目标突变冲击）；参数顺序：
	 * max_out / integral_limit / deadband / kp / ki / kd / A / B / 输出滤波 / 微分滤波 / 改进位掩码
	 * ⚠ 该库无控制周期无关性，改 CHASSIS_CTRL_PERIOD_MS 必须重新整定 */
	PID_Init(&s_yawPid,
			 (uint16_t)YAW_PID_OUT_MAX,
			 (uint16_t)(YAW_PID_OUT_MAX * 0.2f),	//积分限幅取输出的 20%
			 0.1f,									//死区：误差 <0.1° 不调节，抑制抖动
			 YAW_PID_KP, YAW_PID_KI, YAW_PID_KD,
			 0.0f, 0.0f,							//变速积分 A/B，本环未启用
			 1.0f,									//输出滤波系数 1.0 = 不滤波
			 0.5f,									//微分滤波系数
			 (uint8_t)(Integral_Limit | Derivative_On_Measurement | DerivativeFilter));
}

/**
 * @brief  里程计与航向清零
 * @note   进入 RUNNING 时调用：让每次起步的位移/航向基准等价于刚复位，
 *         否则累积的 odomYawCont 会让段判据与姿态环基准偏掉
 * @author camelliahm
 */
void chassis_ResetOdom(void)
{
	chassisDrive.odomX       = 0.0f;
	chassisDrive.odomY       = 0.0f;
	chassisDrive.odomYaw     = 0.0f;
	chassisDrive.odomYawCont = 0.0f;
}
