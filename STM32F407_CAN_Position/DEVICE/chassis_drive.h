#ifndef __CHASSIS_DRIVE_H
#define __CHASSIS_DRIVE_H

#include "contract.h"

//底盘驱动层（四轮麦轮）：驱动器动作 / 反馈看门狗 / 停稳判断 / 底盘运动学

/*---- 控制环参数 ----*/
#define CHASSIS_CTRL_PERIOD_MS		(5u)	//控制环周期（须与 lift_axis.h 的 LIFT_CTRL_PERIOD_MS 一致）
#define CHASSIS_FB_PERIOD_MS		(20u)	//驱动器定时上报周期
#define CHASSIS_FB_TIMEOUT_MS		(100u)	//超过则判掉线
#define CHASSIS_STOP_VEL_TH			(30)	//停稳判据：转速阈值(RPM)
#define CHASSIS_STOP_HOLD_MS		(200u)	//停稳判据：持续时长

/*---- 麦轮运动学参数：⚠ 以下数值均为占位，必须按实车实测后修正 ----*/
//WHEEL_DIAMETER 轮径 / GEAR_RATIO 减速比 / WHEEL_BASE 轴距 / TRACK_WIDTH 轮距 / LX·LY 轮心到车体中心
#define CHASSIS_WHEEL_DIAMETER_MM	(75.0f)	//麦轮直径(mm)：⚠ 占位值
#define CHASSIS_GEAR_RATIO			(1.0f)		//电机到车轮的减速比：⚠ 占位值
#define CHASSIS_WHEEL_BASE_MM		(210.0f)	//轴距：前后轮中心距(mm)：⚠ 占位值
#define CHASSIS_TRACK_WIDTH_MM		(210.0f)	//轮距：左右轮中心距(mm)：⚠ 占位值
#define CHASSIS_LX_MM				(105.0f)	//轴距/2
#define CHASSIS_LY_MM				(105.0f)	//轮距/2

/*---- 轮子方向符号：实车单轮点动确认后填，装反的轮子填 -1 ----*/
//只改 MCU 侧的下发与反馈符号，不动驱动器参数；全 +1 表示按正常装配处理
#define CHASSIS_WHEEL_SIGN_FL	(1.0f)	//左前(0x01)：+1 正向 / -1 反向
#define CHASSIS_WHEEL_SIGN_FR	(-1.0f)	//右前(0x02)：+1 正向 / -1 反向
#define CHASSIS_WHEEL_SIGN_RL	(1.0f)	//左后(0x03)：+1 正向 / -1 反向
#define CHASSIS_WHEEL_SIGN_RR	(-1.0f)	//右后(0x04)：+1 正向 / -1 反向

/*---- 速度指令下发参数 ----*/
#define CHASSIS_DRIVE_ACC_DEFAULT	(200u)	//速度模式加速度(0-255)：0=无加减速曲线直接切速(刹不住)，非0越大越陡；加减速共用该档
#define CHASSIS_SOFTSTART_MS		(100u)	//启动错时窗口(ms)：进入 RUNNING 后先逐轮放行，避免四轮同时起步拉垮电源
#define CHASSIS_DRIVE_VEL_MAX_RPM	(500u)	//单轮速度上限(RPM)，防止指令打爆电机
#define CHASSIS_ODOM_SLIP_RATIO		(1.15f)	//里程计打滑剔除：某轮|转速|超过其余三轮平均的此倍数即按平均值折算（1.30 判得太晚，收到 1.15）
#define CHASSIS_ODOM_SLIP_MIN_RPM	(5.0f)	//打滑剔除去重门限(RPM)：其余三轮平均低于此值不判滑，避免静止噪声
#define CHASSIS_ODOM_SLIP_TURN	(0.03f)	//轮速/陀螺打滑判据门限(度/拍)：|dyaw| 超过它才比较（约 6°/s）
#define CHASSIS_ODOM_SLIP_MIN	(0.3f)	//打滑时里程按此比例保底，不压到 0
#define CHASSIS_ZUPT_RPM		(3.0f)	//静止冻结：四轮实测转速都低于此值才算静止
#define CHASSIS_ZUPT_CNT		(40u)	//静止冻结持续拍数：40×5 ms = 200 ms

/*---- IMU yaw 参数 ----*/
//航向由陀螺仪角速度积分得到，不掺轮速差：轮速差是姿态环的输出
#define IMU_YAW_SIGN				(1.0f)	//陀螺仪 yaw 角速度符号：⚠ 依 BMI088 安装朝向实测后定(±1)

/*---- 单台电机的反馈状态 ----*/
typedef struct {
	uint8_t	 online;			//1 = 反馈帧未超时
	uint8_t	 flag;				//S_FLAG 状态标志位
	int16_t	 vel;				//S_VEL 实时转速(RPM)
	int32_t	 pos;				//S_CPOS 实时位置(脉冲)
	uint32_t lastTick;			//最后一次收到该电机帧的 tick
	uint16_t rxCount;			//累计收帧数（诊断用）
} ChassisMotor_t;

/*---- 底盘运动学状态（里程计推算结果）----*/
typedef struct {
	float	 odomX;				//里程计累计位移(mm)
	float	 odomY;				//里程计累计位移(mm)
	float	 odomYaw;			//偏航角(度)，归一化到 [-180,180]：仅供内部 sin/cos 近似与显示
	float	 odomYawCont;		//偏航角(度)，连续累加不归一化：航向误差一律读它
	float	 yawFix;			//姿态环输出(0.1度/s)，仅诊断显示：非 0 说明修正在起作用
	int16_t	 wheelTarget[CHASSIS_MOTOR_NUM];	//四轮目标转速(RPM，带符号)
} ChassisDrive_t;

/* 航向坐标域约定：跨 ±180 的两处误差（导航到位判据、姿态环 PID）必须在
   odomYawCont 上计算。odomYaw 归一化副本只用于内部的三角函数近似。 */

extern __IO ChassisDrive_t chassisDrive;
extern __IO ChassisMotor_t chassisMotor[CHASSIS_MOTOR_NUM];

/*---- 初始化 ----*/
//里程计清零、姿态环 PID 初始化、电机槽位复位；在 contract_Init() 中调用
void chassis_DriveInit(void);

//里程计与航向清零：进入 RUNNING 时调用，让每次起步基准等价于刚复位
void chassis_ResetOdom(void);

/*---- 四台电机的动作与上报 ----*/
//向四台驱动器广播无参数动作：0=断使能 1=使能 2=立即停止
void chassis_DriveBroadcast(uint8_t action);

/* 向四台驱动器下发零速软停（速度模式，驱动器按 acc 斜率自行减速）。
   与 chassis_DriveBroadcast(2) 的 Stop_Now 急停区分；BRAKING 期间由控制环周期调用 */
void chassis_BrakeWheels(void);

//打开四轮定时上报（S_VEL），进入 READY 时调用
void chassis_EnableFeedback(void);

//把所有电机心跳重置为"现在"并清在线标志，进入 READY 时调用
void chassis_ResetHeartbeat(void);

//清全部在线标志，进入 IDLE 时调用
void chassis_ClearOnline(void);

/*---- 反馈处理与周期任务 ----*/
//解析四轮反馈帧，idx = 0~3
void chassis_HandleFeedback(uint8_t idx, const CAN_Frame_t *f);

//四轮掉线看门狗（READY 只刷新在线标志；RUNNING/BRAKING 跳变沿投 EV_FAULT）
void chassis_DriveWatchdog(void);

//停稳判断：BRAKING 下四轮都静止 → 投 EV_ARRIVED
void chassis_CheckBraking(void);

//底盘控制环：仅 RUNNING 下生效。里程计 → 逆运动学 → 姿态环 → 下发
void chassis_DriveStep(void);

#endif
