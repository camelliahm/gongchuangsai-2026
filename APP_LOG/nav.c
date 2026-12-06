#include "nav_priv.h"
#include "nav_map.h"
#include "nav_path.h"
#include "avoid.h"
#include "imu_filter.h"
#include <math.h>

//编排层（任务层）：航段调度与对外入口

/*---- 内部状态（跨文件共享，声明在 nav_priv.h）----------------------------------------*/

Nav_t s_nav;
static uint8_t s_testSpin;		//1 = READY 态测试自转中：nav_Step 不因"非 RUNNING"归位
static uint8_t s_holdOn;		//1 = 本相位正在守中心
static uint8_t s_turnPhase;		//转向段相位：0 = 只转，1 = 转身后回位
static float   s_repoX;			//回位目标（里程计世界系）
static float   s_repoY;			//同上 Y
static uint32_t s_repoTick;		//回位起始 tick（限时用）
static float   s_driftVx;		//加速度积分得到的世界系速度估计(mm/s)
static float   s_driftVy;		//同上 Y
static float   s_driftPx;		//加速度积分得到的世界系位移估计(mm)
static float   s_driftPy;		//同上 Y

/**
 * @brief  本段逻辑失败：安全复位机构后跳过本段并续走，不投事件
 * @note   不把"一个航点没做成"升级成整条中止，最大限度跑完路线。
 *         步骤：清残留速度 → 中止并回安全位 → 清跨段状态 →
 *         补跳过计数 → seg++ 续走（走到 NAV_SEG_END 则正常收尾）。
 *         真故障（四轮掉线）由 chassis_drive.c 直接投 EV_FAULT，不经本层
 * @author camelliahm
 */
void nav_SkipSeg(void)
{
	//清本段可能残留的底盘速度
	chassis.vx = 0;
	chassis.vy = 0;
	chassis.w  = 0;

	//机构可能停在半路：中止序列并拉回安全位（旋转轴 135° + 夹子张开）
	grip_Abort();
	grip_Safe();

	//本段状态不跨段继承（与 nav_SegStart() 的开头一致）
	s_nav.retry       = 0u;
	s_nav.alignHold   = 0u;
	s_nav.loadAligned = 0u;
	s_nav.loadColored = 0u;
	s_nav.colorHold   = 0u;
	s_nav.gripStarted = 0u;

	s_nav.skip++;

	s_nav.seg++;

	//走到终点：正常收尾（与 nav_Step() 的正常完成路径一致）
	if ((s_nav.seg >= s_nav.mapNum) || (s_nav.map[s_nav.seg].type == NAV_SEG_END))
	{
		chassis.vx = 0;
		chassis.vy = 0;
		chassis.w  = 0;

		//测试自转（超时也会走到这里）：清标志让控制环停手，零速交由 brakeStep 分拍补，
		//否则最后一条速度帧会留在驱动器里让轮子一直转
		if (s_testSpin != 0u)
		{
			s_testSpin      = 0u;
			s_nav.brakeStep = (uint8_t)CHASSIS_MOTOR_NUM;
			s_nav.state     = NAV_IDLE;
			return;
		}

		contract_PostEvent(EV_STOP, 0);
		s_nav.state = NAV_DONE;
		return;
	}

	nav_SegStart();
}

/**
 * @brief  本次尝试是否超时，并对超时做出计数与重开
 * @param  tryMs    单次尝试的时限(ms)
 * @param  retryMax 允许的重试次数
 * @retval 0 = 仍在时限内；1 = 已重开一次尝试；2 = 重试次数用尽
 * @note   返回 1 时由调用方复位本次尝试的中间量（如 alignHold）；
 *         段的总时长由 nav_Step() 的段超时兜底，本函数只算单次尝试
 * @author camelliahm
 */
uint8_t nav_TryTimeout(uint32_t tryMs, uint8_t retryMax)
{
	if ((xTaskGetTickCount() - s_nav.tryTick) <= pdMS_TO_TICKS(tryMs))
	{
		return 0u;
	}

	if (s_nav.retry >= retryMax)
	{
		return 2u;
	}

	s_nav.retry++;
	s_nav.tryTick = xTaskGetTickCount();
	return 1u;
}

/**
 * @brief  本段类型是否属于"目标区取放"一族（区域内连续横移 / 取放，位号跨段保持）
 * @retval 1 = 位号沿用；0 = 车已离开目标区，位号复位到入口停靠点
 * @author camelliahm
 */
uint8_t nav_IsRingFamily(uint8_t type)
{
	if ((type == (uint8_t)NAV_SEG_RING) || (type == (uint8_t)NAV_SEG_RING_BASE)
			|| (type == (uint8_t)NAV_SEG_STACK)
			|| (type == (uint8_t)NAV_SEG_UNLOAD) || (type == (uint8_t)NAV_SEG_RELOAD)
			|| (type == (uint8_t)NAV_SEG_STACKED))
	{
		return 1u;
	}

	return 0u;
}

/**
 * @brief  当前机头的世界方向编号
 * @retval 0~3（NAV_DIR_PX / PY / NX / NY）
 * @note   由本段起始航向与世界 +X 的夹角按 90° 四舍五入得到；航向只在转向后变化，段内可反复调用
 * @author camelliahm
 */
uint8_t nav_HeadingIdx(void)
{
	int32_t k = (int32_t)floorf((s_nav.startYaw - s_nav.yaw0) / 90.0f + 0.5f);

	return (uint8_t)(k & 3);
}

/**
 * @brief  里程计坐标 → 场地坐标（mm）
 * @param  wx 输出：场地 X
 * @param  wy 输出：场地 Y
 * @note   里程计原点不在场地原点：起点固定为当前抽签的 S 节点，且里程计轴相对场地转了 yaw0
 * @author camelliahm
 */
static void nav_OdomToWorld(float *wx, float *wy)
{
	float s = sinf(s_nav.yaw0 * NAV_DEG2RAD);
	float c = cosf(s_nav.yaw0 * NAV_DEG2RAD);

	/* 车体 → 场地：前进(odomY) 沿机头方向 (c,s)，右移(odomX) 沿 (s,−c)
	 * ⚠ 这里曾把 odomX 的符号写反（旋转方向取成 −ψ），90°/270° 航向时整段位移被镜像 */
	float dx = c * chassisDrive.odomY + s * chassisDrive.odomX;	//场地 X 位移
	float dy = s * chassisDrive.odomY - c * chassisDrive.odomX;	//场地 Y 位移

	*wx = (float)nav_PathNodeX((uint8_t)NAV_NODE_S) + dx;
	*wy = (float)nav_PathNodeY((uint8_t)NAV_NODE_S) + dy;
}

/**
 * @brief  读车心的场地坐标（mm）
 * @param  x 输出：场地 X；y 输出：场地 Y（均允许空指针）
 * @note   未启动导航时航向基准为 0，坐标按 S 节点起算
 * @author camelliahm
 */
#if DBG_UART
void nav_GetWorldPos(int16_t *x, int16_t *y)
{
	float wx;
	float wy;

	nav_OdomToWorld(&wx, &wy);

	if (x != NULL)
	{
		*x = (int16_t)wx;
	}

	if (y != NULL)
	{
		*y = (int16_t)wy;
	}
}

/**
 * @brief  读车头相对场地的航向
 * @retval 0.1 度，折到 [-1800, 1800]，正 = 逆时针
 * @note   取里程计连续航向减去启动基准，不受 ±180 跳变影响
 * @author camelliahm
 */
int16_t nav_GetWorldYaw10(void)
{
	return (int16_t)(nav_WrapDeg(chassisDrive.odomYawCont - s_nav.yaw0) * 10.0f);
}
#endif

/**
 * @brief  把当前视觉帧记成场地坐标的障碍点（每拍调用）
 * @note   视觉在转向 / 作业段也一直有读数，但只有 HOP 平移段会用它标堵；
 *         这里先留档，后面找路时按"点压在边上"直接绕开，避免开过去再认一遍。
 *         同一点 300 mm 内视为同一颗；记忆满了就丢弃新点
 * @author camelliahm
 */
void nav_ObserveObst(void)
{
	float f;
	float l;
	float yawW;
	float rad;
	float wx;
	float wy;
	uint8_t i;

	if ((avoid_Obst() != true) || (avoid_Fresh() != true))
	{
		return;		//没有障碍，或这拍没有新帧：旧帧会投影出幽灵点
	}

	f = (float)avoid_RemainMM();
	if (f <= 0.0f)
	{
		return;		//视觉没给距离：位置不可知，不记
	}

	l = (float)avoid_OffsetMM();
	nav_OdomToWorld(&wx, &wy);

	//车体帧 → 场地：前向 (cos,sin)、左向 (-sin,cos)
	yawW = chassisDrive.odomYawCont - s_nav.yaw0;
	rad  = yawW * NAV_DEG2RAD;
	wx += f * cosf(rad) - l * sinf(rad);
	wy += f * sinf(rad) + l * cosf(rad);

	for (i = 0u; i < s_nav.obstNum; i++)
	{
		float dx = wx - (float)s_nav.obstX[i];
		float dy = wy - (float)s_nav.obstY[i];

		if ((dx * dx + dy * dy) < (float)(NAV_OBST_DEDUP_MM * NAV_OBST_DEDUP_MM))
		{
			return;		//同一颗
		}
	}

	if (s_nav.obstNum >= (uint8_t)NAV_OBST_MEM)
	{
		return;			//记忆满：不覆盖旧点（旧点仍可能挡路）
	}

	s_nav.obstX[s_nav.obstNum] = (int16_t)wx;
	s_nav.obstY[s_nav.obstNum] = (int16_t)wy;
	s_nav.obstNum++;
}

/**
 * @brief  把已记忆的障碍点转成堵边：点离某条边中心线 < 200 mm 即判该边不可走
 * @note   只标边、不判断当前段；调用时机是"找路前"，重算时也复用同一份记忆
 * @author camelliahm
 */
void nav_BlockKnownObst(void)
{
	uint8_t e;
	uint8_t i;
	uint8_t edgeNum = nav_PathEdgeNum();

	for (e = 0u; e < edgeNum; e++)
	{
		const NavEdge_t *ed = nav_PathEdge(e);
		float ax;
		float ay;
		float vx;
		float vy;
		float l2;

		if (ed == NULL)
		{
			continue;
		}

		ax = (float)nav_PathNodeX(ed->a);
		ay = (float)nav_PathNodeY(ed->a);
		vx = (float)nav_PathNodeX(ed->b) - ax;
		vy = (float)nav_PathNodeY(ed->b) - ay;
		l2 = vx * vx + vy * vy;

		for (i = 0u; i < s_nav.obstNum; i++)
		{
			float px = (float)s_nav.obstX[i];
			float py = (float)s_nav.obstY[i];
			float t  = (l2 > 0.0f) ? (((px - ax) * vx + (py - ay) * vy) / l2) : 0.0f;
			float cx;
			float cy;
			float dx;
			float dy;

			if (t < 0.0f) { t = 0.0f; }
			if (t > 1.0f) { t = 1.0f; }

			cx = ax + t * vx;
			cy = ay + t * vy;
			dx = px - cx;
			dy = py - cy;

			if ((dx * dx + dy * dy) <= (float)(NAV_OBST_BLOCK_MM * NAV_OBST_BLOCK_MM))
			{
				s_nav.hopBlocked |= (uint16_t)(1u << e);
				break;
			}
		}
	}
}

/**
 * @brief  开始当前航段：记录起点、推出目标航向、清速度、复位本段重试与判据
 * @note   目标航向以"进入本段时的连续航向"为基准，故里程计的绝对漂移不会累积到路线里；
 *         平移段把目标航向锁在当前航向，顺带得到跑偏抑制
 * @author camelliahm
 */
void nav_SegStart(void)
{
	const NavSeg_t *seg = &s_nav.map[s_nav.seg];
	uint32_t now = xTaskGetTickCount();
	float offset = 0.0f;
	uint8_t ring = 0u;

	if (seg->type == NAV_SEG_TURN)
	{
		offset = (float)seg->value / 10.0f;		//0.1 度 → 度
	}
	else if (seg->type == NAV_SEG_TURN_ABS)
	{
		/* 绝对航向：目标 = 导航起始航向 + 段值，再取离当前航向最近的等价角。
		 * 与相对转向的区别：相对转向的误差会逐段累积，绝对转向每次都以同一起点对齐 */
		float desired = s_nav.yaw0 + (float)seg->value / 10.0f;

		offset = nav_WrapDeg(desired - chassisDrive.odomYawCont);
	}

	s_nav.startX   = chassisDrive.odomX;
	s_nav.startY   = chassisDrive.odomY;
	s_holdOn       = 0u;		//新段：守中心基准在首次调用时重记
	s_turnPhase    = 0u;		//新段：转向从"只转"相位开始
	s_nav.startYaw = nav_WrapDeg(chassisDrive.odomYawCont);
	s_nav.hold     = 0u;
	s_nav.segTick  = now;

	//本段的重试与判据都从零开始，段间不继承
	s_nav.tryTick       = now;
	s_nav.retry         = 0u;
	s_nav.alignHold     = 0u;
	s_nav.loadAligned   = 0u;
	s_nav.loadColored   = 0u;
	s_nav.colorHold     = 0u;
	s_nav.gripStarted = 0u;
	s_nav.rxSeen        = vision1_GetSlot()->rxCnt;	//以当前帧为基准，免把旧帧当本轮新帧

	//位号基准：非取放族的那一段意味着车刚进（或刚离开）目标区，位号从入口停靠点重算
	if (nav_IsRingFamily(seg->type) == 0u)
	{
		s_nav.ringAt = (uint8_t)NAV_MAP_RING_DOCK_NUM;
	}

	//装载段入口：按段值定的颜色组取任务码，并清装载计数
	//（不清则 grip_AllLoaded() 恒真 —— 跑完一批再启动导航，本段会秒过）
	if (seg->type == NAV_SEG_LOAD)
	{
		s_nav.loadGroup = (uint8_t)seg->value;
		nav_TaskOrder();
		grip_ResetLoad();
		s_nav.cntLoad   = 0u;		//统计影子与装载计数同步清零
	}

	//本段位移：平移段直接取段值；目标区步进段按"目标位号 − 当前位号"折算
	s_nav.segDisp = 0;
	if ((seg->type == NAV_SEG_FORWARD) || (seg->type == NAV_SEG_STRAFE))
	{
		s_nav.segDisp = (int32_t)seg->value;
	}
	else if (seg->type == NAV_SEG_RING)
	{
		if (s_nav.taskGot == 0u)
		{
			nav_TaskOrder();		//段入口没取到任务码：这里再试一次
		}
		ring = nav_TaskRing((uint8_t)(seg->value / 10), (uint8_t)(seg->value % 10));
	}
	else if (seg->type == NAV_SEG_STACK)
	{
		if (s_nav.taskGot == 0u)
		{
			nav_TaskOrder();
		}
		ring = nav_StackRing((uint8_t)seg->value);
	}

	if ((seg->type == NAV_SEG_RING) || (seg->type == NAV_SEG_STACK))
	{
		if ((ring < 1u) || (ring > (uint8_t)NAV_TASK_GROUP_LEN))
		{
			nav_SkipSeg();		//位号取不到 / 越界：任务码不符，跳过续走
			return;
		}

		//环号沿条带是 3-2-1（粗加工区 1 在东、暂存区 1 在南），故位号 +1 = 车体后退
		s_nav.segDisp = ((int32_t)s_nav.ringAt - (int32_t)ring) * (int32_t)NAV_MAP_RING_STEP_MM;
		s_nav.ringAt  = ring;
	}
	else if (seg->type == NAV_SEG_RING_BASE)
	{
		//离区前回到入口基准位，否则那半个位距会变成下一区域的横向偏差
		s_nav.segDisp = ((int32_t)s_nav.ringAt - (int32_t)NAV_MAP_RING_DOCK_NUM)
						* (int32_t)NAV_MAP_RING_STEP_MM;
		s_nav.ringAt  = (uint8_t)NAV_MAP_RING_DOCK_NUM;
	}
	else if (seg->type == NAV_SEG_HOP)
	{
		//去哪个节点、到那朝哪都写在段值里；从上一段记账的节点出发，路线由找路算
		s_nav.hopTarget = (uint8_t)((uint16_t)seg->value & 0xFFu);
		s_nav.hopDir    = (uint8_t)(((uint16_t)seg->value >> 8) & 0x03u);
		s_nav.hopIdx    = 0u;
		s_nav.hopPhase  = 0u;
		nav_BlockKnownObst();		//先把记忆里压边的障碍转成堵边，再找路
		s_nav.hopLen    = nav_PathFind(s_nav.curNode, s_nav.hopTarget, s_nav.hopBlocked,
									   nav_HeadingIdx(), s_nav.hopPath,
									   (uint8_t)NAV_PATH_NODE_MAX);

		if (s_nav.hopLen == 0u)
		{
			nav_Abort();		//图上不通：停车（继续走会按错误起点展开后续段）
			return;
		}
	}

	//目标航向与 odomYawCont 同在连续域，姿态环可直接相减
	s_nav.targetYaw   = chassisDrive.odomYawCont + offset;
	chassis.yawTarget = s_nav.targetYaw;

	chassis.vx = 0;
	chassis.vy = 0;
	chassis.w  = 0;
}

/**
 * @brief  旋转中守中心：用里程计位移把车心拉回转身前的位置
 * @note   四轮原地转时若打滑/阻力不均，车心会走位且越积越大（压黄区、压边）。
 *         这里只在"只转不走"的相位调用；进入该相位首拍记下起点，之后按位置误差给
 *         一点点平移补偿（死区 + 限幅，避免抖动）。离开相位由调用方清零 s_holdOn
 * @author camelliahm
 */
void nav_TurnHold(void)
{
#if NAV_TURN_HOLD_ENABLE
	float acc[3];
	float bias[3];
	float ax;
	float ay;
	float s;
	float c;
	float dt;
	float axw;
	float ayw;
	float er;
	float ef;
	float cf;
	float cr;

	if (s_holdOn == 0u)
	{
		s_holdOn  = 1u;
		s_driftVx = 0.0f;
		s_driftVy = 0.0f;
		s_driftPx = 0.0f;
		s_driftPy = 0.0f;
	}

	/* 用加速度计观测车心平动：平地车体水平两轴 = ax/ay，去零偏后旋到里程计世界系。
	 * 自转时轮子按指令转、车身却在地面上滑——这种跑位轮速里程计看不见，只能靠它 */
	imu_filter_GetAcc(acc);
	imu_filter_GetAccBias(bias);
	ax = acc[0] - bias[0];
	ay = acc[1] - bias[1];

	dt = (float)CHASSIS_CTRL_PERIOD_MS / 1000.0f;
	s  = sinf(chassisDrive.odomYawCont * NAV_DEG2RAD);
	c  = cosf(chassisDrive.odomYawCont * NAV_DEG2RAD);

	axw = (ax * c - ay * s) * 1000.0f;		//m/s² → mm/s²：右向分量
	ayw = (ax * s + ay * c) * 1000.0f;		//前向分量

	s_driftVx += axw * dt;
	s_driftVy += ayw * dt;
	s_driftVx *= (1.0f - 0.2f * dt);		//轻微泄漏，抑制零偏长期累积
	s_driftVy *= (1.0f - 0.2f * dt);
	s_driftPx += s_driftVx * dt;
	s_driftPy += s_driftVy * dt;

	//误差反投影到车体系（沿车体右 er、沿机头 ef）
	er =  s_driftPx * c + s_driftPy * s;
	ef = -s_driftPx * s + s_driftPy * c;

	/* 转身中允许注入平移（把已跑出来的位移往回拉），死区 + 限幅；
	 * 转身结束后还有相位 1 用里程计闭环补尾，补齐了才允许进入下一段 */
	cf = 0.0f;
	cr = 0.0f;

	if (ef >  NAV_TURN_HOLD_DEAD) { cf = -ef * NAV_TURN_HOLD_KP; }
	if (ef < -NAV_TURN_HOLD_DEAD) { cf = -ef * NAV_TURN_HOLD_KP; }
	if (er >  NAV_TURN_HOLD_DEAD) { cr = -er * NAV_TURN_HOLD_KP; }
	if (er < -NAV_TURN_HOLD_DEAD) { cr = -er * NAV_TURN_HOLD_KP; }

	if (cf >  NAV_TURN_HOLD_MAX) { cf =  NAV_TURN_HOLD_MAX; }
	if (cf < -NAV_TURN_HOLD_MAX) { cf = -NAV_TURN_HOLD_MAX; }
	if (cr >  NAV_TURN_HOLD_MAX) { cr =  NAV_TURN_HOLD_MAX; }
	if (cr < -NAV_TURN_HOLD_MAX) { cr = -NAV_TURN_HOLD_MAX; }

	chassis.vy = (int16_t)cf;
	chassis.vx = (int16_t)cr;
#else
	/* 守中心关闭：转身期间不注入平移，保持原来的"只转不走" */
	chassis.vx = 0;
	chassis.vy = 0;
#endif
}

/**
 * @brief  转身结束：记下"回位目标" = 当前位置 − 加速度计测到的跑位
 * @author camelliahm
 */
void nav_TurnReposStart(void)
{
	s_repoX    = chassisDrive.odomX - s_driftPx;
	s_repoY    = chassisDrive.odomY - s_driftPy;
	s_repoTick = xTaskGetTickCount();
}

/**
 * @brief  回位：把车心平移回转身前的位置
 * @retval 1 = 已到位或超时；0 = 进行中
 * @note   位移用轮速里程计闭环（这一段是纯平移，里程计可信）；限时 2 s
 * @author camelliahm
 */
uint8_t nav_TurnReposStep(void)
{
	float ex;
	float ey;
	float s;
	float c;
	float er;
	float ef;
	float cf;
	float cr;

	ex = s_repoX - chassisDrive.odomX;
	ey = s_repoY - chassisDrive.odomY;

	if (((ex * ex) + (ey * ey)) < (8.0f * 8.0f))
	{
		chassis.vx = 0;
		chassis.vy = 0;
		return 1u;
	}

	if ((xTaskGetTickCount() - s_repoTick) > pdMS_TO_TICKS(2000u))
	{
		chassis.vx = 0;		//超时：放弃回位，别把车耗在这
		chassis.vy = 0;
		return 1u;
	}

	s = sinf(chassisDrive.odomYawCont * NAV_DEG2RAD);
	c = cosf(chassisDrive.odomYawCont * NAV_DEG2RAD);

	er = ex * c + ey * s;		//目标位移投影到车体右/前
	ef = -ex * s + ey * c;

	cf = ef * NAV_TURN_REPO_KP;
	cr = er * NAV_TURN_REPO_KP;

	if (cf >  NAV_TURN_REPO_MAX) { cf =  NAV_TURN_REPO_MAX; }
	if (cf < -NAV_TURN_REPO_MAX) { cf = -NAV_TURN_REPO_MAX; }
	if (cr >  NAV_TURN_REPO_MAX) { cr =  NAV_TURN_REPO_MAX; }
	if (cr < -NAV_TURN_REPO_MAX) { cr = -NAV_TURN_REPO_MAX; }

	chassis.vy = (int16_t)cf;
	chassis.vx = (int16_t)cr;
	return 0u;
}

/**
 * @brief  结束守中心相位：下一次 nav_TurnHold() 会重记基准
 * @author camelliahm
 */
void nav_TurnHoldEnd(void)
{
	s_holdOn = 0u;
}

/**
 * @brief  段完成时按理想值重基准（不是清零）
 * @note   转向：残差在 ±NAV_REBASE_YAW_DEG 内就把 odomYawCont 记成目标航向，
 *         避免这次 2° 的误差污染下一段的 90°；
 *         直行/横移：理想终点 = 段起点 + 方向×位移，残差在 ±NAV_REBASE_MM 内就吸附过去。
 *         只改软件估计，不动 yaw0（世界方向基准），超容差一律不吸附
 * @author camelliahm
 */
static void nav_RebaseSegEnd(void)
{
	const NavSeg_t *seg = &s_nav.map[s_nav.seg];
	float e;
	float rad;
	float dirx;
	float diry;
	float ix;
	float iy;
	float ex;
	float ey;

	if ((seg->type == (uint8_t)NAV_SEG_TURN) || (seg->type == (uint8_t)NAV_SEG_TURN_ABS))
	{
		e = chassisDrive.odomYawCont - s_nav.targetYaw;

		if ((e <= NAV_REBASE_YAW_DEG) && (e >= -NAV_REBASE_YAW_DEG))
		{
			chassisDrive.odomYawCont -= e;	//当前航向直接记成目标角
		}
	}
	else if ((seg->type == (uint8_t)NAV_SEG_FORWARD) || (seg->type == (uint8_t)NAV_SEG_STRAFE))
	{
		rad  = s_nav.startYaw * NAV_DEG2RAD;
		dirx = (seg->type == (uint8_t)NAV_SEG_FORWARD) ? -sinf(rad) : cosf(rad);
		diry = (seg->type == (uint8_t)NAV_SEG_FORWARD) ?  cosf(rad) : sinf(rad);

		if (s_nav.segDisp < 0) { dirx = -dirx; diry = -diry; }

		ix = s_nav.startX + dirx * (float)((s_nav.segDisp < 0) ? -s_nav.segDisp : s_nav.segDisp);
		iy = s_nav.startY + diry * (float)((s_nav.segDisp < 0) ? -s_nav.segDisp : s_nav.segDisp);

		ex = ix - chassisDrive.odomX;
		ey = iy - chassisDrive.odomY;

		if (((ex * ex) + (ey * ey)) <= (NAV_REBASE_MM * NAV_REBASE_MM))
		{
			chassisDrive.odomX = ix;
			chassisDrive.odomY = iy;
		}
	}
}

/**
 * @brief  执行当前航段，本段完成时返回 1
 * @note   转向 / 停留 / 零点确认段在此就地判定，其余段分派给 nav_seg.c；
 *         转向段只判到位，转角速度由姿态环 PID 产生；平移与横移段共用到位判据
 * @author camelliahm
 */
uint8_t nav_SegStep(void)
{
	const NavSeg_t *seg = &s_nav.map[s_nav.seg];
	float err;

	switch (seg->type)
	{
	case NAV_SEG_DWELL:
		chassis.vx = 0;
		chassis.vy = 0;
		return ((xTaskGetTickCount() - s_nav.segTick)
				>= pdMS_TO_TICKS((uint32_t)seg->value)) ? 1u : 0u;

	case NAV_SEG_TURN:
	case NAV_SEG_TURN_ABS:
		if (s_turnPhase != 0u)
		{
			return nav_TurnReposStep();		//相位 1：把转身跑掉的位移补回来
		}

		chassis.w  = 0;
		nav_TurnHold();		//相位 0：只观测跑位，不注入平移

		err = chassisDrive.odomYawCont - s_nav.targetYaw;
		if (err < 0.0f) { err = -err; }

		if (err > NAV_TURN_WINDOW_DEG)
		{
			s_nav.hold = 0u;
			return 0u;
		}

		s_nav.hold++;

		if (s_nav.hold >= NAV_TURN_HOLD_CNT)
		{
			nav_TurnHoldEnd();
			nav_TurnReposStart();	//转到目标：切到回位相位
			s_turnPhase = 1u;
		}

		return 0u;

	case NAV_SEG_HOME:
		chassis.vx = 0;
		chassis.vy = 0;
		return (lift.homed != 0u) ? 1u : 0u;	//零点已建立即本段完成，等待标零不影响后续判据

	case NAV_SEG_ALIGN:
		return nav_AlignStep();

	case NAV_SEG_LOAD:
		return nav_LoadStep();

	case NAV_SEG_UNLOAD:
		return nav_GripStep((uint8_t)seg->value, NAV_GRIP_UNLOAD);

	case NAV_SEG_RELOAD:
		return nav_GripStep((uint8_t)seg->value, NAV_GRIP_RELOAD);

	case NAV_SEG_STACKED:
		return nav_GripStep((uint8_t)seg->value, NAV_GRIP_STACK);

	case NAV_SEG_END:
	default:
		chassis.vx = 0;
		chassis.vy = 0;
		return 1u;

	case NAV_SEG_FORWARD:
	case NAV_SEG_STRAFE:
	case NAV_SEG_RING:
	case NAV_SEG_STACK:
	case NAV_SEG_RING_BASE:
		return nav_MotionStep();

	case NAV_SEG_HOP:
		return nav_HopStep();

	case NAV_SEG_NODEPATH:
		return nav_NodePathStep();
	}
}

/**
 * @brief  真正启动：装载第一个航段，确立航向与位移基准
 * @note   只在控制环上下文调用（由 nav_Step() 消费启动请求时进入）
 * @author camelliahm
 */
static void nav_Begin(void)
{
	if ((s_nav.map == NULL) || (s_nav.mapNum == 0u))
	{
		return;
	}

	s_nav.seg  = 0u;
	s_nav.hold = 0u;

	//每轮启动清零统计：屏上只在回到启停区才刷新，本轮清零不会被看到
	s_nav.okGet  = 0u;
	s_nav.okPut  = 0u;
	s_nav.errGet = 0u;
	s_nav.errPut = 0u;

	if (s_nav.map[0].type == NAV_SEG_END)
	{
		s_nav.state = NAV_DONE;
		return;
	}

	//航向基准取当前连续航向，故从任意位置启动都不会引入绝对角误差
	s_nav.state = NAV_RUN;

	//起点固定为抽签启停区（图上的 S 节点）；世界 +X 与里程计航向的对位也在此确立
	s_nav.curNode    = NAV_NODE_S;
	s_nav.yaw0       = nav_WrapDeg(chassisDrive.odomYawCont);	//与 startYaw 同用 ±180 域，避免连续/归一化混算
	s_nav.hopBlocked = 0u;
	s_nav.hopLen     = 0u;
	s_nav.hopBackMM  = 0;
	s_nav.hopBlockEdge = NAV_EDGE_NONE;
	s_nav.obstNum    = 0u;		//新一轮从零开始记障碍

	nav_SegStart();
}

/*---- 对外接口 ----------------------------------------*/

/**
 * @brief  编排层初始化（装载默认地图，不启动）
 * @author camelliahm
 */
void nav_Init(void)
{
	uint8_t i;
	uint8_t k;

	s_nav.state     = NAV_IDLE;
#if NAV_TEST_PLAN
	/* 上电默认装【测试底盘表】（前进 1200 → 停 → 左转 90 → 横移 1200 → 回绝对 0° → 停）；
	 * 跑正式路线前发 #M9 切回 s_defaultMap */
	s_nav.map       = s_testChassisMap;
	s_nav.mapNum    = NAV_TEST_CHASSIS_NUM;
#else
	s_nav.map       = s_defaultMap;
	s_nav.mapNum    = NAV_DEFAULT_NUM;
#endif
	s_nav.seg       = 0u;
	s_nav.segTick   = 0u;
	s_nav.hold      = 0u;
	s_nav.pendStart = 0u;
	s_nav.targetYaw = 0.0f;
	s_nav.startX    = 0.0f;
	s_nav.startY    = 0.0f;
	s_nav.startYaw  = 0.0f;

	s_nav.alignHold   = 0u;
	s_nav.loadAligned = 0u;
	s_nav.loadColored = 0u;
	s_nav.colorHold   = 0u;
	s_nav.rxSeen      = 0u;
	s_nav.retry       = 0u;
	s_nav.tryTick     = 0u;

	s_nav.gripStarted = 0u;
	s_nav.segDisp     = 0;
	s_nav.ringAt      = (uint8_t)NAV_MAP_RING_DOCK_NUM;
	s_nav.startSel    = 1u;
	nav_PathSetStart(s_nav.startSel);

	s_nav.curNode    = NAV_NODE_S;
	s_nav.yaw0       = 0.0f;
	s_nav.hopLen     = 0u;
	s_nav.hopIdx     = 0u;
	s_nav.hopPhase   = 0u;
	s_nav.hopTarget  = NAV_NODE_S;
	s_nav.hopDir     = (uint8_t)NAV_DIR_PX;
	s_nav.hopBlocked = 0u;
	s_nav.hopBackMM  = 0;
	s_nav.hopBlockEdge = NAV_EDGE_NONE;
	s_nav.obstNum    = 0u;
	s_nav.loadGroup   = (uint8_t)NAV_TASK_G_ORDER1;

	for (i = 0u; i < (uint8_t)NAV_TASK_GROUP_NUM; i++)
	{
		for (k = 0u; k < (uint8_t)NAV_TASK_GROUP_LEN; k++)
		{
			s_nav.task[i][k] = 0u;
		}
	}
	s_nav.taskGot = 0u;

	s_nav.okGet   = 0u;
	s_nav.okPut   = 0u;
	s_nav.errGet  = 0u;
	s_nav.errPut  = 0u;
	s_nav.skip    = 0u;
	s_nav.cntLoad = 0u;
	s_nav.codeLen = 0u;
	s_nav.code[0] = '\0';
}

/**
 * @brief  装订正式路线表
 * @retval true = 已装订
 * @note   只换地图，不改导航状态；调用方负责 nav_Reset()
 * @author camelliahm
 */
#if DBG_UART
bool nav_LoadDefault(void)
{
	return nav_Load(s_defaultMap, NAV_DEFAULT_NUM);
}

/**
 * @brief  装订调试测试表
 * @param  plan 测试表号 NAV_TEST_CHASSIS / PATH / SPIN_CCW / SPIN_CW
 * @retval true = 已装订；false = 未编译测试表或表号非法
 * @note   测试表由 NAV_TEST_PLAN 开关编译，默认 0 时一律返回 false
 * @author camelliahm
 */
bool nav_LoadTest(uint8_t plan)
{
#if NAV_TEST_PLAN
	if (plan == (uint8_t)NAV_TEST_CHASSIS)
	{
		return nav_Load(s_testChassisMap, NAV_TEST_CHASSIS_NUM);
	}

	if (plan == (uint8_t)NAV_TEST_PATH)
	{
		return nav_Load(s_testPathMap, NAV_TEST_PATH_NUM);
	}

	if (plan == (uint8_t)NAV_TEST_SPIN_CCW)
	{
		return nav_Load(s_spinCcwMap, NAV_SPIN_CCW_NUM);
	}

	if (plan == (uint8_t)NAV_TEST_SPIN_CW)
	{
		return nav_Load(s_spinCwMap, NAV_SPIN_CW_NUM);
	}

	if (plan == (uint8_t)NAV_TEST_NODEPATH)
	{
		return nav_Load(s_nodePathMap, NAV_NODE_PATH_MAP_NUM);
	}
#else
	(void)plan;
#endif

	return false;
}
#endif

/**
 * @brief  选择启停区（现场抽签结果）
 * @param  sel 1 = 启停区 1，2 = 启停区 2；其他值忽略
 * @note   只影响首末两段的位移折算，须在启动前设定
 * @author camelliahm
 */
void nav_SetStart(uint8_t sel)
{
	if ((sel == 1u) || (sel == 2u))
	{
		s_nav.startSel = sel;
		nav_PathSetStart(sel);		//图的 S 节点与起点边随之改写，找路才与抽签一致
	}
}

/**
 * @brief  读当前选定的启停区号
 * @retval 1 或 2
 * @author camelliahm
 */
uint8_t nav_GetStart(void)
{
	return s_nav.startSel;
}

/**
 * @brief  请求从第一个航段开始执行（只置标志，不直接改状态）
 * @note   调用方通常是状态机任务，优先级低于控制环任务；直接写 s_nav 会在
 *         装载中途被抢占，让控制环读到半新半旧的段基准。改由 nav_Step()
 *         在控制环上下文里统一装载，该跨任务窗口即被消除
 * @author camelliahm
 */
void nav_Start(void)
{
	s_nav.pendStart = 1u;
}

/**
 * @brief  中止导航并清速度
 * @note   正常路径由 nav_Step() 在控制环上下文里调用（离开 RUNNING 时归位）；
 *         外部调用亦可，但需自行承担与 nav_Step() 的并发
 * @author camelliahm
 */
void nav_Abort(void)
{
	s_nav.state = NAV_ABORT;

	if (s_testSpin != 0u)
	{
		s_testSpin      = 0u;	//先清标志，控制环当拍即停手
		s_nav.brakeStep = (uint8_t)CHASSIS_MOTOR_NUM;	//零速改由 nav_Step 逐拍补，四拍覆盖四轮
	}
	s_testSpin = 0u;

	chassis.vx = 0;
	chassis.vy = 0;
	chassis.w  = 0;
}

/**
 * @brief  启动 READY 态纯自转测试：装订「一个 TURN + END」表
 * @param  dir 1 = 逆时针、0 = 顺时针
 * @note   与 nav_Start() 同样只投启动请求，实际装载在控制环上下文里完成。
 *         置位测试标志后 nav_Step() 在 READY 下也继续推进 TURN 段，
 *         姿态环判据与正式 TURN 段完全一致；跑完自动清标志、停在 READY
 * @author camelliahm
 */
void nav_TestSpin(uint8_t dir)
{
#if NAV_TEST_PLAN
	bool ok;

	if (dir != 0u)
	{
		ok = nav_Load(s_spinCcwMap, NAV_SPIN_CCW_NUM);
	}
	else
	{
		ok = nav_Load(s_spinCwMap, NAV_SPIN_CW_NUM);
	}

	if (ok == true)
	{
		/* 复用下发的启动错时窗口：chassis_SendWheelVel() 只在"进入状态后
		 * CHASSIS_SOFTSTART_MS 内"逐轮放行，READY 的 stateTick 早已过期，
		 * 不刷新就会退化成四轮同时发。刷新后自转也走逐轮放行 */
		chassis.stateTick = xTaskGetTickCount();

		s_nav.state     = NAV_IDLE;
		s_nav.pendStart = 1u;	//交由控制环上下文装载，与 nav_Start() 同路径
		s_testSpin      = 1u;
	}
#else
	(void)dir;
#endif
}

/**
 * @brief  查询测试自转是否进行中
 * @retval 1 = 进行中；0 = 无
 * @author camelliahm
 */
uint8_t nav_TestSpinActive(void)
{
	return s_testSpin;
}

/**
 * @brief  编排层周期推进（控制环调用，5ms）
 * @note   在 contract_ControlStep() 的 RUNNING 闸门**之前**调用是必须的：
 *         本函数自带"离开 RUNNING 即中止并交还控制权"的归位逻辑，放到
 *         闸门之后会让该逻辑永远不可达 —— 于是停车或急停后再进 RUNNING，
 *         导航会拿着失效的段基准接着往下跑。
 *         只写 chassis.vx/vy/w 与 chassis.yawTarget，不直接驱动车轮
 * @author camelliahm
 */
void nav_Step(void)
{
	uint32_t tmo;

	/* 停机逐轮放行：每拍补一台零速，四拍走完整圈。
	 * 放在一切状态判定之前 —— 收尾后 state 已不是 NAV_RUN，这里若也 return，
	 * 剩余几轮的残留速度就没人覆盖了。制动期间不接受新的启动请求 */
	if (s_nav.brakeStep != 0u)
	{
		chassis_BrakeWheels();
		s_nav.brakeStep--;
		return;
	}

	//启动请求在本上下文消费：装载过程不会被状态机任务打断
	if (s_nav.pendStart)
	{
		s_nav.pendStart = 0u;
		nav_Begin();
	}

	if (s_nav.state != NAV_RUN)
	{
		return;
	}

	//一旦离开 RUNNING（故障 / 急停 / 被停车），立即交出控制权
	//测试自转是唯一例外：READY 下照常推进，好让 TURN 段在不起步整车的前提下转完
	if ((chassis.state != CHS_RUNNING) &&
		!((s_testSpin != 0u) && (chassis.state == CHS_READY)))
	{
		nav_Abort();
		return;
	}

	nav_ObserveObst();		//看到就记：转向 / 作业段的观测也留档，供后面找路用

	//单段超时（按段取）：逻辑失败，跳过续走（不升级成 FAULT 中止）
	tmo = s_nav.map[s_nav.seg].timeout;
	if (tmo == 0u)
	{
		tmo = NAV_SEG_TIMEOUT_MS;
	}

	if ((xTaskGetTickCount() - s_nav.segTick) > pdMS_TO_TICKS(tmo))
	{
		//路径跳转段超时：车停在走廊中间，继续按目标节点展开后续段会越走越偏
		if (s_nav.map[s_nav.seg].type == (uint8_t)NAV_SEG_HOP)
		{
			nav_Abort();
			return;
		}

		nav_SkipSeg();
		return;
	}

	if (nav_SegStep() == 0u)
	{
		return;
	}

	nav_RebaseSegEnd();		//段完成：按理想值重基准，误差不跨段累积
	s_nav.seg++;

	if ((s_nav.seg >= s_nav.mapNum) || (s_nav.map[s_nav.seg].type == NAV_SEG_END))
	{
		chassis.vx = 0;
		chassis.vy = 0;
		chassis.w  = 0;

		//测试自转：转完直接回空闲，停在 READY 等下一次命令。
		//不置 NAV_DONE —— 否则会被状态机的"READY && NAV_DONE → 回 IDLE"收尾逻辑踢走。
		//先清标志让控制环停手，零速交由 brakeStep 逐拍补发，四拍覆盖四轮
		if (s_testSpin != 0u)
		{
			s_testSpin      = 0u;
			s_nav.brakeStep = (uint8_t)CHASSIS_MOTOR_NUM;
			s_nav.state     = NAV_IDLE;
			return;
		}

		contract_PostEvent(EV_STOP, 0);		//复用现成的减速停链路收尾
		s_nav.state = NAV_DONE;
		return;
	}

	nav_SegStart();
}
