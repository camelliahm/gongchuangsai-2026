#include "nav_priv.h"
#include "nav_geom.h"
#include "avoid.h"
#include <math.h>

//编排层航段实现：平移 / 横移到位判据、对准段、装载段、取放段

#define NAV_STRAFE_CRAB_RATIO	(0.0f)	//横移斜行比例：vy = 比例 × vx；0 = 纯横移（斜行试验已关）

/**
 * @brief  平移 / 横移段：按"位移在段方向上的投影"判到位并给速度
 * @retval 1 = 已到位；0 = 进行中
 * @note   前进(+y) 映射到 (-sin, cos)，右移(+x) 映射到 (cos, sin)；
 *         沿机头轴的一族 = 前进 / 位号步进 / 回基准位，横移族 = 横移 / 启停区；
 *         位移来源由 nav_SegStart() 定（平移取段值，横移按位号折算），本函数只看 s_nav.segDisp
 * @author camelliahm
 */
uint8_t nav_MotionStep(void)
{
	const NavSeg_t *seg = &s_nav.map[s_nav.seg];
	float rad;
	float dx;
	float dy;
	float proj;
	float left;
	int32_t disp;
	int16_t v;
	uint8_t alongYaw;

	/* 车体轴在本段起始航向下映射到里程计坐标：
	 * 前进(+y) → (-sin, cos)，右移(+x) → (cos, sin) */
	rad  = s_nav.startYaw * NAV_DEG2RAD;
	dx   = chassisDrive.odomX - s_nav.startX;
	dy   = chassisDrive.odomY - s_nav.startY;
	disp = s_nav.segDisp;

	//沿机头轴：前进 / 位号步进 / 回基准位；横移轴：横移 / 启停区
	alongYaw = ((seg->type == NAV_SEG_FORWARD) || (seg->type == NAV_SEG_RING)
			|| (seg->type == NAV_SEG_STACK) || (seg->type == NAV_SEG_RING_BASE)) ? 1u : 0u;

	if (alongYaw != 0u)
	{
		proj = dx * (-sinf(rad)) + dy * cosf(rad);
	}
	else
	{
		proj = dx * cosf(rad) + dy * sinf(rad);
	}

	if (disp < 0) { proj = -proj; }

	left = (float)disp;
	if (left < 0.0f) { left = -left; }
	left -= proj;

	if (left <= 0.0f)
	{
		chassis.vx = 0;
		chassis.vy = 0;
		return 1u;
	}

	//进入减速窗口后降速，减小过冲；到位判据仍按剩余距离
	v = (left <= (float)NAV_DECEL_MM) ? (int16_t)NAV_DECEL_VEL : seg->speed;
	if (disp < 0) { v = (int16_t)(-v); }

	if (alongYaw != 0u)
	{
		chassis.vx = 0;
		chassis.vy = v;
	}
	else
	{
		chassis.vx = v;
		chassis.vy = (int16_t)((float)v * NAV_STRAFE_CRAB_RATIO);	//斜行：横移同时带一点前后
	}

	return 0u;
}

/**
 * @brief  把机头转到本边方向（换向就转）
 * @param  dirW 本边的世界方向 NAV_DIR_*
 * @note   只设目标航向并切到对准相位，实际转动由姿态环完成；
 *         换向才转是为了让前视视觉始终朝向前进方向
 * @author camelliahm
 */
static void nav_HopFaceStart(uint8_t dirW)
{
	float desired = s_nav.yaw0 + (float)dirW * 90.0f;

	s_nav.targetYaw   = chassisDrive.odomYawCont + nav_WrapDeg(desired - chassisDrive.odomYawCont);
	chassis.yawTarget = s_nav.targetYaw;
	chassis.vx        = 0;
	chassis.vy        = 0;
	s_nav.hopPhase    = 3u;
	s_nav.hold        = 0u;
}

/**
 * @brief  进入本段的到达转向：把目标航向设成"世界到达方向"，并清零平移速度
 * @note   目标角取离当前连续航向最近的等价角，避免把 360° 的倍数差当成转向误差
 * @author camelliahm
 */
static void nav_HopTurnStart(void)
{
	float desired = s_nav.yaw0 + (float)s_nav.hopDir * 90.0f;

	s_nav.targetYaw   = chassisDrive.odomYawCont + nav_WrapDeg(desired - chassisDrive.odomYawCont);
	chassis.yawTarget = s_nav.targetYaw;
	s_nav.hopPhase    = 1u;
	s_nav.hold        = 0u;
	chassis.vx        = 0;
	chassis.vy        = 0;
}

/**
 * @brief  路径跳转段：按找路得到的节点序列逐边平移，走完再转到到达方向
 * @retval 1 = 本段完成；0 = 进行中或已跳过
 * @note   平移期间机头保持不变（全向底盘只平移），转向集中到段末一次；
 *         每条边走完把位移基准挪到当前点，故单条边的误差不跨边累积。
 *         遇到障碍且本边"走不完"时，先反向退回本边起点，标堵该边后重新找路
 * @author camelliahm
 */
uint8_t nav_HopStep(void)
{
	const NavSeg_t *seg = &s_nav.map[s_nav.seg];
	float rad;
	float dx;
	float dy;
	float projF;
	float projR;
	float proj;
	float err;
	int32_t dxw;
	int32_t dyw;
	int32_t len;
	int32_t left;
	int32_t d;
	int32_t dCross;
	int16_t v;
	uint8_t from;
	uint8_t to;
	uint8_t dirW;
	uint8_t rel;
	uint8_t k;

	//到达转向阶段：只等姿态环收敛并保持，不再平移
	if (s_nav.hopPhase == 1u)
	{
		chassis.vx = 0;
		chassis.vy = 0;

		err = chassisDrive.odomYawCont - s_nav.targetYaw;
		if (err < 0.0f) { err = -err; }

		if (err > NAV_TURN_WINDOW_DEG)
		{
			s_nav.hold = 0u;
			return 0u;
		}

		s_nav.hold++;
		if (s_nav.hold < NAV_TURN_HOLD_CNT)
		{
			return 0u;
		}

		s_nav.curNode = s_nav.hopTarget;	//本段走完：车已在目标节点上
		return 1u;
	}

	//换向对准阶段：转到本边方向后再平移
	if (s_nav.hopPhase == 3u)
	{
		chassis.vx = 0;
		chassis.vy = 0;

		err = chassisDrive.odomYawCont - s_nav.targetYaw;
		if (err < 0.0f) { err = -err; }

		if (err > NAV_TURN_WINDOW_DEG)
		{
			s_nav.hold = 0u;
			return 0u;
		}

		s_nav.hold++;
		if (s_nav.hold < NAV_TURN_HOLD_CNT)
		{
			return 0u;
		}

		//转到位：从当前位置重新起算这一边的位移基准
		s_nav.hold   = 0u;
		s_nav.startX = chassisDrive.odomX;
		s_nav.startY = chassisDrive.odomY;
		s_nav.startYaw = nav_WrapDeg(chassisDrive.odomYawCont);
		s_nav.hopPhase = 0u;
		return 0u;
	}

	//序列走完（或起点即终点）：转到达方向
	if ((s_nav.hopIdx + 1u) >= s_nav.hopLen)
	{
		nav_HopTurnStart();
		return 0u;
	}

	from = s_nav.hopPath[s_nav.hopIdx];
	to   = s_nav.hopPath[s_nav.hopIdx + 1u];

	//节点的坐标是正交布局，故一条边只沿一个轴：先定走向，再取该轴的长度
	dxw = (int32_t)nav_PathNodeX(to) - (int32_t)nav_PathNodeX(from);
	dyw = (int32_t)nav_PathNodeY(to) - (int32_t)nav_PathNodeY(from);

	if (dxw != 0)
	{
		dirW = (dxw > 0) ? (uint8_t)NAV_DIR_PX : (uint8_t)NAV_DIR_NX;
		len  = (dxw > 0) ? dxw : -dxw;
	}
	else
	{
		dirW = (dyw > 0) ? (uint8_t)NAV_DIR_PY : (uint8_t)NAV_DIR_NY;
		len  = (dyw > 0) ? dyw : -dyw;
	}

	//把已走位移分解到车体系：projF 沿机头、projR 沿车体右向
	//（机头在 HOP 内会逐边转向，故基准取当前航向，而不是段入口航向）
	rad   = chassisDrive.odomYawCont * NAV_DEG2RAD;
	dx    = chassisDrive.odomX - s_nav.startX;
	dy    = chassisDrive.odomY - s_nav.startY;
	projF = dx * (-sinf(rad)) + dy * cosf(rad);
	projR = dx * cosf(rad) + dy * sinf(rad);

	//机头与世界方向之差是 90° 的整数倍，故这条边必落在车体的前 / 左 / 后 / 右
	k   = (uint8_t)((int32_t)floorf((chassisDrive.odomYawCont - s_nav.yaw0) / 90.0f + 0.5f) & 3);
	rel = (uint8_t)((dirW + (uint8_t)NAV_DIR_NUM - k) & (uint8_t)(NAV_DIR_NUM - 1u));

	//换向就转：本边不在机头正前方时先转过去，前视视觉才朝着运动方向
	if (rel != 0u)
	{
		nav_HopFaceStart(dirW);
		return 0u;
	}

	switch (rel)
	{
	case 1u:  proj = -projR; break;		//左
	case 2u:  proj = -projF; break;		//后
	case 3u:  proj =  projR; break;		//右
	default:  proj =  projF; break;		//前
	}

	//遇障退回阶段：沿当前边反向退回起点；退完标堵并重找
	if (s_nav.hopPhase == 2u)
	{
		left = s_nav.hopBackMM + (int32_t)proj;		//反向走时 proj 为负，加到 0 即回到起点

		if (left <= 0)
		{
			if (s_nav.hopBlockEdge == NAV_EDGE_NONE)
			{
				nav_Abort();		//查不到边号：位姿与图对不上，停车保安全
				return 0u;
			}

			s_nav.hopBlocked |= (uint16_t)(1u << s_nav.hopBlockEdge);
			s_nav.curNode     = from;
			s_nav.startX      = chassisDrive.odomX;
			s_nav.startY      = chassisDrive.odomY;
			s_nav.hopIdx      = 0u;
			s_nav.hopPhase    = 0u;
			nav_BlockKnownObst();		//记忆里压边的障碍也一并算堵边
			s_nav.hopLen      = nav_PathFind(from, s_nav.hopTarget, s_nav.hopBlocked,
											 nav_HeadingIdx(), s_nav.hopPath,
											 (uint8_t)NAV_PATH_NODE_MAX);

			if (s_nav.hopLen == 0u)
			{
				/* 所有通路都堵：车已退回本边起点、无路可走。
				 * 不能"跳过续走" —— 后续段都假设车在目标节点上，会按错误的起点继续跑；
				 * 停车比跑到场地外安全 */
				nav_Abort();
			}

			return 0u;
		}

		v = (left <= (int32_t)NAV_DECEL_MM) ? (int16_t)NAV_DECEL_VEL : seg->speed;
		if (v <= 0)
		{
			v = (int16_t)NAV_DECEL_VEL;
		}

		//反向驱动：把平移方向的符号取反
		switch (rel)
		{
		case 1u:  chassis.vx = v;             chassis.vy = 0;             break;	//原左移 → 右移
		case 2u:  chassis.vx = 0;             chassis.vy = v;             break;	//原后退 → 前进
		case 3u:  chassis.vx = (int16_t)(-v); chassis.vy = 0;             break;	//原右移 → 左移
		default:  chassis.vx = 0;             chassis.vy = (int16_t)(-v); break;	//原前进 → 后退
		}

		return 0u;
	}

	left = len - (int32_t)proj;
	if (left <= 0)
	{
		//这条边走完：位移基准挪到当前点，再切下一条
		s_nav.hopIdx++;
		s_nav.startX = chassisDrive.odomX;
		s_nav.startY = chassisDrive.odomY;
		s_nav.startYaw = nav_WrapDeg(chassisDrive.odomYawCont);
		chassis.vx = 0;
		chassis.vy = 0;
		return 0u;
	}

	/* 遇障判据：把障碍位置投影到"本边方向"——along 为沿边距离、cross 为横向偏离；
	 * 只有障碍确实落在本走廊宽度内、且沿边距离小于"剩余里程 + 余量"时才退回换路 */
	{
		int16_t obX = avoid_OffsetMM();		//横向(mm)：正 = 偏左
		int16_t obY = (int16_t)avoid_RemainMM();	//纵向(mm)
		float   ex  = 0.0f;
		float   ey  = 0.0f;

		switch (rel)
		{
		case 1u:  ex =  1.0f; ey =  0.0f; break;	//边在左
		case 2u:  ex =  0.0f; ey = -1.0f; break;	//边在后
		case 3u:  ex = -1.0f; ey =  0.0f; break;	//边在右
		default:  ex =  0.0f; ey =  1.0f; break;	//边在前
		}

		d      = (int32_t)((float)obX * ex + (float)obY * ey);		//沿边
		dCross = (int32_t)((float)obX * (-ey) + (float)obY * ex);	//横向偏离

		if ((avoid_Obst() == true) && (d > 0) &&
			(d < (left + (int32_t)NAV_AVOID_MARGIN_MM)) &&
			(dCross > -(int32_t)NAV_AVOID_HALF_MM) &&
			(dCross <  (int32_t)NAV_AVOID_HALF_MM))
		{
			s_nav.hopBlockEdge = nav_PathEdgeOf(from, to);
			s_nav.hopBackMM    = (proj > 0.0f) ? (int32_t)proj : 0;	//退回已走过的那一段
			s_nav.startX       = chassisDrive.odomX;
			s_nav.startY       = chassisDrive.odomY;
			s_nav.hopPhase     = 2u;
			chassis.vx         = 0;
			chassis.vy         = 0;
			return 0u;
		}
	}

	//进入减速窗口后降速，减小过冲；到位判据仍按剩余距离
	v = (left <= (int32_t)NAV_DECEL_MM) ? (int16_t)NAV_DECEL_VEL : seg->speed;
	if (v <= 0)
	{
		v = (int16_t)NAV_DECEL_VEL;
	}

	switch (rel)
	{
	case 1u:  chassis.vx = (int16_t)(-v); chassis.vy = 0;              break;	//左移
	case 2u:  chassis.vx = 0;             chassis.vy = (int16_t)(-v); break;	//后退
	case 3u:  chassis.vx = v;             chassis.vy = 0;              break;	//右移
	default:  chassis.vx = 0;             chassis.vy = v;              break;	//前进
	}

	return 0u;
}

/**
 * @brief  对准段：单次时限 + 超时重试，重试用尽才跳过续走
 * @retval 1 = 对准完成；0 = 进行中或已跳过
 * @author camelliahm
 */
uint8_t nav_AlignStep(void)
{
	uint8_t t;

	//重开尝试 / 跳过的那一周期也不留上一周期的残余速度
	chassis.vx = 0;
	chassis.vy = 0;

	t = nav_TryTimeout(NAV_ALIGN_TRY_TIMEOUT_MS, NAV_ALIGN_RETRY);

	if (t == 2u)
	{
		nav_SkipSeg();
		return 0u;
	}

	if (t == 1u)
	{
		s_nav.alignHold = 0u;		//重开一次尝试：从当前位置重新收敛
		return 0u;
	}

	return nav_AlignCtrl();
}

/**
 * @brief  装载段：每轮先等目标色、再对准、抓取前复查颜色、再抓取，装满 GRIP_LOAD_TOTAL 轮即完成
 * @retval 1 = 三轮装满；0 = 进行中或已跳过
 * @note   机构空闲时才发起下一轮，抓取失败按 NAV_LOAD_RETRY 重发（grip_LoadOnce 会清故障位）；
 *         前置条件不满足（状态不符 / 升降轴未标零）不重试，直接跳过续走；
 *         复查不符则退回等色步重来（本轮时限与重试都重算），长期卡住由段超时兜底
 * @author camelliahm
 */
uint8_t nav_LoadStep(void)
{
	uint8_t t;

	//机构动作期间车必须停稳，底盘只由对准步微调
	chassis.vx = 0;
	chassis.vy = 0;

	//每完成一轮装载计一次抓取（cntLoad 是本层影子，段入口随 grip_ResetLoad() 清零）
	if (grip.loadCount > s_nav.cntLoad)
	{
		s_nav.okGet  += (uint8_t)(grip.loadCount - s_nav.cntLoad);
		s_nav.cntLoad = grip.loadCount;
	}

	if (grip_AllLoaded() == true)
	{
		//装满后还有"物料盘归位"的收尾动作，等机构空闲才算本段走完
		return (grip_IsBusy() == false) ? 1u : 0u;
	}

	if (grip_IsBusy() == true)
	{
		return 0u;
	}

	//第 1 步：等本轮目标色（挑色抓取：转盘停位随机，先等到目标色再动手）
	if (s_nav.loadColored == 0u)
	{
		if (nav_ColorWait() == 0u)
		{
			return 0u;
		}

		s_nav.loadColored = 1u;
		s_nav.alignHold   = 0u;
		s_nav.tryTick     = tick_Now();	//对准计时从本轮重新起算
	}

	//第 2 步：视觉闭环对准
	if (s_nav.loadAligned == 0u)
	{
		t = nav_TryTimeout(NAV_ALIGN_TRY_TIMEOUT_MS, NAV_ALIGN_RETRY);
		if (t == 2u)
		{
			nav_SkipSeg();
			return 0u;
		}
		if (t == 1u)
		{
			s_nav.alignHold = 0u;
			return 0u;
		}

		if (nav_AlignCtrl() == 0u)
		{
			return 0u;
		}

		s_nav.loadAligned = 1u;
	}

	//第 3 步：抓取前复查颜色 —— 对准耗时期间转盘可能又转过一颗，不符就退回等色重来
	if (nav_ColorMatched() == 0u)
	{
		s_nav.loadColored = 0u;
		s_nav.loadAligned = 0u;
		s_nav.retry       = 0u;		//本轮重新开始：等色与对准的时限都重算
		s_nav.tryTick     = tick_Now();
		return 0u;
	}

	//第 4 步：发起一轮抓取
	if (grip.fault != 0u)		//上一轮失败：计数后重发，重试用尽才跳过续走
	{
		if (s_nav.retry >= NAV_LOAD_RETRY)
		{
			nav_SkipSeg();
			return 0u;
		}
		s_nav.retry++;
	}

	if (grip_LoadOnce() == false)
	{
		nav_SkipSeg();
		return 0u;
	}

	//下一轮回到等色步
	s_nav.loadColored = 0u;
	s_nav.loadAligned = 0u;
	s_nav.tryTick     = tick_Now();
	return 0u;
}

/**
 * @brief  取放段：车外目标区与物料盘之间搬一件，一次一个
 * @param  slot 物料盘槽位(1~GRIP_TRAY_POS_NUM)，由段值给定
 * @param  mode NAV_GRIP_UNLOAD = 平放卸料；NAV_GRIP_RELOAD = 取回；NAV_GRIP_STACK = 码垛卸料
 * @retval 1 = 本次取放已完成；0 = 进行中或已跳过
 * @note   车须已由上游平移段停在目标区前，本段只管一次取放；
 *         前置条件不满足（状态不符 / 升降轴未标零 / 槽位越界）直接跳过续走，不重试
 * @author camelliahm
 */
uint8_t nav_GripStep(uint8_t slot, uint8_t mode)
{
	bool ok = false;

	//机构动作期间车必须停稳
	chassis.vx = 0;
	chassis.vy = 0;

	if (s_nav.gripStarted == 0u)
	{
		switch (mode)
		{
		case NAV_GRIP_RELOAD:	ok = grip_ReloadOnce(slot); break;
		case NAV_GRIP_STACK:	ok = grip_StackOnce(slot);  break;
		default:				ok = grip_UnloadOnce(slot); break;
		}

		if (ok == false)
		{
			nav_SkipSeg();
			return 0u;
		}

		s_nav.gripStarted = 1u;
		return 0u;
	}

	if (grip_IsBusy() == true)
	{
		return 0u;
	}

	if (grip.fault != 0u)		//序列内部超时
	{
		nav_SkipSeg();
		return 0u;
	}

	//本次取放完成：取回算抓取，卸料 / 码垛算放置
	if (mode == NAV_GRIP_RELOAD)
	{
		s_nav.okGet++;
	}
	else
	{
		s_nav.okPut++;
	}

	return 1u;
}

/*---- 节点序列（#N 下发）----------------------------------------*/

static uint8_t  s_nodePath[NAV_NODE_PATH_MAX];			//节点序列（段号即节点号）
static uint8_t  s_nodePathNum;							//序列长度；0 = 未下发
static uint8_t  s_nodePathBuilt;						//1 = 已展开成 s_dynMap
static NavSeg_t s_dynMap[(NAV_NODE_PATH_MAX * 2u) + 1u];	//展开结果：每对节点 = 一段 HOP
static uint8_t  s_dynNum;								//展开后的段数（含 END）

/**
 * @brief  装订 #N 下发的节点序列
 * @param  digits 数字字符序列（'0'~'9'）  n 节点个数
 * @retval true = 合法并已装订；false = 越界或相邻节点之间没有直走廊
 * @note   NULL / n=0 表示清空；装订后需重新进 NODEPATH 段才会展开
 * @author camelliahm
 */
bool nav_NodePathSet(const char *digits, uint8_t n)
{
	uint8_t i;

	s_nodePathNum   = 0u;
	s_nodePathBuilt = 0u;

	if ((digits == NULL) || (n == 0u))
	{
		return true;
	}

	if ((n < 2u) || (n > (uint8_t)NAV_NODE_PATH_MAX))
	{
		return false;
	}

	for (i = 0u; i < n; i++)
	{
		if ((digits[i] < '0') || (digits[i] > '9'))
		{
			return false;
		}

		s_nodePath[i] = (uint8_t)(digits[i] - '0');

		if (s_nodePath[i] >= (uint8_t)NAV_NODE_NUM)
		{
			return false;
		}
	}

	for (i = 1u; i < n; i++)
	{
		if (nav_PathEdgeOf(s_nodePath[i - 1u], s_nodePath[i]) == NAV_EDGE_NONE)
		{
			return false;	//不相邻：整条拒绝，避免车走到一半没路
		}
	}

	s_nodePathNum = n;
	return true;
}

/**
 * @brief  节点序列段：首拍把序列展开成 HOP 段表，之后交给通用段执行
 * @retval 1 = 无序列可走（本段直接完成）；0 = 已展开，继续
 * @note   展开后 s_nav.map 指向 s_dynMap 并从第 0 段重开，故本函数只在首拍有实际动作
 * @author camelliahm
 */
uint8_t nav_NodePathStep(void)
{
	uint8_t i;
	uint8_t n = 0u;
	int16_t x0;
	int16_t y0;
	int16_t x1;
	int16_t y1;
	int32_t dx;
	int32_t dy;
	uint8_t dir;

	if (s_nodePathNum < 2u)
	{
		return 1u;
	}

	if (s_nodePathBuilt != 0u)
	{
		return 0u;
	}

	for (i = 1u; i < s_nodePathNum; i++)
	{
		x0 = nav_PathNodeX(s_nodePath[i - 1u]);
		y0 = nav_PathNodeY(s_nodePath[i - 1u]);
		x1 = nav_PathNodeX(s_nodePath[i]);
		y1 = nav_PathNodeY(s_nodePath[i]);

		dx = (int32_t)x1 - (int32_t)x0;
		dy = (int32_t)y1 - (int32_t)y0;

		if (dx > 0)			{ dir = NAV_DIR_PX; }
		else if (dx < 0)	{ dir = NAV_DIR_NX; }
		else if (dy > 0)	{ dir = NAV_DIR_PY; }
		else				{ dir = NAV_DIR_NY; }

		/* 每一对节点展开成一段 HOP：逐边先转到世界方向、再平移、带到位判据。
		 * 不用 TURN_ABS + FORWARD 拼：那条路的到位投影在换向后算不到边长，车会一直走 */
		s_dynMap[n].type    = (uint8_t)NAV_SEG_HOP;
		s_dynMap[n].value   = NAV_HOP(s_nodePath[i], dir);
		s_dynMap[n].speed   = NAV_MAP_SPEED_LANE;
		s_dynMap[n].timeout = NAV_HOP_TIMEOUT_MS;
		n++;
	}

	s_dynMap[n].type    = (uint8_t)NAV_SEG_END;
	s_dynMap[n].value   = 0;
	s_dynMap[n].speed   = 0;
	s_dynMap[n].timeout = 0u;
	n++;

	s_dynNum        = n;
	s_nodePathBuilt = 1u;

	//切到展开后的段表，从第 0 段重新开始
	s_nav.map    = s_dynMap;
	s_nav.mapNum = s_dynNum;
	s_nav.seg    = 0u;
	nav_SegStart();

	return 0u;
}
