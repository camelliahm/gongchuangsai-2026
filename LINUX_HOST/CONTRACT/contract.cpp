#include "contract.h"
#include "link.h"
#include "chassis_drive.h"
#include "lift_axis.h"
#include "grip_seq.h"
#include "input.h"
#include "nav.h"
#include "avoid.h"
#include "vision.h"
#include "dbg_uart.h"
#include "tick.h"

#include <condition_variable>
#include <cstring>
#include <deque>
#include <mutex>
#include <thread>
#include <chrono>

//底盘应用层（上位机侧）：状态镜像 + 系统级调度（不含控制算法）

__IO Chassis_t chassis;	//全局黑板：跨层共享的底盘状态

//事件队列：本侧只把停车 / 急停转成系统段请求发给 F4，事件稀疏，8 条足够
#define CHASSIS_EVT_QUEUE_LEN	(8)		//事件队列深度
#define CHASSIS_STATE_WAIT_MS	(LINK_UI_PERIOD_MS)	//STATE 任务的等待超时，兼作显示帧检查节拍

typedef struct {
	ChassisEvent_t ev;		//事件码
	uint32_t       param;	//事件参数
} ChassisEvtMsg_t;

static std::deque<ChassisEvtMsg_t> s_evtQueue;	//待转发的请求队列（替代 FreeRTOS 队列）
static std::mutex                  s_evtMutex;	//队列锁
static std::condition_variable     s_evtCond;	//投递即唤醒 STATE 任务

static uint16_t s_statSeq = 0xFFFFu;	//上一帧已消费的 STAT 序号（0xFFFF = 尚未收到）
static uint8_t  s_dock;					//上一帧已装订的启停区，变化时才重装订
static uint8_t  s_uiPage  = 0xFFu;		//页请求：0xFF = 无；0 = 任务码页；1 = 统计页

/*---- 状态镜像 ----------------------------------------------------*/

/**
 * @brief  把最新的 STAT 帧刷进各模块镜像
 * @note   只在收到新帧（seq 变化）时动作；进入 RUNNING 的那一刻启动导航 ——
 *         启停由 F4 的摁键产生，本侧只跟随，不自行迁移状态
 * @author camelliahm
 */
static void contract_Mirror(void)
{
	const LinkStat_t *st = link_Stat();
	uint8_t prev;

	if (st == NULL)
	{
		return;
	}

	if (st->seq == s_statSeq)
	{
		return;		//仍是上一帧
	}

	s_statSeq = st->seq;

	prev          = (uint8_t)chassis.state;
	chassis.state = (ChassisState_t)st->state;
	chassis.dock  = st->dock;
	chassis.mirrorTick = tick_Now();

	chassis_DriveMirror(st->odomX, st->odomY, st->yaw);
	lift_Mirror(st->liftHomed, st->liftReady, st->liftPos);
	grip_Mirror(st->gripPhase, st->gripBusy, st->gripFault, st->gripLoad);

	//启停区由 F4 的 PE3 抽签，变了才重装订（决定 S 节点与首段起点）
	if ((st->dock != 0u) && (st->dock != s_dock))
	{
		s_dock = st->dock;
		nav_SetStart(s_dock);
	}

	//进入 RUNNING：从第一段开始跑，并把屏切回任务码页（上一轮可能停在统计页）
	if ((st->state == (uint8_t)CHS_RUNNING) && (prev != (uint8_t)CHS_RUNNING))
	{
		nav_Start();
		s_uiPage = 0u;
	}
}

/*---- 导航帧发送 --------------------------------------------------*/

/**
 * @brief  按节拍把导航数据发一帧给 F4
 * @note   坐标是"算出来的"、速度是"目标的"，两者都在本侧产生；
 *         F4 只做运动学与四轮闭环，不参与决策
 * @author camelliahm
 */
static void contract_NavSend(void)
{
	static uint32_t s_navTick = 0u;		//上次发送时刻
	static uint16_t s_navSeq  = 0u;		//导航帧序号
	uint32_t now = tick_Now();
	LinkNav_t n;
	uint8_t  arg = 0u;

	if ((now - s_navTick) < tick_ToTicks(LINK_NAV_PERIOD_MS))
	{
		return;
	}

	s_navTick = now;

	(void)memset(&n, 0, sizeof(n));

	nav_GetWorldPos(&n.x, &n.y);
	n.yaw = nav_GetWorldYaw10();
	n.vx  = chassis.vx;
	n.vy  = chassis.vy;
	n.w   = chassis.w;
	n.seg = (uint8_t)nav_GetSeg();
	n.act = grip_TakeAction(&arg);		//取一个一次性动作码；取走即归 0
	n.arg = arg;
	n.seq = s_navSeq++;

	(void)link_SendNav(&n);
}

/*---- 事件与系统段 ------------------------------------------------*/

/**
 * @brief  投递状态机事件（非阻塞，队列满则丢弃）
 * @param  ev    事件
 * @param  param 事件参数
 * @note   投递方是控制环（nav_SkipSeg / nav_Step 收尾），绝不能在这里挂住；
 *         本侧没有状态机，事件在 STATE 任务里转成系统段请求发给 F4
 * @author camelliahm
 */
void contract_PostEvent(ChassisEvent_t ev, uint32_t param)
{
	ChassisEvtMsg_t msg;

	msg.ev    = ev;
	msg.param = param;

	std::lock_guard<std::mutex> lk(s_evtMutex);

	if (s_evtQueue.size() < (size_t)CHASSIS_EVT_QUEUE_LEN)
	{
		s_evtQueue.push_back(msg);
		s_evtCond.notify_one();
	}
}

/**
 * @brief  把一条事件转成系统段消息码
 * @param  ev 事件
 * @retval 消息码；0 = 本侧不代发（使能 / 启动由 F4 的摁键产生）
 * @author camelliahm
 */
static uint8_t contract_EvtToCmd(ChassisEvent_t ev)
{
	switch (ev)
	{
	case EV_STOP:  return (uint8_t)CMD_STOP;
	case EV_ESTOP: return (uint8_t)CMD_ESTOP;
	default:       return 0u;
	}
}

/*---- 对外接口 ----------------------------------------------------*/

/**
 * @brief  初始化，需在创建任务前调用
 * @note   各模块只做镜像槽位清零；里程计、机构状态要等第一帧 STAT 才有值
 * @author camelliahm
 */
void contract_Init(void)
{
	chassis.state      = CHS_IDLE;
	chassis.dock       = 0u;
	chassis.vx         = 0;
	chassis.vy         = 0;
	chassis.w          = 0;
	chassis.yawTarget  = 0.0f;
	chassis.mirrorTick = 0u;
	chassis.evtIgnored = 0u;

	s_statSeq = 0xFFFFu;
	s_dock    = 0u;

	chassis_DriveInit();	//里程计镜像清零
	lift_Init();			//升降轴镜像清零
	grip_Init();			//夹持机构镜像与动作码槽位清零
	avoid_Init();			//避障层状态
}

/*---- 任务体 ----*/

/**
 * @brief  控制环任务
 * @note   周期 CHASSIS_CTRL_PERIOD_MS，需保证节拍绝对稳定。
 *         本任务只负责"节拍"与状态相关的调度，算法在各模块内。
 * @author camelliahm
 */
void contract_CtrlTask(void)
{
	std::chrono::steady_clock::time_point next = std::chrono::steady_clock::now();

	for (;;)
	{
		contract_ControlStep();

		//绝对时刻累加：单次超时不会累积成长期漂移（等价 vTaskDelayUntil）
		next += std::chrono::milliseconds(CHASSIS_CTRL_PERIOD_MS);
		std::this_thread::sleep_until(next);
	}
}

/**
 * @brief  任务码与统计上屏（发显示帧，本侧不直接驱动屏）
 * @param  无
 * @note   只在任务码变化、或收到页请求时发一次：统计页只在收尾时刷，
 *         免得 F4 每轮回都重画一遍
 * @author camelliahm
 */
static void contract_UiStep(void)
{
	static char    lastCode[LINK_TASK_CODE_MAX];	//上次发出的任务码
	static uint8_t lastLen = 0u;					//上次发出的字符数
	char           code[LINK_TASK_CODE_MAX];		//本周期读到的任务码
	uint8_t        stat[4];							//okGet / okPut / errGet / errPut
	NavStats_t     st;
	uint8_t        n;
	uint8_t        i;
	uint8_t        page = 0u;
	uint8_t        send = 0u;

	n = nav_GetTaskCode(code, (uint8_t)sizeof(code));

	nav_GetStats(&st);
	stat[0] = st.okGet;
	stat[1] = st.okPut;
	stat[2] = st.errGet;
	stat[3] = st.errPut;

	if (s_uiPage != 0xFFu)
	{
		page     = s_uiPage;
		s_uiPage = 0xFFu;
		send     = 1u;
	}
	else if ((n != lastLen) || (memcmp(code, lastCode, n) != 0))
	{
		send = 1u;		//任务码变了：切回任务码页重画
	}

	if (send == 0u)
	{
		return;
	}

	for (i = 0u; i < (uint8_t)sizeof(lastCode); i++)
	{
		lastCode[i] = (i < n) ? code[i] : '\0';
	}

	lastLen = n;

	(void)link_SendUi(code, n, stat, page);
}

/**
 * @brief  状态机任务（本侧为低速后台）
 * @note   带超时等事件队列：事件 → 系统段请求；超时 → 显示帧检查。
 *         本任务优先级最低，不影响 5 ms 控制节拍
 * @author camelliahm
 */
void contract_StateTask(void)
{
	ChassisEvtMsg_t msg;

	for (;;)
	{
		bool got = false;

		{
			std::unique_lock<std::mutex> lk(s_evtMutex);

			got = s_evtCond.wait_for(lk, std::chrono::milliseconds(CHASSIS_STATE_WAIT_MS),
									 [&] { return !s_evtQueue.empty(); });

			if (got)
			{
				msg = s_evtQueue.front();
				s_evtQueue.pop_front();
			}
		}

		if (got)
		{
			uint8_t cmd = contract_EvtToCmd(msg.ev);

			if (cmd != 0u)
			{
				(void)link_SendSys(cmd);
			}
			else
			{
				chassis.evtIgnored++;	//使能 / 启动类事件由 F4 摁键产生，本侧不代发
			}
		}

		/* 收尾：F4 已停稳回到 READY 且导航跑完 → 先把统计页推到屏上，再复位导航。
		 * 统计值不过期，nav_Begin() 在下一轮启动时才清零，故屏上读数不受复位影响 */
		if ((chassis.state == CHS_READY) && (nav_GetState() == NAV_DONE))
		{
			s_uiPage = 1u;		//本轮结束：让 F4 切到统计页
			nav_Reset();
		}

		contract_UiStep();
		dbg_uart_Step();	//无线调试通道：命令解析 + 按周期发遥测（阻塞发送，故放本任务）
	}
}

/**
 * @brief  控制环周期内调用（每 CHASSIS_CTRL_PERIOD_MS 一次）
 * @note   编排顺序：输入搬运 → 状态镜像 → 链路判活 → 避障 → 编排层推进 → 下发导航帧。
 *         本侧没有底盘驱动：速度只写黑板，由 NAV 帧送去 F4
 * @author camelliahm
 */
void contract_ControlStep(void)
{
	//1. 输入：三路串口搬字节（视觉 1 / 视觉 2 / 板间链路）
	input_Step();
	vision1_Step();		//视觉模块 1 帧解析（物块颜色 + 对准相对距离）
	vision_Step();		//视觉模块 2 帧解析（障碍物 + 任务码）

	//2. 板间链路：收 STAT 并刷新镜像（状态、里程计、机构、启停区）
	link_Step();
	contract_Mirror();

	/* 3. 链路断流兜底：状态还是 RUNNING 但已 100 ms 没有 STAT ——
	 *    立刻停止下发速度并中止导航（F4 自己也会零速进故障，这边先交还控制权） */
	if ((chassis.state == CHS_RUNNING) && (link_Fresh() == 0u))
	{
		nav_Abort();
		chassis.vx = 0;
		chassis.vy = 0;
		chassis.w  = 0;
	}

	/* 4. 避障：必须在 nav_Step() 之前 —— 导航的障碍记忆要用当拍新帧换算世界坐标，
	 *    放在 nav_Step() 后面会永远读到上一拍，新鲜帧判据失效 */
	avoid_Step();

	/* 5. 编排层推进：内部自判状态，离开 RUNNING 即中止并交还控制权。
	 *    放在闸门之前是必须的 —— 它的归位逻辑靠"每周期都被调用"才能生效 */
	nav_Step();

	//6. 导航数据按节拍发给 F4（位姿 + 目标速度 + 段号 + 动作码）
	contract_NavSend();
}

/**
 * @brief  取状态名（调试打印用）
 * @param  s 状态枚举
 * @retval 状态名字符串；越界时返回 "UNKNOWN"
 * @author camelliahm
 */
const char *contract_StateName(ChassisState_t s)
{
	static const char *name[CHS_STATE_NUM] = {
		"IDLE", "READY", "RUNNING", "BRAKING", "FAULT", "ESTOP"
	};

	if (s < CHS_STATE_NUM)
	{
		return name[s];
	}

	return "UNKNOWN";
}
