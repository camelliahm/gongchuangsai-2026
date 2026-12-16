#include "contract.h"
#include "chassis_drive.h"
#include "auxiliary.h"
#include "lift_axis.h"
#include "grip_seq.h"
#include "input.h"
#include "link.h"
#include "screen.h"
#include "imu_filter.h"
#include "can.h"
#include "dbg_uart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "oled.h"

#include <string.h>

//底盘应用层：状态机 + 系统级调度（不含控制算法）

//静态存储期变量由启动代码清零；state / lastCmd 在 contract_Init() 中显式赋值
__IO Chassis_t chassis;	//全局黑板：跨层共享的底盘状态

#define ARRAY_SIZE(a)	(sizeof(a) / sizeof((a)[0]))	//数组元素个数

//事件队列：事件稀疏，8 条足够
#define CHASSIS_EVT_QUEUE_LEN	(8)	//状态机事件队列深度

//上屏节拍：屏指令是阻塞发送（115200 下最长约 6 ms），不能落在 5 ms 控制环上
#define CHASSIS_UI_PERIOD_MS	(200u)	//STATE 任务的等待超时，兼作上屏刷新周期

//调试通道打开时，STATE 任务按遥测周期醒（#R 可改），保证 10 Hz 及以上的帧率
#if DBG_UART
#define CHASSIS_STATE_WAIT_MS	(dbg_uart_WaitMs())
#else
#define CHASSIS_STATE_WAIT_MS	(CHASSIS_UI_PERIOD_MS)
#endif

typedef struct {
	ChassisEvent_t ev;	//事件码
	uint32_t       param;	//事件参数
} ChassisEvtMsg_t;

static QueueHandle_t s_evtQueue = NULL;	//状态机事件队列句柄

//任务统计缓存：由链路 UI 帧下发后暂存，本侧只负责上屏
static struct {
	uint8_t okGet;		//成功抓取次数
	uint8_t okPut;		//成功放置次数
	uint8_t errGet;		//抓取失败次数
	uint8_t errPut;		//放置失败次数
} s_stat = {0u, 0u, 0u, 0u};

static volatile uint8_t s_statPend = 0u;	//1 = 有新统计待上屏（控制环置位，STATE 任务消费）

//赛制固定：满载 12 抓 12 放，屏上按此显示进度
#define CHASSIS_STAT_GET_TOTAL	(12u)	//抓取满分
#define CHASSIS_STAT_PUT_TOTAL	(12u)	//放置满分

//任务码缓存：由链路 UI 帧下发（二维码解析在 LCB），本侧只负责上屏
static struct {
	char    code[LINK_TASK_CODE_MAX];	//ASCII 原文，末尾补 '\0'
	uint8_t len;						//有效字符数，0 = 尚未收到
	uint8_t fresh;						//1 = 有新任务码待上屏
} s_task;

static uint8_t s_dock = 1u;	//当前选定的启停区（1/2，PE3 切换，随上行状态报给 LCB）

/*---- 状态迁移表（EV_ESTOP 全局，在查表之前单独处理）----*/
typedef struct {
	ChassisState_t from;							//迁移前状态
	ChassisEvent_t ev;								//触发事件
	ChassisState_t to;								//迁移后状态
} ChassisTrans_t;

static const ChassisTrans_t s_transTable[] = {
	{ CHS_IDLE,    EV_ENABLE,      CHS_READY   },
	{ CHS_READY,   EV_START,       CHS_RUNNING },
	{ CHS_READY,   EV_DISABLE,     CHS_IDLE    },
	{ CHS_READY,   EV_FAULT,       CHS_FAULT   },	//使能后掉线同样要报故障
	{ CHS_RUNNING, EV_STOP,        CHS_BRAKING },
	{ CHS_RUNNING, EV_FAULT,       CHS_FAULT   },
	{ CHS_RUNNING, EV_DISABLE,     CHS_IDLE    },
	{ CHS_BRAKING, EV_ARRIVED,     CHS_READY   },
	{ CHS_BRAKING, EV_FAULT,       CHS_FAULT   },
	{ CHS_BRAKING, EV_DISABLE,     CHS_IDLE    },
	{ CHS_FAULT,   EV_CLEAR_FAULT, CHS_READY   },	//清除后回 READY，需重新 START
	{ CHS_FAULT,   EV_DISABLE,     CHS_IDLE    },
	{ CHS_ESTOP,   EV_CLEAR_FAULT, CHS_IDLE    },	//急停解除一律回 IDLE，须重新使能
};

/*---- 状态进入动作（只编排各模块动作，不含控制算法）----*/

/**
 * @brief  状态进入动作
 * @param  s 目标状态
 * @note   新增机构时，在下面各 case 里补一行该机构的使能/失能调用即可
 * @author camelliahm
 */
static void contract_OnEnter(ChassisState_t s)
{
	chassis.state     = s;
	chassis.stateTick = xTaskGetTickCount();

	switch (s)
	{
	case CHS_IDLE:
		//断使能，电机可自由拖动
		chassis_DriveBroadcast(0);
		chassis_ClearOnline();
		lift_SetEnable(false);
		lift_ClearOnline();
		grip_Safe();
		chassis.vx = 0; chassis.vy = 0; chassis.w = 0;
		break;

	case CHS_READY:
		/* 使能 + 打开定时上报；心跳重置为"现在"，
		 * 之后若在超时窗口内收不到帧即判掉线 */
		chassis_DriveBroadcast(1);
		chassis_EnableFeedback();
		chassis_ResetHeartbeat();
		lift_SetEnable(true);
		lift_EnableFeedback();
		chassis.vx = 0; chassis.vy = 0; chassis.w = 0;
		break;

	case CHS_RUNNING:
		//纯执行层：目标速度由 LCB 经链路 NAV 帧写入，本侧不做任务编排
		chassis.vx = 0; chassis.vy = 0; chassis.w = 0;
		chassis_DriveBroadcast(1);		//再使能一次：READY 那批若丢帧，起步前补上
		chassis_EnableFeedback();
		chassis_ResetOdom();			//每轮起步清里程计与航向基准
		break;

	case CHS_BRAKING:
		//只清目标速度；实际减速由控制环在 BRAKING 分支里逐周期下发零速
		chassis.vx = 0; chassis.vy = 0; chassis.w = 0;
		break;

	case CHS_FAULT:
	case CHS_ESTOP:
		//先清目标速度，再立即停止四台电机
		chassis.vx = 0; chassis.vy = 0; chassis.w = 0;
		chassis_DriveBroadcast(2);
		/* 升降轴单独处理：断使能立即撤扭矩并彻底断电，比 Stop_Now
		 * （保持使能的减速停止）更彻底；负载靠 T8 梯形丝杆自锁停住 */
		lift_SetEnable(false);
		grip_Safe();
		chassis.faultCnt++;
		break;

	default:
		break;
	}
}

/**
 * @brief  事件处理：查表迁移
 * @param  ev    事件
 * @param  param 事件参数（当前未使用）
 * @author camelliahm
 */
static void contract_Step(ChassisEvent_t ev, uint32_t param)
{
	uint8_t i;

	(void)param;

	//急停最高优先：任何状态都直接进入 ESTOP
	if ((ev == EV_ESTOP) && (chassis.state != CHS_ESTOP))
	{
		contract_OnEnter(CHS_ESTOP);
		return;
	}

	/* READY 下的启动前置：四轮必须都已回帧确认在线。
	 * READY 期间看门狗只观测不报故障，缺台时若放行 EV_START，RUNNING 里
	 * 那台从头到尾没上线的电机构不成"在线→掉线"跳变，就永远不会报故障。
	 * 因此缺台直接吃掉这次启动，车留在 READY —— 屏幕第 1 行的在线位图
	 * 会指出是哪台没上来，接线后重新摁键即可。 */
	if ((chassis.state == CHS_READY) && (ev == EV_START))
	{
		for (i = 0; i < CHASSIS_MOTOR_NUM; i++)
		{
			if (chassisMotor[i].online == 0u)
			{
				return;
			}
		}
	}

	for (i = 0; i < ARRAY_SIZE(s_transTable); i++)
	{
		if ((s_transTable[i].from == chassis.state) &&
			(s_transTable[i].ev   == ev))
		{
			contract_OnEnter(s_transTable[i].to);
			return;
		}
	}

	//当前状态不接受该事件：忽略并计数（调试时可观察 evtIgnored）
	chassis.evtIgnored++;
}

/*---- 消息处理（由 CAN 接收任务调用）----*/

/**
 * @brief  系统段消息（0x00~0x0F）：转投状态机事件
 * @retval true-已受理 false-段内无属主（计入 evtIgnored）
 * @note   板间链路 SYS 帧经伪帧 ExtId=0xFE 进入本函数（见 contract_LinkDrain）
 * @author camelliahm
 */
bool contract_SysCmd(ChassisCmd_t cmd, const CAN_Frame_t *f)
{
	(void)f;

	switch (cmd)
	{
	case CMD_ENABLE:      contract_PostEvent(EV_ENABLE, 0);      return true;
	case CMD_DISABLE:     contract_PostEvent(EV_DISABLE, 0);     return true;
	case CMD_START:       contract_PostEvent(EV_START, 0);       return true;
	case CMD_STOP:        contract_PostEvent(EV_STOP, 0);        return true;
	case CMD_ESTOP:       contract_PostEvent(EV_ESTOP, 0);       return true;
	case CMD_CLEAR_FAULT: contract_PostEvent(EV_CLEAR_FAULT, 0); return true;
	default:                                                     return false;
	}
}

/*---- 消息路由表：按"码 & mask"查表派发；新增模块加一行 ----*/
typedef struct {
	uint8_t          seg;		//段基址，如 CHASSIS_SEG_LIFT
	uint8_t          mask;		//段掩码，如 CHASSIS_SEG_MASK
	ChassisHandler_t handler;	//该段消息的属主模块
} ChassisRoute_t;

static const ChassisRoute_t s_routeTable[] = {
	{ CHASSIS_SEG_SYS,   CHASSIS_SEG_MASK, contract_SysCmd   },	//0x00~0x0F 系统
	{ CHASSIS_SEG_LIFT,  CHASSIS_SEG_MASK, aux_HandleCmd    },	//0x20~0x2F 升降轴
	{ CHASSIS_SEG_SERVO, CHASSIS_SEG_MASK, aux_HandleCmd    },	//0x30~0x3F 夹持机构（舵机）
};

/**
 * @brief  消息入口：按段查路由表，同步派发给属主模块
 * @param  f 收到的帧（已确认地址为本机）
 * @note   同一拍内处理完；无属主则忽略并计数，不当成错误
 * @author camelliahm
 */
static void contract_HandleCmd(const CAN_Frame_t *f)
{
	ChassisCmd_t cmd = (ChassisCmd_t)f->Data[0];
	uint8_t i;

	for (i = 0; i < ARRAY_SIZE(s_routeTable); i++)
	{
		if ((cmd & s_routeTable[i].mask) == s_routeTable[i].seg)
		{
			if (s_routeTable[i].handler(cmd, f))
			{
				chassis.lastCmd = cmd;
				return;
			}
		}
	}

	//段未注册 / 段内未知码：忽略并计数（调试时可观察 evtIgnored）
	chassis.evtIgnored++;
	chassis.lastCmd = cmd;
}

/*---- 对外接口 ----*/

/**
 * @brief  初始化（创建事件队列），需在创建任务前调用
 * @note   依次初始化事件队列、底盘驱动层、辅助机构层
 * @author camelliahm
 */
void contract_Init(void)
{
	s_evtQueue = xQueueCreate(CHASSIS_EVT_QUEUE_LEN, sizeof(ChassisEvtMsg_t));
	configASSERT(s_evtQueue != NULL);

	chassis.state     = CHS_IDLE;
	chassis.lastCmd   = CMD_NONE;
	chassis.yawTarget = 0.0f;

	chassis_DriveInit();	//四轮槽位、里程计、姿态环 PID
	aux_Init();				//升降轴槽位
}

/**
 * @brief  处理一帧接收报文：按地址分流
 * @param  f 收到的帧
 * @note   0xFE → 消息；0x01~0x04 → 四轮反馈；0x05 → 升降轴反馈；
 *         其余地址（含 0x00 广播）忽略
 * @author camelliahm
 */
void contract_HandleFrame(const CAN_Frame_t *f)
{
	uint8_t addr = (uint8_t)((f->ExtId >> 8) & 0xFFu);

	if (addr == CHASSIS_ADDR_HOST)
	{
		contract_HandleCmd(f);
	}
	else if (addr == CHASSIS_ADDR_LIFT)
	{
		aux_HandleLiftFeedback(f);
	}
	else if ((addr >= CHASSIS_ADDR_MOTOR_BASE) &&
			 (addr <  (CHASSIS_ADDR_MOTOR_BASE + CHASSIS_MOTOR_NUM)))
	{
		chassis_HandleFeedback((uint8_t)(addr - CHASSIS_ADDR_MOTOR_BASE), f);
	}
	//其它地址（含 0x00 广播）：忽略
}

/**
 * @brief  投递状态机事件（非阻塞，队列满则丢弃）
 * @param  ev    事件
 * @param  param 事件参数
 * @note   投递方可能是控制环，绝不能在这里挂住，故超时为 0
 * @author camelliahm
 */
void contract_PostEvent(ChassisEvent_t ev, uint32_t param)
{
	ChassisEvtMsg_t msg;

	if (s_evtQueue == NULL)
	{
		return;
	}

	msg.ev    = ev;
	msg.param = param;

	//非阻塞投递：投递方可能是控制环，绝不能在这里挂住
	(void)xQueueSend(s_evtQueue, &msg, 0);
}

/*---- 任务体 ----*/

/**
 * @brief  控制环任务
 * @param  pvParameters 未使用
 * @note   周期 CHASSIS_CTRL_PERIOD_MS，需保证节拍绝对稳定。
 *         本任务只负责"节拍"与状态相关的调度，算法在各模块内。
 * @author camelliahm
 */
void contract_CtrlTask(void *pvParameters)
{
	TickType_t xLastWakeTime = xTaskGetTickCount();

	(void)pvParameters;

	for (;;)
	{
		contract_ControlStep();

		//保证固定周期，不随其他任务波动
		vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(CHASSIS_CTRL_PERIOD_MS));
	}
}

/**
 * @brief  CAN 接收任务
 * @param  pvParameters 未使用
 * @note   阻塞等待接收队列（CAN1_RX0 中断投递），
 *         取到帧后交由 contract_HandleFrame() 按地址分流
 * @author camelliahm
 */
void contract_CanRecvTask(void *pvParameters)
{
	CAN_Frame_t frame;

	(void)pvParameters;

	for (;;)
	{
		//超时 100ms 只为周期性回头；正常情况下中断一到就唤醒
		if (can_RecvFrame(&frame, 100))
		{
			contract_HandleFrame(&frame);
		}
	}
}

/**
 * @brief  比较两个字符串是否相同（不引入 string 库）
 * @param  a 字符串一  b 字符串二
 * @retval 1 = 相同
 * @author camelliahm
 */
static uint8_t contract_StrSame(const char *a, const char *b)
{
	while ((*a != '\0') && (*a == *b))
	{
		a++;
		b++;
	}

	return (*a == *b) ? 1u : 0u;
}

/**
 * @brief  上屏刷新：任务码有变化才整页重画
 * @note   只在本任务上下文调用。屏指令是阻塞发送（每条约 2 ms），故不放进 5 ms 控制环；
 *         统计不在这里刷，见 contract_UiShowStat()
 * @author camelliahm
 */
static void contract_UiStep(void)
{
	static char     lastCode[LINK_TASK_CODE_MAX];	//屏上当前显示的任务码
	char            code[LINK_TASK_CODE_MAX];		//本周期要显示的任务码
	uint8_t         n;								//任务码字符数，0 = 尚未取到
	uint8_t         i;

	dbg_uart_Step();	//无线调试通道：命令解析 + 按周期发遥测（阻塞发送，故放本任务）

	//纯执行层不解析二维码：任务码由链路 UI 帧下发
	if (s_task.fresh == 0u)
	{
		return;
	}

	s_task.fresh = 0u;
	n = s_task.len;

	//没有任务码时不动，避免把屏上已有显示清空
	if (n == 0u)
	{
		return;
	}

	for (i = 0u; (i < n) && (i < (uint8_t)(sizeof(code) - 1u)); i++)
	{
		code[i] = s_task.code[i];
	}
	code[i] = '\0';

	if (contract_StrSame(code, lastCode) != 0u)
	{
		return;
	}

	//先切回任务码页（上一轮结束时停在统计页），再整块重画两行
	(void)screen_Page(SCREEN_PAGE_TASK);
	screen_ShowTask(code);

	for (i = 0u; i < (uint8_t)sizeof(lastCode); i++)
	{
		lastCode[i] = code[i];
		if (code[i] == '\0')
		{
			break;
		}
	}
}

/**
 * @brief  任务统计上屏：切到统计页并刷新抓取 / 放置（必要时失败）
 * @param  无
 * @note   统计值由上位机经链路 UI 帧下发，本侧只做显示；
 *         满分沿用 CHASSIS_STAT_*_TOTAL（赛制固定 12/12）
 * @author camelliahm
 */
static void contract_UiShowStat(void)
{
	(void)screen_Page(SCREEN_PAGE_STAT);
	screen_ShowGet(s_stat.okGet, (uint8_t)CHASSIS_STAT_GET_TOTAL);
	screen_ShowPut(s_stat.okPut, (uint8_t)CHASSIS_STAT_PUT_TOTAL);
	screen_ShowErr(s_stat.errGet, s_stat.errPut);
}

/**
 * @brief  状态机任务
 * @param  pvParameters 未使用
 * @note   带超时等事件队列：超时与事件两条路都汇到上屏刷新，故本任务兼作低速后台。
 *         优先级最低，不影响 5 ms 控制节拍
 * @author camelliahm
 */
void contract_StateTask(void *pvParameters)
{
	ChassisEvtMsg_t msg;

	(void)pvParameters;

	for (;;)
	{
		if (xQueueReceive(s_evtQueue, &msg, pdMS_TO_TICKS(CHASSIS_STATE_WAIT_MS)) == pdPASS)
		{
			contract_Step(msg.ev, msg.param);
		}

		//任务收尾由 LCB 驱动：跑完后 LCB 下发统计页（UI 帧），本侧只负责上屏；
		//回 IDLE 由 LCB 经 SYS 帧发 CMD_DISABLE 触发
		//本侧不自判 NAV_DONE —— 纯执行层没有导航状态
		if (s_statPend != 0u)
		{
			s_statPend = 0u;
			contract_UiShowStat();	//屏指令阻塞，只在本任务做
		}

		contract_UiStep();
		oled_Step();
	}
}

/**
 * @brief  消费链路下行事件：系统段投状态机事件，UI 帧更新任务码与统计
 * @note   导航帧不进事件队列，直接放在 link 的 NAV 槽位；动作码一次性有效，
 *         与上一拍相同则不重复触发（LCB 触发后必须归 0）
 * @author camelliahm
 */
static void contract_LinkDrain(void)
{
	LinkEvt_t   evt;							//一条下行事件
	CAN_Frame_t f;								//转投给现有分派用的帧壳
	const LinkNav_t *nav;						//最新导航数据
	static uint8_t  lastAct = 0u;				//上一拍的动作码（去重用）

	while (link_TakeEvt(&evt) != 0u)
	{
		switch (evt.type)
		{
		case LINK_T_SYS:
			if (evt.len >= 1u)
			{
				(void)memset(&f, 0, sizeof(f));
				f.ExtId   = (uint32_t)CHASSIS_ADDR_HOST << 8;
				f.DLC     = 1u;
				f.Data[0] = evt.data[0];
				contract_HandleFrame(&f);
			}
			break;

		case LINK_T_UI:
			/* [0]=任务码长度(0~16) [1..n]=ASCII 原文 [n+1..n+4]=四项统计 [n+5]=目标页 */
			if ((evt.len >= 6u) && (evt.data[0] <= LINK_TASK_CODE_MAX) &&
				((uint8_t)(evt.data[0] + 6u) == evt.len))
			{
				uint8_t n = evt.data[0];
				uint8_t i;

				for (i = 0u; i < n; i++)
				{
					s_task.code[i] = (char)evt.data[1u + i];
				}
				s_task.code[n] = '\0';
				s_task.len     = n;

				s_stat.okGet  = evt.data[1u + n];
				s_stat.okPut  = evt.data[2u + n];
				s_stat.errGet = evt.data[3u + n];
				s_stat.errPut = evt.data[4u + n];

				//目标页：0 = 任务码页，1 = 统计页；两页互斥，只刷被指定的那一页
				if (evt.data[1u + n + 4u] != 0u)
				{
					s_statPend   = 1u;
					s_task.fresh = 0u;
				}
				else
				{
					s_task.fresh = 1u;
					s_statPend   = 0u;
				}
			}
			break;

		default:
			break;
		}
	}

	nav = link_Nav();

	//动作码：只在变化时触发一次，避免同一动作被反复重发
	if ((nav != NULL) && (nav->act != 0u) && (nav->act != lastAct))
	{
		(void)memset(&f, 0, sizeof(f));
		f.ExtId   = (uint32_t)CHASSIS_ADDR_HOST << 8;
		f.DLC     = 2u;
		f.Data[0] = nav->act;
		f.Data[1] = nav->arg;
		(void)aux_HandleCmd((ChassisCmd_t)nav->act, &f);
	}

	lastAct = (nav != NULL) ? nav->act : 0u;

	//速度：只在 RUNNING 下写入黑板，其余状态由状态机归零
	if ((nav != NULL) && (chassis.state == CHS_RUNNING))
	{
		chassis.vx = nav->vx;
		chassis.vy = nav->vy;
		chassis.w  = nav->w;
	}
}

/**
 * @brief  按节拍上行一组状态：状态机 + 里程计 + 机构反馈 + 启停区
 * @note   阻塞发送约 0.5 ms @460800；只在控制环里按 LINK_STAT_PERIOD_MS 触发
 * @author camelliahm
 */
static void contract_LinkReport(void)
{
	static uint32_t s_statTick = 0u;	//上次上行时刻
	static uint16_t s_statSeq  = 0u;	//上行帧序号
	uint32_t   now = xTaskGetTickCount();
	LinkStat_t st;

	if ((now - s_statTick) < pdMS_TO_TICKS(LINK_STAT_PERIOD_MS))
	{
		return;
	}

	s_statTick = now;

	(void)memset(&st, 0, sizeof(st));
	st.state     = (uint8_t)chassis.state;
	st.dock      = s_dock;
	st.liftHomed = lift.homed;
	st.liftReady = (lift.moving == 0u) ? 1u : 0u;
	st.gripPhase = grip.phase;
	st.gripBusy  = (grip.busy != 0u) ? 1u : 0u;
	st.gripFault = (grip.fault != 0u) ? 1u : 0u;
	st.gripLoad  = grip.loadCount;
	st.odomX     = (int16_t)chassisDrive.odomX;
	st.odomY     = (int16_t)chassisDrive.odomY;
	st.yaw       = (int16_t)(chassisDrive.odomYawCont * 10.0f);
	st.liftPos   = lift.pos;
	st.seq       = s_statSeq++;

	(void)link_SendStat(&st);
}

/**
 * @brief  控制环周期内调用（每 CHASSIS_CTRL_PERIOD_MS 一次）
 * @note   编排顺序：各模块看门狗 → 各模块周期判断 → 编排层推进 → 按状态驱动底盘。
 *         各模块内部只做"自己的事"，互不干涉，进行解耦式编排。
 * @author camelliahm
 */
void contract_ControlStep(void)
{
	//1. 各模块周期处理。输入汇聚层负责摁键自启动
	chassis_DriveWatchdog();	//看门狗可能投递 EV_FAULT；
	aux_Step();
	input_Step();  //（按下延时 3 s 后投 EV_ENABLE + EV_START），并刷新两路串口的在线标志
	aux_ManualStep();  //手动调参：消费 input 的手动意图，转调升降轴/夹持机构（IDLE/READY 下受理）

	/* 启停区切换：PE3 非手动短按产生一次事件，暂存在本侧，随上行状态帧报给 LCB */
	{
		uint8_t dock = input_DockPop();

		if (dock != 0u)
		{
			s_dock = dock;
		}
	}

	/* 板间链路：先收（导航 / 系统 / 显示帧），再按节拍回上行状态。
	 * 航向融合在本侧（BMI088 + 四轮编码器），LCB 不接陀螺仪，里程计只能由本侧算出后上行 */
	link_Step();
	contract_LinkDrain();   //导航 → 速度与动作码；系统段 → 状态机事件；UI → 任务码与统计
	contract_LinkReport();  //按 LINK_STAT_PERIOD_MS 上行一组状态

	screen_Step();  //串口屏上报帧解析（USART2；只收不阻塞，发送在 STATE 任务里）
	imu_filter_Step();  //BMI088 姿态实时更新（读陀螺仪/加速度计 → 低通+互补滤波）

	//2. 停车过程的停稳判断（可能投递 EV_ARRIVED）
	chassis_CheckBraking();

	/* 3. 链路失效兜底：RUNNING 下收不到导航数据就零速进故障，
	 *    否则会拿着最后一帧速度继续跑（串口没有 CAN 那样的硬件确认） */
	if ((chassis.state == CHS_RUNNING) && (link_Fresh() == 0u))
	{
		chassis.vx = 0; chassis.vy = 0; chassis.w = 0;
		contract_PostEvent(EV_FAULT, 0);
	}

	//4. 按状态驱动底盘：目标速度由 LCB 经链路 NAV 帧写入 chassis.vx/vy/w
	if (chassis.state == CHS_RUNNING)
	{
		chassis_DriveStep();	//里程计 → 逆运动学 → 姿态环 → 下发四轮
	}
	else if (chassis.state == CHS_BRAKING)
	{
		/* 减速停：目标速度已清零，这里逐周期重发零速，
		 * 覆盖同一周期内可能已下发的残留 RUNNING 速度指令 */
		chassis_BrakeWheels();
	}
	//其余状态（IDLE / READY / FAULT / ESTOP）不下发任何速度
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
