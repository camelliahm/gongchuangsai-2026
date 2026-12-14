#ifndef __CONTRACT_H
#define __CONTRACT_H

#include "types.h"

//公共契约层：消息码 / 状态枚举 / Chassis_t / 对外接口
//本侧是上位机：状态机、安全闸、机构执行都在 F4，本侧只镜像其状态并下发导航数据

/*---- 消息码分段：段基址 = 码 & CHASSIS_SEG_MASK ----*/
#define CHASSIS_SEG_SYS			(0x00u)		//0x00~0x0F：系统（启动 / 停止 / 急停）
#define CHASSIS_SEG_LIFT		(0x20u)		//0x20~0x2F：升降轴
#define CHASSIS_SEG_SERVO		(0x30u)		//0x30~0x3F：夹持机构（舵机）
#define CHASSIS_SEG_MASK		(0xF0u)		//段掩码：段基址 = 码 & MASK

/*---- 消息码：本侧只用系统段（link_SendSys）与夹持段（NAV 帧里的动作码）----*/
typedef enum {
	CMD_NONE		= 0x00,		//无消息码（占位）
	CMD_ENABLE		= 0x01,		//参数无：IDLE  → READY
	CMD_DISABLE		= 0x02,		//参数无：任意  → IDLE
	CMD_START		= 0x03,		//参数无：READY → RUNNING
	CMD_STOP		= 0x04,		//参数无：RUNNING → BRAKING
	CMD_ESTOP		= 0x05,		//参数无：任意  → ESTOP（最高优先）
	CMD_CLEAR_FAULT	= 0x06,		//参数无：FAULT/ESTOP → READY/IDLE

	/*---- 夹持机构指令（0x30~0x3F）：经 NAV 帧的 act / arg 下发，一次性有效 ----*/
	CMD_GRIP_LOAD	= 0x30,		//参数无：跑一轮装载（取料 → 转 180° → 落盘 → 回 90°）
	CMD_GRIP_ABORT	= 0x31,		//参数无：中止装载动作序列（保持当前姿态）
	CMD_GRIP_SAFE	= 0x32,		//参数无：安全姿态（旋转 90° + 夹子张开 + 中止序列）
	CMD_GRIP_UNLOAD	= 0x38,		//参数 arg = 槽位 1~3；从物料盘取料放到车外
	CMD_GRIP_RELOAD	= 0x39,		//参数 arg = 槽位 1~3；车外取料装回物料盘
	CMD_GRIP_STACK	= 0x3A,		//参数 arg = 槽位 1~3；码垛卸载（放置高度抬一个料高）
	CMD_GRIP_RESET	= 0x3B,		//参数无：装载计数清零 + 物料盘归槽位一
} ChassisCmd_t;

/*---- 状态机状态（镜像 F4，本侧不自行迁移）----*/
typedef enum {
	CHS_IDLE = 0,		//初始：电机失能
	CHS_READY,			//就绪：已使能，等待运动指令
	CHS_RUNNING,		//运行：底盘控制环生效
	CHS_BRAKING,		//停车：目标速度置零，等停稳
	CHS_FAULT,			//故障：堵转/掉线/超时，需 CMD_CLEAR_FAULT
	CHS_ESTOP,			//急停：最高优先，需 CMD_CLEAR_FAULT
	CHS_STATE_NUM		//状态总数（哨兵）
} ChassisState_t;

/*---- 状态机事件：本侧只把 EV_STOP / EV_ESTOP 转成系统段请求发给 F4 ----*/
typedef enum {
	EV_NONE = 0,			//无事件（占位）
	EV_ENABLE,				//使能，IDLE -> READY
	EV_DISABLE,				//断使能，回 IDLE
	EV_START,				//启动，READY -> RUNNING
	EV_STOP,				//请求停车，RUNNING -> BRAKING
	EV_ESTOP,				//急停：任何状态直入 ESTOP
	EV_CLEAR_FAULT,			//清故障
	EV_ARRIVED,				//内部：四轮已停稳
	EV_FAULT,				//内部：掉线/超时等
	EV_EVENT_NUM			//事件总数（哨兵）
} ChassisEvent_t;

/*---- 底盘整体状态（系统级）----*/
typedef struct {
	ChassisState_t state;		//F4 上报的状态镜像
	uint8_t	 dock;				//F4 上报的启停区号（PE3 抽签）
	uint32_t mirrorTick;		//镜像状态最近一次的更新时刻
	uint32_t evtIgnored;		//未被受理的事件数（诊断用）

	int16_t	 vx, vy, w;			//目标底盘速度：nav 写，本侧按节拍打进 NAV 帧
	float	 yawTarget;			//姿态环给定航向(度)：nav 写，仅诊断（环在 F4）
} Chassis_t;

extern __IO Chassis_t chassis;

void contract_Init(void);					//清黑板；须在 link_Init() 之前调用

void contract_PostEvent(ChassisEvent_t ev, uint32_t param);	//投递事件（转到 F4 的请求队列）

void contract_CtrlTask(void);				//控制环任务体：固定 5ms 节拍
void contract_StateTask(void);				//低速后台任务体：显示帧 + 收尾

void contract_ControlStep(void);			//控制环周期内调用：只做编排，不写控制算法

const char *contract_StateName(ChassisState_t s);	//状态名（调试用）

#endif
