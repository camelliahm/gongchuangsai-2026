#ifndef __NAV_PRIV_H
#define __NAV_PRIV_H

#include "nav.h"
#include "nav_path.h"
#include "chassis_drive.h"
#include "auxiliary.h"
#include "vision.h"
#include "FreeRTOS.h"
#include "task.h"

//nav 内部共享：状态结构、内部宏与跨文件函数原型
//拆分只为缩短单文件；函数与调用关系不变，故运行负担不变

/*---- 内部宏 ----------------------------------------*/
#define NAV_TURN_HOLD_CNT	(NAV_TURN_HOLD_MS / NAV_CTRL_PERIOD_MS)	//转向保持判据的周期数
#define NAV_ALIGN_HOLD_CNT	(NAV_ALIGN_HOLD_MS / NAV_CTRL_PERIOD_MS)	//对准保持判据的周期数
#define NAV_DEG2RAD			(0.01745329252f)	//度 → 弧度

#define NAV_OBST_MEM		(8u)		//障碍记忆上限（颗）
#define NAV_OBST_DEDUP_MM	(300)		//记忆去重半径(mm)：两点间小于此值视为同一颗
#define NAV_OBST_BLOCK_MM	(200)		//记忆点离走廊中心线小于此值即判该边不可走(mm)，与 NAV_AVOID_HALF_MM 同口径

#define NAV_GRIP_UNLOAD		(0u)	//取放模式：卸料（物料盘 → 车外目标区，平放）
#define NAV_GRIP_RELOAD		(1u)	//取放模式：取回（车外目标区 → 物料盘）
#define NAV_GRIP_STACK		(2u)	//取放模式：码垛卸料（同卸料，放置高度抬一个料高）

/*---- 内部状态（定义在 nav.c）----------------------------------------*/

typedef struct {
	NavState_t		state;			//编排状态：是否在跑
	const NavSeg_t *map;			//当前地图（段数组）
	uint16_t		mapNum;			//地图段数
	uint16_t		seg;			//当前段下标
	uint32_t		segTick;		//当前段开始的 tick
	uint16_t		hold;			//判据需持续的控制周期数
	uint8_t			pendStart;		//1 = 收到启动请求，等控制环上下文里装载
	uint8_t			brakeStep;		//停机逐轮放行剩余拍数：>0 时每拍补一台零速

	//航向不再本层维护：直接用 chassisDrive.odomYawCont（连续域）
	float			targetYaw;		//本段目标航向(度)

	//本段起点：位移判据在"段方向"上做投影，横向漂移不干扰
	float			startX;			//本段起点 X(mm)
	float			startY;			//本段起点 Y(mm)
	float			startYaw;		//本段起点航向(度)

	//对准 / 装载段
	uint8_t			alignHold;		//已居中的连续周期数（保持判据）
	uint8_t			loadAligned;	//1 = 本轮装载已对准，可以进行抓取
	uint8_t			loadColored;	//1 = 本轮已等到目标色（等色步完成）
	uint8_t			colorHold;		//同色连续帧数（等色判据）
	uint16_t		rxSeen;			//上一帧的 vision1Slot.rxCnt，用于逐帧计数
	uint8_t			retry;			//本段已重试次数（对准与抓取共用该计数）
	uint32_t		tryTick;		//本次尝试开始的 tick；重试时重置

	//卸载 / 取回段
	uint8_t			gripStarted;	//1 = 本段已发起取放动作，等序列走完

	//目标区位置横移（RING / STACK / RING_BASE）
	int32_t			segDisp;		//本段位移(mm)：平移段直接取段值，横移段按位号折算
	uint8_t			ringAt;			//车当前正对的位号(1~3)；区域内的段间保持，离开区域即复位

	//启停区（现场抽签，1 或 2）
	uint8_t			startSel;		//抽签选定的启停区号

	//路径跳转（NAV_SEG_HOP）：一段 = 图上一条节点序列
	uint8_t			curNode;		//车当前所在节点：段结束时记账，是下一段找路的起点
	float			yaw0;			//世界 +X 在里程计航向里的读数（nav_Begin 时记），用于世界方向与机头对位
	uint8_t			hopPath[NAV_PATH_NODE_MAX];	//本段节点序列（含首尾）
	uint8_t			hopLen;			//序列节点数；0 = 找路失败
	uint8_t			hopIdx;			//当前边的起点在 hopPath 中的下标
	uint8_t			hopPhase;		//0 = 逐边平移；1 = 段末转到到达方向
	uint8_t			hopTarget;		//目标节点（段值低字节）
	uint8_t			hopDir;			//到达方向 NAV_DIR_*（段值高字节）
	uint16_t		hopBlocked;		//堵边位图：bit i = 第 i 条边不可走（遇障换路时置位）
	int32_t			hopBackMM;		//本次退回还要走的距离(mm)：遇障时等于已走投影
	uint8_t			hopBlockEdge;	//遇障要标堵的边号；NAV_EDGE_NONE = 未取到

	//障碍记忆（世界坐标 mm）：视觉在转向 / 作业段也一直在看，见到就留档，
	//下一段找路直接绕开，避免"开过去再认一遍、又退回来"
	uint8_t			obstNum;						//已记忆的障碍点数
	int16_t			obstX[NAV_OBST_MEM];			//障碍世界 X(mm)
	int16_t			obstY[NAV_OBST_MEM];			//障碍世界 Y(mm)

	//装载段
	uint8_t			loadGroup;		//本轮装载读哪一组颜色：NAV_TASK_G_ORDER1 / ORDER2

	//任务码（视觉2 上报的 12 位数字，4 组 × 3 位，组序由 NAV_TASK_G_* 定义）
	uint8_t			task[NAV_TASK_GROUP_NUM][NAV_TASK_GROUP_LEN];	//各组数字：颜色组为编号 1~6 / 位置组为环号
	uint8_t			taskGot;					//1 = 4 组已全部解析通过

	//任务统计（上屏用）：抓取 = 装载 + 取回，放置 = 卸料 + 码垛
	uint8_t			okGet;			//成功完成的抓取动作数
	uint8_t			okPut;			//成功完成的放置动作数
	uint8_t			errGet;			//判失败的抓取次数
	uint8_t			errPut;			//判失败的放置次数
	uint8_t			skip;			//跳过的航段数（逻辑失败续走，不投 FAULT）
	uint8_t			cntLoad;		//已计入统计的装载轮数（grip.loadCount 的影子，防重复计数）
	char			code[VISION_TASK_CODE_MAX];	//任务码原文（上屏用，与 task[][] 同时更新）
	uint8_t			codeLen;		//任务码有效字符数；0 = 尚未取到
} Nav_t;

extern Nav_t s_nav;		//导航内部状态

/*---- 内部函数（跨文件共享）----------------------------------------*/

//nav.c
void    nav_SkipSeg(void);				//本段逻辑失败：安全复位后跳过并续走，不投事件
uint8_t nav_TryTimeout(uint32_t tryMs, uint8_t retryMax);	//单次尝试超时判定与重开
void    nav_SegStart(void);				//开始当前航段：记录起点、推出目标航向
uint8_t nav_SegStep(void);				//执行当前航段，完成时返回 1
uint8_t nav_IsRingFamily(uint8_t type);	//本段是否属"目标区取放"族（位号跨段保持）
uint8_t nav_HeadingIdx(void);			//当前机头的世界方向号（NAV_DIR_*）
void    nav_ObserveObst(void);			//当前视觉帧 → 世界坐标障碍记忆（每拍调用）
void    nav_BlockKnownObst(void);		//把记忆里压在某条边上的障碍转成堵边
void    nav_TurnHold(void);				//旋转中守中心：按里程计位移给一点平移补偿
void    nav_TurnHoldEnd(void);			//结束守中心相位（下次重记基准）
void    nav_TurnReposStart(void);		//转身结束：记下回位目标
uint8_t nav_TurnReposStep(void);		//回位：1 = 到位/超时

//nav_seg.c
uint8_t nav_MotionStep(void);			//平移 / 横移段到位判据与速度给定
uint8_t nav_HopStep(void);				//路径跳转段：逐边平移 + 段末转向
uint8_t nav_NodePathStep(void);			//节点序列段：首拍展开成转向+直行，之后交由通用段执行
uint8_t nav_AlignStep(void);			//对准段：单次时限 + 超时重试
uint8_t nav_LoadStep(void);				//装载段：等色 → 对准 → 复查 → 抓取
uint8_t nav_GripStep(uint8_t slot, uint8_t mode);	//取放段：搬一件

//nav_align.c
uint8_t nav_AlignCtrl(void);			//对准控制律：读视觉1 微调底盘
uint8_t nav_ColorWait(void);			//等色步：等本轮目标色转到取料点
uint8_t nav_ColorMatched(void);			//抓取前的颜色复查
void    nav_TaskOrder(void);			//取并解析任务码
uint8_t nav_TargetColor(void);			//本轮目标颜色
uint8_t nav_TaskRing(uint8_t group, uint8_t idx);	//任务码指定位置
uint8_t nav_StackRing(uint8_t k);		//码垛位：按颜色反查第一批位置

//nav_util.c
float nav_WrapDeg(float deg);			//把角度折到 [-180, 180]
float nav_AbsF(float x);				//取绝对值

#endif
