#ifndef __GRIP_SEQ_H
#define __GRIP_SEQ_H

#include "lift_axis.h"

//夹持机构（上位机侧）：动作码代理。斜坡、序列推进、舵机脉宽都在 F4
// 本侧保留原 grip_* 函数名与语义：调一次 = 请 F4 起一轮动作，进度靠 STAT 镜像回读

#define GRIP_TRAY_POS_NUM	(3u)		//物料盘槽位数量，须与 GRIP_LOAD_TOTAL 一致
#define GRIP_LOAD_TOTAL		(3u)		//一个原料区需完成的装载轮数

//夹持机构镜像 + 待发动作码（一次性：发一帧 NAV 后归 0）
typedef struct {
	uint8_t	 phase;			//F4 侧 GripPhase_t 当前阶段
	uint8_t	 busy;			//1 = 动作序列进行中
	uint8_t	 fault;			//1 = 本序列因超时 / 被拒绝执行而中断
	uint8_t	 loadCount;		//已完成的装载轮数（满 GRIP_LOAD_TOTAL 即装满）
	uint8_t	 pendAct;		//待发动作码（ChassisCmd_t 的 0x30 段）；0 = 无
	uint8_t	 pendArg;		//待发动作参数（槽位 1~3）
} Grip_t;

extern __IO Grip_t grip;

//镜像槽位与动作码槽位清零；在 contract_Init() 中调用
void grip_Init(void);

//把 STAT 帧里的夹持状态刷进镜像
void grip_Mirror(uint8_t phase, uint8_t busy, uint8_t fault, uint8_t load);

//中止动作序列（保持当前姿态）
void grip_Abort(void);

//安全姿态：旋转 90° + 夹子张开 + 中止序列
void grip_Safe(void);

//跑一轮装载（取料 → 转 180° → 落盘 → 回 90°）
bool grip_LoadOnce(void);

//从物料盘第 slot 槽取料放到车外（slot 1~GRIP_TRAY_POS_NUM）
bool grip_UnloadOnce(uint8_t slot);

//码垛卸载：动作同卸载，放置高度抬一个料高
bool grip_StackOnce(uint8_t slot);

//车外取料装回物料盘第 slot 槽
bool grip_ReloadOnce(uint8_t slot);

//装载计数清零 + 物料盘归槽位一
void grip_ResetLoad(void);

//动作序列是否进行中
bool grip_IsBusy(void);

//三轮是否已装满
bool grip_AllLoaded(void);

//取一个待发动作码（读取后即归 0）；*arg 收动作参数
uint8_t grip_TakeAction(uint8_t *arg);

#endif
