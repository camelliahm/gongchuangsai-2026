#ifndef __LIFT_AXIS_H
#define __LIFT_AXIS_H

#include "contract.h"

//升降轴（上位机侧）：只持零点与位置镜像；丝杆、标零与位置闭环都在 F4

/* 状态镜像：homed 决定导航的零点确认段能不能过，pos 只供显示与诊断 */
typedef struct {
	uint8_t	 online;	//1 = 板间链路正常（本侧只有镜像，无法单独判机构掉线）
	uint8_t	 homed;		//1 = 零点已建立（F4 上电自动标零或人工标零）
	uint8_t	 moving;	//1 = F4 已下发位置指令且尚未判到位
	int32_t	 pos;		//当前位置(脉冲，S_CPOS 原值)，有符号
} Lift_t;

extern __IO Lift_t lift;

//镜像槽位清零；在 contract_Init() 中调用
void lift_Init(void);

//把 STAT 帧里的机构状态刷进镜像：homed = 零点已建立，ready = 不在运动
void lift_Mirror(uint8_t homed, uint8_t ready, int32_t pos);

#endif
