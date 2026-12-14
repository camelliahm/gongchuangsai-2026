#include "lift_axis.h"

//升降轴（上位机侧）：镜像槽位。丝杆驱动、上电标零、到位判据都在 F4 的 lift_axis.c

__IO Lift_t lift;	//升降轴镜像：本侧只读，写者是 F4 的 STAT 帧

/**
 * @brief  镜像槽位清零
 * @note   在 contract_Init() 中调用；homed = 0 会让导航的零点确认段等下去，
 *         直到 F4 报出已标零
 * @author camelliahm
 */
void lift_Init(void)
{
	lift.online = 0u;
	lift.homed  = 0u;
	lift.moving = 0u;
	lift.pos    = 0;
}

/**
 * @brief  把 STAT 帧里的升降轴状态刷进镜像
 * @param  homed 1 = 零点已建立
 * @param  ready 1 = 不在运动（F4 侧 moving == 0）
 * @param  pos   当前位置(脉冲)
 * @note   F4 只在零点建立后才允许抓取，故 homed 必须原样透传，不能拿"在线"顶替
 * @author camelliahm
 */
void lift_Mirror(uint8_t homed, uint8_t ready, int32_t pos)
{
	lift.homed  = (homed != 0u) ? 1u : 0u;
	lift.moving = (ready != 0u) ? 0u : 1u;
	lift.pos    = pos;
}
