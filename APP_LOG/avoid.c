#include "avoid.h"
#include "vision.h"
#include "FreeRTOS.h"
#include "task.h"

//避障层：只把视觉2 的障碍帧折成"有障碍 + 纵向距离"，底盘速度由 nav 决定

/*---- 内部状态 ----------------------------------------------------*/
static struct {
	uint32_t lastTick;		//最后一次取到障碍帧的时刻
	int32_t  remainMM;		//车头到障碍的纵向距离(mm)，0 = 未知
	int16_t  offsetMM;		//障碍横向偏移(mm)，正 = 偏左
	uint8_t  valid;			//1 = 最近一帧未超时
} s_av;

/**
 * @brief  初始化：清避障层状态
 * @author camelliahm
 */
void avoid_Init(void)
{
	s_av.lastTick = 0u;
	s_av.remainMM = 0;
	s_av.offsetMM = 0;
	s_av.valid    = 0u;
}

/**
 * @brief  周期处理：取障碍帧，刷新时效与纵向距离
 * @note   视觉在障碍存在期间持续发帧，故"最近一帧的时效"即代表障碍还在；
 *         纵向距离为 0 表示视觉未给出，按未知处理，不要当成贴着车头
 * @author camelliahm
 */
void avoid_Step(void)
{
	VisionObst_t obst;
	uint32_t     now = xTaskGetTickCount();

	if (vision_TakeFrame(&obst, 1u) > 0u)
	{
		s_av.lastTick = now;
		s_av.remainMM = (int32_t)obst.y * 10;	//cm → mm
		s_av.offsetMM = (int16_t)((int32_t)obst.x * 10);
		s_av.valid    = 1u;
	}
	else if ((now - s_av.lastTick) > pdMS_TO_TICKS(AVOID_HOLD_MS))
	{
		s_av.valid    = 0u;		//帧超时：障碍消失
		s_av.remainMM = 0;
	}
}

/**
 * @brief  当前是否有有效障碍
 * @retval true = 最近一帧未超时
 * @author camelliahm
 */
bool avoid_Obst(void)
{
	return (s_av.valid != 0u) ? true : false;
}

/**
 * @brief  本拍是否刚取到新帧
 * @retval true = 距上一帧 0 ms（本拍刚更新）
 * @note   把车体读数换算成世界坐标时必须用新帧：旧帧仍"有效"，但车已移动/转向，
 *         拿新位姿去投影会得到偏出几百毫米的幽灵点，进而误标堵边
 * @author camelliahm
 */
bool avoid_Fresh(void)
{
	return ((s_av.valid != 0u) && (s_av.lastTick == xTaskGetTickCount())) ? true : false;
}

/**
 * @brief  障碍纵向距离
 * @retval mm；0 = 无有效障碍或视觉未给出距离（未知）
 * @note   调用方不可把 0 当成"贴着车头"，须另做保守处理
 * @author camelliahm
 */
int32_t avoid_RemainMM(void)
{
	return (s_av.valid != 0u) ? s_av.remainMM : 0;
}

/**
 * @brief  障碍横向偏移
 * @retval mm；正 = 障碍在车前方偏左；0 = 无有效障碍
 * @author camelliahm
 */
int16_t avoid_OffsetMM(void)
{
	return (s_av.valid != 0u) ? s_av.offsetMM : 0;
}
