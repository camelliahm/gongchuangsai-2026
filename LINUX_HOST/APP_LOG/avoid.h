#ifndef __AVOID_H
#define __AVOID_H

#include "contract.h"

/* 避障层：只回答"有没有障碍、还差多远"，不再产生底盘速度。
 * 让行 / 换路由编排层的遇障接管负责，本层只做视觉帧的时效判定与距离读数 */

/*---- 参数 --------------------------------------------------------*/

//障碍帧有效时长(ms)：超过此时长没有新帧即视为障碍消失；须大于视觉发帧周期
#define AVOID_HOLD_MS			(500u)

//初始化：清避障层状态（由 contract_Init() 调用）
void avoid_Init(void);

//周期处理：取视觉2 的障碍帧并刷新时效；须与 nav_Step() 同周期调用
void avoid_Step(void);

//当前是否有有效障碍（最近一帧未超时）
bool avoid_Obst(void);

//本拍是否刚取到新帧：只有新帧才能按当前位姿换算世界坐标，旧帧会投影出"幽灵障碍"
bool avoid_Fresh(void);

//障碍纵向距离(mm)：车头到障碍；0 = 无有效障碍或视觉未给出距离（未知）
int32_t avoid_RemainMM(void);

//障碍横向偏移(mm)：正 = 障碍在车前方偏左；0 = 无有效障碍
int16_t avoid_OffsetMM(void);

#endif
