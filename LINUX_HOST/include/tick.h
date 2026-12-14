/* tick.h —— 全工程统一时基（替代 FreeRTOS 的 xTaskGetTickCount / pdMS_TO_TICKS）
 *
 * 原 STM32 版用 xTaskGetTickCount() 取 ms 计数、pdMS_TO_TICKS() 换算节拍。
 * Linux 版用 steady_clock 取单调毫秒计数，语义完全对应：
 *   tick_Now()          ← xTaskGetTickCount()
 *   tick_ToTicks(ms)    ← pdMS_TO_TICKS(ms)     （1 tick = 1 ms，换算为恒等）
 *
 * ⚠ 只用 steady_clock（单调，不受系统时间调整影响），不用 system_clock。
 */
#ifndef __TICK_H
#define __TICK_H

#include <chrono>
#include <cstdint>

/**
 * @brief  取当前毫秒计数（单调递增，等价 xTaskGetTickCount）
 * @retval 开机以来的毫秒数
 * @author camelliahm
 */
inline uint32_t tick_Now(void)
{
    return (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

/**
 * @brief  毫秒 → tick（等价 pdMS_TO_TICKS）
 * @param  ms 毫秒数
 * @retval tick 数；本工程 1 tick = 1 ms，故与入参相同
 * @note   保留该函数是为了让业务层代码与 STM32 版逐字对应，改动最小
 * @author camelliahm
 */
inline uint32_t tick_ToTicks(uint32_t ms)
{
    return ms;
}

#endif /* __TICK_H */
