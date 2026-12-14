#ifndef __DBG_UART_H
#define __DBG_UART_H

#include <stdint.h>

//UART4 无线调试通道：PC10=TX / PC11=RX，115200 8N1；VOFA 文本帧 / 匿名 V8 帧 + '#' 开头命令
//⚠ 默认关闭；启用加 -DDBG_UART=1，测试表另需 -DNAV_TEST_PLAN=1（见 nav.h）
#ifndef DBG_UART
#define DBG_UART	(0)		//1 = 编译调试通道（遥测 + 命令），0 = 零初始化、零引脚、零体积
#endif

#if DBG_UART
void     dbg_uart_Init(void);		//PC10/PC11 + UART4 + RXNE 中断
void     dbg_uart_Step(void);		//STATE 任务内调用：解析命令、按周期发一帧遥测
uint32_t dbg_uart_WaitMs(void);		//STATE 任务本轮等待上限(ms)，随 #R 改变
#else
#define dbg_uart_Init()		((void)0)
#define dbg_uart_Step()		((void)0)
#endif

#endif
