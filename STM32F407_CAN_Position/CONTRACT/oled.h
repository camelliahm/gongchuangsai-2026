#ifndef __OLED_H
#define __OLED_H

#include "stm32f4xx.h"

//OLED 显示层：SSD1306 128x64 四针 I2C，软件模拟时序（不占用硬件 I2C；SCL 半周期约 1.2 µs）

/*---- 软件 I2C 引脚：PB12/PB13（空闲普通 GPIO，避开硬件外设复用）----*/
//⚠ 原 PB6/PB7 让给 CAN2；也不要用 PC6/PC7/PC8（舵机 PWM）、PB8/PB9（CAN1）
#define OLED_SCL_PORT		GPIOB	//SCL 所在端口
#define OLED_SCL_PIN		GPIO_Pin_12	//SCL 引脚
#define OLED_SDA_PORT		GPIOB	//SDA 所在端口
#define OLED_SDA_PIN		GPIO_Pin_13	//SDA 引脚

/*---- 面板参数 ----*/
#define OLED_WIDTH			(128u)	//屏宽(像素)
#define OLED_PAGE_NUM		(8u)	//64 / 8：SSD1306 一页 = 8 个像素行
#define OLED_LINE_NUM		(4u)	//8x16 字体下可显示 4 行
#define OLED_COL_NUM		(16u)	//每行 16 个字符

#define OLED_I2C_ADDR		(0x78u)	//SSD1306 从机地址（7 位 0x3C 左移 1 位）；0x7A 由探测自动切换

extern __IO uint8_t oledComm;	//I2C 应答结果（0=无 1=0x78 2=0x7A），调试器可看

#define OLED_REFRESH_MS		(200u)	//状态页刷新间隔：OLED 只是给人看，不必每周期刷

//初始化并清屏
void oled_Init(void);

//清显存（不立即刷新面板）
void oled_Clear(void);

//把整块显存刷到面板
void oled_Refresh(void);

//写显存：line = 1~4，col = 1~16
void oled_ShowString(uint8_t line, uint8_t col, const char *str);
void oled_ShowNum(uint8_t line, uint8_t col, int32_t num, uint8_t len);

//写定点小数（intLen=3,decLen=1 → " 012.3"；符号固定占 1 列，超范围按上限截断）
void oled_ShowFloat(uint8_t line, uint8_t col, float val, uint8_t intLen, uint8_t decLen);

//组装整车状态页并刷新（读 chassis / chassisDrive / chassisMotor / lift）
void oled_ShowStatus(void);

//组装手动调参页并刷新（读 input 手动对象 + lift / grip 实时状态；舵机档位前 '*' 标当前档）
void oled_ShowManual(void);

//周期调用：限速刷新状态页。暂未接入控制环
void oled_Step(void);

#endif
