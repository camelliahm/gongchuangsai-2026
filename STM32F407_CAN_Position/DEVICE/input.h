#ifndef __INPUT_H
#define __INPUT_H

#include "contract.h"

/* 输入汇聚层：串口的硬件配置、DMA 与字节管道 + 摁键（板内自举） */

/* USART1：PA9(TX)/PA10(RX)，APB2，DMA2 Stream5 Ch4 —— 板间链路（LCB 上位机）
 * USART2：PA2(TX)/PA3(RX)，APB1，DMA1 Stream5 Ch4 —— 串口屏（TJC 协议）
 * ⚠ 不用 USART6：它的 PC6/PC7 与舵机 PWM 是同一对引脚 */
typedef enum {
	INPUT_LINK = 0,		//USART1 → 板间链路（LCB）
	INPUT_SCREEN,		//USART2 → 串口屏（TJC）
	INPUT_NUM			//通道数量
} InputCh_t;

#define INPUT_BAUD_LINK		(460800u)	//板间链路波特率；与 LCB 侧必须一致
#define INPUT_BAUD_SCREEN	(115200u)	//串口屏波特率
#define INPUT_RX_BUF		(256u)		//每通道 DMA 接收缓冲字节数
#define INPUT_RING_SIZE		(512u)		//每通道环形缓冲字节数（2 的幂）
#define INPUT_TIMEOUT_MS	(500u)		//超过此时长未收到字节判离线

/* 每通道接收状态（字节级）。本层只搬字节与刷新计数，
 * 帧解析在各自的协议模块里 */
typedef struct {
	uint8_t	 online;			//1 = 最后收到字节未超时
	uint32_t lastTick;			//最后收到字节的 tick
	uint16_t rxCnt;				//累计到达字节数
	uint16_t lockCnt;			//环形缓冲满导致的丢弃字节数
} InputSlot_t;

//初始化两路串口（时钟/GPIO/DMA/NVIC）并复位通道状态；返回后接收立即开始
void input_Init(void);

//周期处理：刷新通道状态 + 摁键扫描（含自启动倒计时）；由 contract_ControlStep() 每周期调用
void input_Step(void);

//取走原始字节：从环形缓冲拷最多 max 字节，返回实际拷贝数
uint16_t input_Read(InputCh_t ch, uint8_t *dst, uint16_t max);

//阻塞式发送：逐字节等 TXE，返回实际发出的字节数
uint16_t input_Write(InputCh_t ch, const uint8_t *src, uint16_t len);

//只读槽位（诊断）
const InputSlot_t *input_GetSlot(InputCh_t ch);

/*---- 摁键（自启动 + 手动调参）--------------------------------------*/
//换引脚只改下面 KEY_PORT / KEY_CLK / KEY_PIN 三行
#define KEY_PORT			GPIOE					//摁键所在端口，改端口须同步 KEY_CLK
#define KEY_CLK				RCC_AHB1Periph_GPIOE	//KEY_PORT 对应的 AHB1 时钟
#define KEY_PIN				GPIO_Pin_2				//自启动摁键引脚（PE2 = 板载 1SW2，丝印 START，外部 10K 上拉，按下接 GND）
#define KEY_ACTIVE_LOW		(1u)					//1 = 按下为低（内部上拉）；0 = 按下为高（内部下拉）
#define KEY_PUPD			(KEY_ACTIVE_LOW ? GPIO_PuPd_UP : GPIO_PuPd_DOWN)	//随有效电平联动，勿单独改
#define KEY_DEBOUNCE_CNT	(4u)					//消抖：连续同电平的扫描次数（控制环 5 ms → 20 ms）
#define KEY_START_MODE_E1	(0u)					//自启动键模式：E1（按住 KEY_START_DELAY_MS 才投启动，等待期间保持 IDLE 失能）
#define KEY_START_MODE_WIN	(1u)					//自启动键模式：Windows（短按松手投启动，长按满 KEY_LONG_PRESS_MS 立即投）
#define KEY_START_MODE		(KEY_START_MODE_E1)		//当前采用的自启动键模式
#define KEY_START_DELAY_MS	(3000u)					//E1 模式下按下到自启动的延时(ms)

/*---- 手动调参摁键（PE3~PE5，丝印 MODE/DEC/INC，与 PE2 同端口，低有效）----*/
#define KEY_MANUAL_PORT		GPIOE					//手动键所在端口（与自启动键同端口）
#define KEY_MANUAL_CLK		RCC_AHB1Periph_GPIOE	//手动键端口时钟
#define KEY_MODE_PIN		GPIO_Pin_3				//模式键（PE3，丝印 MODE）：短按切对象（手动中）/ 切启停区（非手动）/ 长按进退手动
#define KEY_DEC_PIN			GPIO_Pin_4				//减键（PE4，丝印 DEC）
#define KEY_INC_PIN			GPIO_Pin_5				//加键（PE5，丝印 INC）
#define KEY_LONG_PRESS_MS	(800u)					//长按判定时长(ms)，用于进退手动模式
#define KEY_ZERO_PRESS_MS	(2000u)					//双键同按判零时长(ms)：DEC+INC 同时按住达此时长才重标升降轴零点
#define KEY_MANUAL_LIFT_STEP_MM	(5.0f)				//手动升降轴单步量(mm)，正=升/负=降

/*---- 手动调参：调节对象 ----*/
typedef enum {
	MANUAL_LIFT = 0,	//升降轴
	MANUAL_JAW,			//夹爪开合
	MANUAL_ROT,			//旋转轴（三档循环）
	MANUAL_TRAY,		//物料盘（三槽循环）
	MANUAL_GYRO,		//只读：陀螺仪/加速度计读数（不动作，仅供测试）
	MANUAL_OBJ_NUM
} ManualObj_t;

/*---- 手动调参：单次按键产生的意图（由 input 扫描，auxiliary 分派）----*/
typedef enum {
	MANUAL_ACT_NONE = 0,	//无动作
	MANUAL_ACT_ENTER,		//进入手动模式
	MANUAL_ACT_EXIT,		//退出手动模式
	MANUAL_ACT_NEXT,		//切换下一个调节对象
	MANUAL_ACT_DEC,			//当前对象「减」
	MANUAL_ACT_INC,			//当前对象「加」
	MANUAL_ACT_ZERO			//双键同按：把升降轴当前位置重标为零
} ManualAct_t;

//当前是否处于手动调参模式
uint8_t input_ManualActive(void);

//当前调节对象 ManualObj_t
uint8_t input_ManualObj(void);

//取走一个手动动作意图（MANUAL_ACT_NONE 表示无新意图）
uint8_t input_ManualPop(void);

/*---- 启停区选择（现场抽签，PE3 非手动短按切换）----*/
//当前选定的启停区号：1 或 2，上电默认 1
uint8_t input_DockSel(void);

//取走一次启停区切换事件：0 = 无切换，1/2 = 刚切到的启停区号
uint8_t input_DockPop(void);

#endif
