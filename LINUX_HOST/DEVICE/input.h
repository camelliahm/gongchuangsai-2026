#ifndef __INPUT_H
#define __INPUT_H

#include "types.h"

/* 输入汇聚层：三路串口的设备节点与字节管道。
 * 视觉模块 1 / 2 由本侧直接接 USB-TTL，第三路是与 F4 的板间链路；
 * 本层只搬字节，帧解析在 vision.c / link.cpp 里 */

typedef enum {
	INPUT_VISION1 = 0,	//视觉模块 1（物块颜色 + 对准相对距离）
	INPUT_VISION2,		//视觉模块 2（障碍物 + 任务码）
	INPUT_LINK,			//板间链路（LCB ↔ F4）
	INPUT_NUM			//通道数量
} InputCh_t;

#define INPUT_RX_BUF		(256u)		//单次读取缓冲字节数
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

//按 config.h 的设备节点打开三路串口（非阻塞）；打开失败的通道恒离线
void input_Init(void);

//周期处理：把已到达的字节搬进环形缓冲并刷新在线标志；由 contract_ControlStep() 每周期调用
void input_Step(void);

//取走原始字节：从环形缓冲拷最多 max 字节，返回实际拷贝数
uint16_t input_Read(InputCh_t ch, uint8_t *dst, uint16_t max);

//阻塞式发送：写完即返回，返回实际发出的字节数
uint16_t input_Write(InputCh_t ch, const uint8_t *src, uint16_t len);

//只读槽位（诊断）
const InputSlot_t *input_GetSlot(InputCh_t ch);

#endif
