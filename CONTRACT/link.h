#ifndef __LINK_H
#define __LINK_H

#include "contract.h"

/* 板间串口链路：LCB（上位机）↔ F4，帧格式 = 帧头 + 类型 + 长度 + 载荷 + CRC16 */

#define LINK_HEAD0				(0xAAu)		//帧头第 1 字节
#define LINK_HEAD1				(0x55u)		//帧头第 2 字节

#define LINK_T_NAV				(0x01u)		//LCB → F4：导航数据（位姿 + 速度 + 段 + 动作码）
#define LINK_T_UI				(0x02u)		//LCB → F4：任务码 + 四项统计 + 目标页（低频，供上屏）
#define LINK_T_SYS				(0x03u)		//LCB → F4：系统段（使能/启动/停止/急停/清故障）
#define LINK_T_STAT				(0x81u)		//F4 → LCB：状态 + 里程计 + 机构反馈

#define LINK_PAYLOAD_MAX		(32u)		//单帧载荷上限
#define LINK_OVERHEAD			(6u)		//帧头 2 + 类型 1 + 长度 1 + CRC 2
#define LINK_FRAME_MAX			(LINK_PAYLOAD_MAX + LINK_OVERHEAD)	//单帧最大长度
#define LINK_EVT_DEPTH			(8u)		//下行事件队列深度（NAV 之外的类型）

#define LINK_TIMEOUT_MS			(100u)		//链路判活超时；RUNNING 下超时即零速进故障
#define LINK_NAV_PERIOD_MS		(20u)		//导航帧节拍（LCB 侧发送周期）
#define LINK_STAT_PERIOD_MS		(20u)		//状态帧节拍（本侧发送周期）
#define LINK_TASK_CODE_MAX		(16u)		//任务码 ASCII 原文上限

/* 导航数据：LCB 唯一的控制输出。动作码一次性有效，触发后 LCB 必须归 0 */
typedef struct {
	int16_t  x;				//世界坐标 X(mm)，原点 = 场地左下角
	int16_t  y;				//世界坐标 Y(mm)
	int16_t  yaw;			//航向(0.1°)，连续域，可超出 ±1800
	int16_t  vx;			//目标纵向速度(mm/s，正 = 车头方向)
	int16_t  vy;			//目标横向速度(mm/s，正 = 车体左侧)
	int16_t  w;				//目标角速度(0.1°/s)
	uint8_t  seg;			//当前航段号（仅显示 / 诊断）
	uint8_t  act;			//动作码，取 ChassisCmd_t 的 0x30 段；0 = 无动作
	uint8_t  arg;			//动作参数（槽位 1~3）
	uint16_t seq;			//帧序号，用于观察漏帧
} LinkNav_t;

/* 上行状态：本侧里程计与机构反馈，上位机据此刷新镜像
 * ⚠ 字段顺序必须与 LINUX_HOST/CONTRACT/link.h 的同名结构逐字节一致 */
typedef struct {
	uint8_t  state;			//ChassisState_t
	uint8_t  dock;			//当前选定的启停区（PE3 切换的结果）
	uint8_t  liftHomed;		//1 = 升降轴零点已建立
	uint8_t  liftReady;		//1 = 升降轴不在运动
	uint8_t  gripPhase;		//GripPhase_t
	uint8_t  gripBusy;		//1 = 动作序列进行中
	uint8_t  gripFault;		//1 = 本序列因超时 / 被拒绝而中断
	uint8_t  gripLoad;		//已完成的装载轮数
	int16_t  odomX;			//里程计 X(mm)
	int16_t  odomY;			//里程计 Y(mm)
	int16_t  yaw;			//航向(0.1°)，BMI088 + 四轮编码器融合结果
	int32_t  liftPos;		//升降轴位置(脉冲，S_CPOS 原值；量程可能超 int16)
	uint16_t seq;			//帧序号
} LinkStat_t;

/* 下行事件（NAV 之外）：类型 + 载荷原样交给上层解析 */
typedef struct {
	uint8_t type;						//LINK_T_*
	uint8_t len;						//载荷字节数
	uint8_t data[LINK_PAYLOAD_MAX];		//载荷原文
} LinkEvt_t;

//复位收发状态机；须在 input_Init() 之后调用（判活基准取 tick）
void link_Init(void);

//周期处理：把通道里已到达的字节喂进解析器；每周期调用一次
void link_Step(void);

//最新导航数据；从未收到过返回 NULL
const LinkNav_t *link_Nav(void);

//链路是否新鲜：1 = LINK_TIMEOUT_MS 内收到过合法 NAV 帧
uint8_t link_Fresh(void);

//取走一条下行事件：1 = 取到，0 = 队列空
uint8_t link_TakeEvt(LinkEvt_t *e);

//发送一组上行状态：返回实际发出的字节数
uint16_t link_SendStat(const LinkStat_t *s);

//CRC16-CCITT（初值 0xFFFF，多项式 0x1021）
uint16_t link_Crc16(const uint8_t *p, uint16_t n);

#endif
