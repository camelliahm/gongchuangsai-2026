#include "link.h"
#include "input.h"
#include "FreeRTOS.h"
#include "task.h"

#include <string.h>

/*---- 接收状态 ----------------------------------------------------*/

static uint8_t  s_rxBuf[LINK_FRAME_MAX];	//解析缓冲：只保留尚未凑成完整帧的字节
static uint16_t s_rxLen;					//解析缓冲中的有效字节数
static uint16_t s_rxCrcErr;					//CRC 失败计数（诊断）
static uint16_t s_rxOk;						//通过校验的帧计数

static LinkNav_t s_nav;						//最新导航数据
static uint32_t  s_navTick;					//最近一次合法 NAV 帧的时刻
static uint8_t   s_navValid;				//1 = 至少收到过一帧 NAV

/*---- 下行事件队列（单生产者：link_Step；单消费者：contract）----*/
static LinkEvt_t s_evt[LINK_EVT_DEPTH];		//事件环形队列
static volatile uint8_t s_evtHead;			//写指针
static volatile uint8_t s_evtTail;			//读指针

/*---- CRC16 -------------------------------------------------------*/

/**
 * @brief  CRC16-CCITT 逐位实现
 * @param  p 数据首地址
 * @param  n 字节数
 * @retval 16 位校验值
 * @author camelliahm
 */
uint16_t link_Crc16(const uint8_t *p, uint16_t n)
{
	uint16_t crc = 0xFFFFu;		//初值固定 0xFFFF（CCITT-FALSE）
	uint16_t i;
	uint8_t  b;

	for (i = 0u; i < n; i++)
	{
		crc ^= (uint16_t)((uint16_t)p[i] << 8);

		for (b = 0u; b < 8u; b++)
		{
			crc = ((crc & 0x8000u) != 0u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
		}
	}

	return crc;
}

/*---- 组帧与投递 --------------------------------------------------*/

/**
 * @brief  把一条下行事件压入队列（队满丢最旧）
 * @param  type 帧类型
 * @param  p    载荷首地址
 * @param  len  载荷字节数
 * @author camelliahm
 */
static void link_PushEvt(uint8_t type, const uint8_t *p, uint8_t len)
{
	uint8_t next = (uint8_t)((s_evtHead + 1u) % LINK_EVT_DEPTH);
	LinkEvt_t *e = &s_evt[s_evtHead];

	if (next == s_evtTail)
	{
		s_evtTail = (uint8_t)((s_evtTail + 1u) % LINK_EVT_DEPTH);	//队满：丢最旧
	}

	e->type = type;
	e->len  = (len > LINK_PAYLOAD_MAX) ? LINK_PAYLOAD_MAX : len;
	(void)memcpy(e->data, p, e->len);

	s_evtHead = next;
}

/**
 * @brief  一帧通过校验后的分发
 * @param  type 帧类型
 * @param  p    载荷首地址
 * @param  len  载荷字节数
 * @author camelliahm
 */
static void link_Dispatch(uint8_t type, const uint8_t *p, uint8_t len)
{
	if ((type == LINK_T_NAV) && (len == (uint8_t)sizeof(LinkNav_t)))
	{
		(void)memcpy(&s_nav, p, sizeof(LinkNav_t));
		s_navTick  = xTaskGetTickCount();
		s_navValid = 1u;
		return;
	}

	link_PushEvt(type, p, len);
}

/*---- 解析 --------------------------------------------------------*/

/**
 * @brief  从解析缓冲里尽量多取完整帧
 * @note   失步时只丢 1 字节重新找帧头；长度越界直接跳过 2 字节
 * @author camelliahm
 */
static void link_Parse(void)
{
	while (s_rxLen >= LINK_OVERHEAD)
	{
		uint8_t  len;
		uint16_t total;
		uint16_t crc;
		uint16_t drop;

		if ((s_rxBuf[0] != LINK_HEAD0) || (s_rxBuf[1] != LINK_HEAD1))
		{
			drop = 1u;											//失步：滑窗一字节
			goto slide;
		}

		len = s_rxBuf[3];

		if (len > LINK_PAYLOAD_MAX)
		{
			drop = 2u;											//长度非法：跳过帧头重找
			goto slide;
		}

		total = (uint16_t)(len + LINK_OVERHEAD);

		if (s_rxLen < total)
		{
			return;												//半帧：等后续字节
		}

		crc = (uint16_t)((uint16_t)s_rxBuf[4u + len] | ((uint16_t)s_rxBuf[5u + len] << 8));

		if (crc != link_Crc16(&s_rxBuf[2], (uint16_t)(len + 2u)))
		{
			s_rxCrcErr++;
			drop = 2u;											//校验失败：跳过帧头，避免反复吃到同一坏帧
			goto slide;
		}

		link_Dispatch(s_rxBuf[2], &s_rxBuf[4], len);
		s_rxOk++;
		drop = total;

slide:
		s_rxLen = (uint16_t)(s_rxLen - drop);
		(void)memmove(s_rxBuf, &s_rxBuf[drop], s_rxLen);
	}
}

/**
 * @brief  把通道里已到达的字节搬进解析缓冲
 * @note   缓冲只剩半帧时不会被覆盖：喂字节与解析交替进行
 * @author camelliahm
 */
static void link_Feed(void)
{
	uint8_t chunk[32];		//单次搬运上限
	uint16_t n;

	while ((n = input_Read(INPUT_LINK, chunk, (uint16_t)sizeof(chunk))) > 0u)
	{
		uint16_t i;

		for (i = 0u; i < n; i++)
		{
			if (s_rxLen >= LINK_FRAME_MAX)
			{
				s_rxLen = 0u;	//缓冲塞满仍无完整帧：整体丢弃
			}

			s_rxBuf[s_rxLen] = chunk[i];
			s_rxLen++;
		}

		link_Parse();
	}
}

/*---- 对外接口 ----------------------------------------------------*/

/**
 * @brief  复位链路状态
 * @note   须在 input_Init() 之后调用（判活基准取 xTaskGetTickCount）
 * @author camelliahm
 */
void link_Init(void)
{
	s_rxLen    = 0u;
	s_rxCrcErr = 0u;
	s_rxOk     = 0u;
	s_navValid = 0u;
	s_navTick  = 0u;
	s_evtHead  = 0u;
	s_evtTail  = 0u;
	(void)memset(&s_nav, 0, sizeof(s_nav));
}

/**
 * @brief  周期处理：喂字节 + 解析
 * @note   须与控制环同拍调用；内部不做阻塞发送
 * @author camelliahm
 */
void link_Step(void)
{
	link_Feed();
	link_Parse();
}

/**
 * @brief  最新导航数据
 * @retval 指向内部槽位；从未收到过 NAV 帧返回 NULL
 * @author camelliahm
 */
const LinkNav_t *link_Nav(void)
{
	return (s_navValid != 0u) ? &s_nav : NULL;
}

/**
 * @brief  链路判活
 * @retval 1 = LINK_TIMEOUT_MS 内收到过合法 NAV 帧
 * @author camelliahm
 */
uint8_t link_Fresh(void)
{
	if (s_navValid == 0u)
	{
		return 0u;
	}

	return ((xTaskGetTickCount() - s_navTick) <= pdMS_TO_TICKS(LINK_TIMEOUT_MS)) ? 1u : 0u;
}

/**
 * @brief  取一条下行事件
 * @retval 1 = 取到，0 = 队列空
 * @author camelliahm
 */
uint8_t link_TakeEvt(LinkEvt_t *e)
{
	if (s_evtTail == s_evtHead)
	{
		return 0u;
	}

	*e = s_evt[s_evtTail];
	s_evtTail = (uint8_t)((s_evtTail + 1u) % LINK_EVT_DEPTH);

	return 1u;
}

/**
 * @brief  发送一组上行状态
 * @param  s 状态内容
 * @retval 实际发出的字节数
 * @note   阻塞发送，约 0.5 ms @460800；只在控制环的固定节拍里调用
 * @author camelliahm
 */
uint16_t link_SendStat(const LinkStat_t *s)
{
	uint8_t  frame[LINK_OVERHEAD + sizeof(LinkStat_t)];	//整帧
	uint16_t crc;

	frame[0] = LINK_HEAD0;
	frame[1] = LINK_HEAD1;
	frame[2] = LINK_T_STAT;
	frame[3] = (uint8_t)sizeof(LinkStat_t);
	(void)memcpy(&frame[4], s, sizeof(LinkStat_t));

	crc = link_Crc16(&frame[2], (uint16_t)(2u + sizeof(LinkStat_t)));
	frame[4u + sizeof(LinkStat_t)] = (uint8_t)(crc & 0xFFu);
	frame[5u + sizeof(LinkStat_t)] = (uint8_t)(crc >> 8);

	return input_Write(INPUT_LINK, frame, (uint16_t)(LINK_OVERHEAD + sizeof(LinkStat_t)));
}
