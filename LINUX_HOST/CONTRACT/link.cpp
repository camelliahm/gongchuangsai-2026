#include "link.h"
#include "input.h"
#include "tick.h"

#include <string.h>

/* 板间链路（本侧）：只收 STAT，只发 NAV / SYS / UI。
 * 与 F4 侧 CONTRACT/link.c 的帧格式与解析策略逐字对应，改一处要两侧同步。 */

/*---- 接收状态 ----------------------------------------------------*/

static uint8_t  s_rxBuf[LINK_FRAME_MAX];	//解析缓冲：只保留尚未凑成完整帧的字节
static uint16_t s_rxLen;					//解析缓冲中的有效字节数

static LinkStat_t s_stat;					//最新一帧上行状态
static uint32_t   s_statTick;				//最近一次合法 STAT 帧的时刻
static uint8_t    s_statValid;				//1 = 至少收到过一帧 STAT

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

/*---- 解析 --------------------------------------------------------*/

/**
 * @brief  一帧通过校验后的分发
 * @param  type 帧类型
 * @param  p    载荷首地址
 * @param  len  载荷字节数
 * @note   只有 STAT 有属主；其余类型（NAV / UI / SYS）是从本侧发出的，收到即丢弃
 * @author camelliahm
 */
static void link_Dispatch(uint8_t type, const uint8_t *p, uint8_t len)
{
	if ((type == LINK_T_STAT) && (len == (uint8_t)sizeof(LinkStat_t)))
	{
		(void)memcpy(&s_stat, p, sizeof(LinkStat_t));
		s_statTick  = tick_Now();
		s_statValid = 1u;
	}
}

/**
 * @brief  从解析缓冲里尽量多取完整帧
 * @note   失步时只丢 1 字节重新找帧头；长度越界或校验失败跳 2 字节，避免反复吃同一坏帧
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
			drop = 2u;											//校验失败：跳过帧头
			goto slide;
		}

		link_Dispatch(s_rxBuf[2], &s_rxBuf[4], len);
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
	uint8_t  chunk[32];		//单次搬运上限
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

/*---- 组帧发送 ----------------------------------------------------*/

/**
 * @brief  组一帧发出去
 * @param  type    帧类型
 * @param  payload 载荷首地址
 * @param  len     载荷字节数
 * @retval 实际发出的字节数
 * @note   阻塞发送：24 字节 @460800 约 0.5 ms，只在控制环节拍里调用
 * @author camelliahm
 */
static uint16_t link_Write(uint8_t type, const uint8_t *payload, uint8_t len)
{
	uint8_t  frame[LINK_OVERHEAD + LINK_PAYLOAD_MAX];	//整帧
	uint16_t crc;
	uint16_t total;

	frame[0] = LINK_HEAD0;
	frame[1] = LINK_HEAD1;
	frame[2] = type;
	frame[3] = len;
	(void)memcpy(&frame[4], payload, len);

	crc = link_Crc16(&frame[2], (uint16_t)(len + 2u));
	frame[4u + len] = (uint8_t)(crc & 0xFFu);
	frame[5u + len] = (uint8_t)(crc >> 8);

	total = (uint16_t)(len + LINK_OVERHEAD);

	return input_Write(INPUT_LINK, frame, total);
}

/*---- 对外接口 ----------------------------------------------------*/

/**
 * @brief  复位链路状态
 * @note   须在 input_Init() 之后调用（判活基准取 tick）
 * @author camelliahm
 */
void link_Init(void)
{
	s_rxLen     = 0u;
	s_statValid = 0u;
	s_statTick  = 0u;
	(void)memset(&s_stat, 0, sizeof(s_stat));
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
 * @brief  最新一帧上行状态
 * @retval 指向内部槽位；从未收到过 STAT 帧返回 NULL
 * @author camelliahm
 */
const LinkStat_t *link_Stat(void)
{
	return (s_statValid != 0u) ? &s_stat : NULL;
}

/**
 * @brief  链路判活
 * @retval 1 = LINK_TIMEOUT_MS 内收到过合法 STAT 帧
 * @author camelliahm
 */
uint8_t link_Fresh(void)
{
	if (s_statValid == 0u)
	{
		return 0u;
	}

	return ((tick_Now() - s_statTick) <= tick_ToTicks(LINK_TIMEOUT_MS)) ? 1u : 0u;
}

/**
 * @brief  发一帧导航数据
 * @param  n 导航内容
 * @retval 实际发出的字节数
 * @note   结构体里的对齐空洞已由调用方 memset 归零，收发两侧按同一 sizeof 取帧
 * @author camelliahm
 */
uint16_t link_SendNav(const LinkNav_t *n)
{
	return link_Write(LINK_T_NAV, (const uint8_t *)n, (uint8_t)sizeof(LinkNav_t));
}

/**
 * @brief  发一条系统段请求
 * @param  cmd ChassisCmd_t 的 0x00 段消息码
 * @retval 实际发出的字节数
 * @author camelliahm
 */
uint16_t link_SendSys(uint8_t cmd)
{
	return link_Write(LINK_T_SYS, &cmd, 1u);
}

/**
 * @brief  发一帧显示数据（任务码 + 四项统计 + 目标页）
 * @param  code 任务码 ASCII 原文
 * @param  len  字符数，上限 LINK_TASK_CODE_MAX
 * @param  stat 四项统计：okGet / okPut / errGet / errPut
 * @param  page 0 = 任务码页，1 = 统计页
 * @retval 实际发出的字节数
 * @note   载荷 = [0]=字符数 [1..n]=ASCII [n+1..n+4]=四项统计 [n+5]=目标页，
 *         F4 侧按同一布局解析并据此决定切哪一页
 * @author camelliahm
 */
uint16_t link_SendUi(const char *code, uint8_t len, const uint8_t stat[4], uint8_t page)
{
	uint8_t payload[1u + LINK_TASK_CODE_MAX + 5u];	//长度 + 原文 + 四项统计 + 页
	uint8_t i;

	if (len > (uint8_t)LINK_TASK_CODE_MAX)
	{
		len = (uint8_t)LINK_TASK_CODE_MAX;
	}

	payload[0] = len;

	for (i = 0u; i < len; i++)
	{
		payload[1u + i] = (uint8_t)code[i];
	}

	for (i = 0u; i < 4u; i++)
	{
		payload[1u + len + i] = stat[i];
	}

	payload[1u + len + 4u] = page;

	return link_Write(LINK_T_UI, payload, (uint8_t)(1u + len + 5u));
}
