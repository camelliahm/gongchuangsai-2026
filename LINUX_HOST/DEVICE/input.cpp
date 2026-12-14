#include "input.h"
#include "serial.h"
#include "config.h"
#include "tick.h"

/* Linux 侧串口走 serial 底座（termios + 非阻塞读），
 * 原 STM32 的 DMA + IDLE 中断改为在 input_Step() 里轮询搬运。 */

/*---- 通道设备节点与波特率 ----------------------------------------*/
static const char *const s_dev[INPUT_NUM] = {
	CFG_SERIAL_VISION1,	//INPUT_VISION1 → 视觉模块 1
	CFG_SERIAL_VISION2,	//INPUT_VISION2 → 视觉模块 2
	CFG_SERIAL_LINK,	//INPUT_LINK    → 板间链路
};

static const uint32_t s_baud[INPUT_NUM] = {
	CFG_SERIAL_BAUD,		//视觉通道：与模块固件一致
	CFG_SERIAL_BAUD,
	CFG_SERIAL_BAUD_LINK,	//板间链路：比视觉通道高，留给误码重发余量
};

#define INPUT_RING_MASK		(INPUT_RING_SIZE - 1u)	//环形缓冲下标掩码；INPUT_RING_SIZE 必须是 2 的幂

static int s_fd[INPUT_NUM];		//各通道串口句柄，<0 = 未打开

//环形缓冲：Step 内单线程搬入、协议模块取出
static uint8_t  s_ring[INPUT_NUM][INPUT_RING_SIZE];	//每通道环形缓冲
static volatile uint16_t s_head[INPUT_NUM];			//环形缓冲写指针（Step 侧）
static volatile uint16_t s_tail[INPUT_NUM];			//环形缓冲读指针（任务侧）
static volatile uint16_t s_drop[INPUT_NUM];			//环满丢弃的字节数
static volatile uint16_t s_byte[INPUT_NUM];			//累计到达字节数

//通道状态
static InputSlot_t s_slot[INPUT_NUM];	//每通道对外的字节级状态

/*---- 轮询搬运：把串口已到达的字节搬进环形缓冲 ----*/

/**
 * @brief  把某通道串口里已到达的字节搬进环形缓冲
 * @param  ch 通道号
 * @note   替代原 DMA + IDLE 中断；环满丢新字节，Step 侧由 lockCnt 反映
 * @author camelliahm
 */
static void input_Poll(InputCh_t ch)
{
	uint8_t buf[64];

	if (s_fd[ch] < 0)
	{
		return;
	}

	for (;;)
	{
		uint16_t len = (uint16_t)serial_Read(s_fd[ch], buf, (int)sizeof(buf));
		uint16_t i;

		if (len == 0u)
		{
			break;
		}

		s_byte[ch] = (uint16_t)(s_byte[ch] + len);

		for (i = 0u; i < len; i++)
		{
			uint16_t next = (uint16_t)((s_head[ch] + 1u) & INPUT_RING_MASK);

			if (next == s_tail[ch])
			{
				s_drop[ch]++;			//环满：丢新字节
				continue;
			}

			s_ring[ch][s_head[ch]] = buf[i];
			s_head[ch] = next;
		}
	}
}

/*---- 周期处理（任务上下文） ----------------------------------------*/

/**
 * @brief  从环形缓冲取一个字节
 * @retval true = 取到
 * @author camelliahm
 */
static bool input_RingPop(InputCh_t ch, uint8_t *b)
{
	if (s_tail[ch] == s_head[ch])
	{
		return false;
	}

	*b = s_ring[ch][s_tail[ch]];
	s_tail[ch] = (uint16_t)((s_tail[ch] + 1u) & INPUT_RING_MASK);
	return true;
}

/**
 * @brief  刷新通道在线标志与丢弃计数
 * @param  ch 通道号
 * @note   在线 = 最近收到过字节；上层应把"离线"解释为"数据不可信"，而非"没有目标"
 * @author camelliahm
 */
static void input_RefreshState(InputCh_t ch)
{
	uint16_t byte = s_byte[ch];

	if (byte != s_slot[ch].rxCnt)
	{
		s_slot[ch].lastTick = tick_Now();
	}
	s_slot[ch].rxCnt   = byte;
	s_slot[ch].lockCnt = s_drop[ch];

	if ((tick_Now() - s_slot[ch].lastTick) <= tick_ToTicks(INPUT_TIMEOUT_MS))
	{
		s_slot[ch].online = 1u;
	}
	else
	{
		s_slot[ch].online = 0u;
	}
}

/*---- 对外接口 ----------------------------------------------------*/

/**
 * @brief  输入汇聚层初始化
 * @note   按 config.h 的设备节点打开三路串口（termios 8N1，非阻塞）。
 *         打开失败不致命：该通道恒离线，上层据此判定"数据不可信"
 * @author camelliahm
 */
void input_Init(void)
{
	uint8_t i;

	for (i = 0u; i < INPUT_NUM; i++)
	{
		s_head[i] = 0u;
		s_tail[i] = 0u;
		s_drop[i] = 0u;
		s_byte[i] = 0u;

		s_slot[i].online   = 0u;
		s_slot[i].lastTick = 0u;
		s_slot[i].rxCnt    = 0u;
		s_slot[i].lockCnt  = 0u;

		s_fd[i] = serial_Open(s_dev[i], s_baud[i]);
	}
}

/**
 * @brief  周期处理：把三路串口已到达的字节搬进环形缓冲，并刷新在线标志
 * @note   本模块不做解析：字节只停在环形缓冲里、由各协议模块取用，
 *         无人取用时 lockCnt 会持续增长。必须每周期调用
 * @author camelliahm
 */
void input_Step(void)
{
	uint8_t i;

	for (i = 0u; i < INPUT_NUM; i++)
	{
		input_Poll((InputCh_t)i);		//把串口已到达字节搬进环形缓冲
		input_RefreshState((InputCh_t)i);
	}
}

/**
 * @brief  取走原始字节
 * @param  ch  通道号
 * @param  dst 目标缓冲
 * @param  max 最多拷贝字节数
 * @retval 实际拷贝的字节数；0 = 无数据或参数非法
 * @note   与搬运侧构成单生产者/单消费者；须在任务上下文调用
 * @author camelliahm
 */
uint16_t input_Read(InputCh_t ch, uint8_t *dst, uint16_t max)
{
	uint16_t n = 0u;

	if ((ch >= INPUT_NUM) || (dst == NULL))
	{
		return 0u;
	}

	while ((n < max) && input_RingPop(ch, &dst[n]))
	{
		n++;
	}

	return n;
}

/**
 * @brief  阻塞式发送
 * @param  ch  通道号
 * @param  src 数据起始
 * @param  len 长度
 * @retval 实际发出的字节数；0 = 参数非法或通道未打开
 * @note   直写 termios 串口；总线未接时 write 返回 -1，上层按 0 处理
 * @author camelliahm
 */
uint16_t input_Write(InputCh_t ch, const uint8_t *src, uint16_t len)
{
	if ((ch >= INPUT_NUM) || (src == NULL) || (s_fd[ch] < 0))
	{
		return 0u;
	}

	return (uint16_t)serial_Write(s_fd[ch], src, (int)len);
}

/**
 * @brief  只读槽位
 * @retval 槽位指针；通道号非法时返回 NULL
 * @author camelliahm
 */
const InputSlot_t *input_GetSlot(InputCh_t ch)
{
	return (ch < INPUT_NUM) ? &s_slot[ch] : NULL;
}
