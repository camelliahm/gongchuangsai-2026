#include "can.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

__IO CAN_t can = {0};	//CAN 收发状态与槽位
__IO uint16_t can_TxDropCount = 0;	//邮箱满而丢弃的帧数（诊断）
__IO uint16_t can_TxAckFailCount = 0;	//无节点应答/出错而发送失败的帧数（诊断）

//发送等待参数：一律按真实时间(µs)。用循环次数当超时会随优化级别漂移
#define CAN_TX_MAILBOX_WAIT_US	(2000u)		//等一个空邮箱的上限(µs)，一帧约 220 µs
#define CAN_TX_DONE_WAIT_US		(2000u)		//等一帧真正发上总线的上限(µs)
#define CAN_TX_LOOP_GUARD		(500000u)	//兜底循环上限：DWT 不可用时防止死等

static QueueHandle_t     s_canRxQueue = NULL;	//CAN 接收队列句柄
static SemaphoreHandle_t s_canTxMutex = NULL;	//CAN 发送互斥锁句柄
static uint32_t          s_cycPerUs   = 0u;		//每微秒的 DWT 周期数，0 = DWT 不可用
static uint16_t          s_txGapUs    = 0u;		//每帧发完后的额外等待(µs)，0 = 不等

//DWT 周期计数器：提供与主频、优化级别无关的微秒级计时
#define CAN_DWT_CTRL		(*(__IO uint32_t *)0xE0001000)	//DWT 控制寄存器
#define CAN_DWT_CYCCNT		(*(__IO uint32_t *)0xE0001004)	//DWT 周期计数（溢出周期约 25 s）
#define CAN_DEMCR			(*(__IO uint32_t *)0xE000EDFC)	//调试异常与监控控制寄存器
#define CAN_DEMCR_TRCENA	(1uL << 24)						//使能跟踪与调试模块

/**
 * @brief  启动 DWT 周期计数器
 * @param  无
 * @note   调试器连接时 CYCCNT 可能已启动，只需补使能 TRCENA
 * @author camelliahm
 */
static void can_DwtInit(void)
{
	if ((CAN_DEMCR & CAN_DEMCR_TRCENA) == 0u)
	{
		CAN_DEMCR |= CAN_DEMCR_TRCENA;
		CAN_DWT_CYCCNT = 0u;
		CAN_DWT_CTRL |= 1uL;
	}

	s_cycPerUs = SystemCoreClock / 1000000u;	//168 MHz → 168
}

/**
 * @brief  已过去的微秒数
 * @param  t0 起始时刻的 CYCCNT 值
 * @retval 距 t0 的微秒数；DWT 不可用时恒返回 0（调用方靠循环上限兜底）
 * @note   用无符号差值，跨 CYCCNT 溢出仍正确（间隔须远小于 25 s）
 * @author camelliahm
 */
static uint32_t can_ElapsedUs(uint32_t t0)
{
	if (s_cycPerUs == 0u)
	{
		return 0u;
	}

	return (CAN_DWT_CYCCNT - t0) / s_cycPerUs;
}

/**
 * @brief  忙等指定微秒数
 * @param  us 等待时长(µs)
 * @note   仅在一次性命令（使能/上报配置/扫描）中使用，勿放进 5 ms 控制环
 * @author camelliahm
 */
static void can_DelayUs(uint16_t us)
{
	uint32_t t0    = CAN_DWT_CYCCNT;
	uint32_t loops;

	if (s_cycPerUs == 0u)
	{
		loops = (uint32_t)us * 100u;	//DWT 不可用时按经验比例粗延时

		while (loops-- != 0u)
		{
			;
		}
		return;
	}

	while (can_ElapsedUs(t0) < us)
	{
		;
	}
}

/**
 * @brief  创建接收队列与发送互斥锁
 * @param  无
 * @retval true-成功 false-堆内存不足
 * @note   需在创建任务之前、调度器启动之前调用
 * @author camelliahm
 */
bool can_RtosInit(void)
{
	can_DwtInit();

	s_canRxQueue = xQueueCreate(CAN_RX_QUEUE_LEN, sizeof(CAN_Frame_t));
	s_canTxMutex = xSemaphoreCreateMutex();

	return ((s_canRxQueue != NULL) && (s_canTxMutex != NULL));
}

/**
 * @brief  阻塞等待一帧
 * @param  out 输出帧
 * @param  timeout_ms 超时时间(ms)，0 表示不等待
 * @retval true-取到一帧 false-超时或未初始化
 * @author camelliahm
 */
bool can_RecvFrame(CAN_Frame_t *out, uint32_t timeout_ms)
{
	if ((s_canRxQueue == NULL) || (out == NULL))
	{
		return false;
	}

	return (xQueueReceive(s_canRxQueue, out, pdMS_TO_TICKS(timeout_ms)) == pdPASS);
}

/**
 * @brief  取接收队列剩余空位
 * @note   返回 0 说明队列已满、中断侧正在丢帧（反馈会缺）
 * @author camelliahm
 */
uint16_t can_GetRxQueueFree(void)
{
	if (s_canRxQueue == NULL)
	{
		return 0u;
	}

	return (uint16_t)uxQueueSpacesAvailable(s_canRxQueue);
}

/**
 * @brief  发送互斥加锁
 * @param  无
 * @retval 无
 * @note   调度器未启动时退化为空操作（此时不存在并发）
 * @author camelliahm
 */
void can_TxLock(void)
{
	if ((s_canTxMutex != NULL) && (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED))
	{
		xSemaphoreTake(s_canTxMutex, portMAX_DELAY);
	}
}

/**
 * @brief  发送互斥解锁
 * @param  无
 * @retval 无
 * @author camelliahm
 */
void can_TxUnlock(void)
{
	if ((s_canTxMutex != NULL) && (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED))
	{
		xSemaphoreGive(s_canTxMutex);
	}
}

/**
 * @brief  设置每帧发送后的额外等待
 * @param  us 等待时长(µs)，0 = 不等
 * @note   只在一次性命令（使能 / 上报配置 / 断使能 / 急停）批量下发前设置，
 *         下发完必须复位为 0；周期速度帧保持 0，否则会撑破 5 ms 控制环
 * @author camelliahm
 */
void can_SetTxGapUs(uint16_t us)
{
	s_txGapUs = us;
}

/**
 * @brief  CAN1_RX0接收中断
 * @param  无
 * @retval 无
 * @note   中断内只做最小搬运：写入全局（便于调试器直接观察）并投递到队列，
 *         所有解析一律放到任务里做。队列满则丢弃，绝不阻塞中断。
 * @author camelliahm
 */
void CAN1_RX0_IRQHandler(void)
{
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	CAN_Frame_t frame;
	uint8_t i;

	// 接收一包数据（同时会释放 FIFO0，清除挂起标志）
	CAN_Receive(CAN1, CAN_FIFO0, (CanRxMsg *)(&can.CAN_RxMsg));

	// 一帧数据接收完成，置位帧标志位
	can.rxFrameFlag = true;

	// 打包成可投递的帧
	frame.ExtId = can.CAN_RxMsg.ExtId;
	frame.DLC   = can.CAN_RxMsg.DLC;

	if (frame.DLC > 8)
	{
		frame.DLC = 8;
	}

	for (i = 0; i < 8; i++)
	{
		frame.Data[i] = (i < frame.DLC) ? can.CAN_RxMsg.Data[i] : 0;
	}

	if (s_canRxQueue != NULL)
	{
		(void)xQueueSendFromISR(s_canRxQueue, &frame, &xHigherPriorityTaskWoken);
		portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
	}
}

/**
 * @brief  发送一帧：等空邮箱 → 装入 → 等这一帧真正发上总线
 * @param  msg 待发送报文
 * @param  box 输出邮箱编号 0~2；失败时无意义
 * @retval CAN_TxStatus_Ok / CAN_TxStatus_Failed
 * @note   CAN1 只有 3 个发送邮箱，而四轮使能 / 上报配置 / 速度都是 4 条连发，
 *         单帧 500 kbit/s 约 220 µs 才释放一个邮箱 —— 零间隔连发必然丢尾。
 *         且邮箱腾空只表示"帧已搬进发送移位寄存器"，不代表已上线；这里再等到
 *         该邮箱状态非 Pending，帧间隔因此等于实际总线时间，驱动器才有解析余量。
 *         已关闭自动重传（CAN_NART = ENABLE），无节点应答会立即判 Failed。
 *         超时按 DWT 微秒计，不用循环次数——后者耗时随优化级别变化，判据会漂。
 * @author camelliahm
 */
static uint8_t can_TransmitFrame(__IO CanTxMsg *msg, uint8_t *box)
{
	uint32_t t0    = CAN_DWT_CYCCNT;
	uint32_t loops = 0u;
	uint8_t  st    = CAN_TxStatus_Failed;

	//等一个空邮箱
	while ((*box = CAN_Transmit(CAN1, (CanTxMsg *)msg)) == CAN_TxStatus_NoMailBox)
	{
		loops++;

		if ((can_ElapsedUs(t0) >= CAN_TX_MAILBOX_WAIT_US) || (loops >= CAN_TX_LOOP_GUARD))
		{
			can_TxDropCount++;
			return CAN_TxStatus_Failed;
		}
	}

	//等到帧真正发完：Pending 期间总线仍在传这一帧
	t0    = CAN_DWT_CYCCNT;
	loops = 0u;

	while ((st = CAN_TransmitStatus(CAN1, *box)) == CAN_TxStatus_Pending)
	{
		loops++;

		if ((can_ElapsedUs(t0) >= CAN_TX_DONE_WAIT_US) || (loops >= CAN_TX_LOOP_GUARD))
		{
			st = CAN_TxStatus_Failed;	//Bus-Off 或等超时，不再死等
			break;
		}
	}

	if (st == CAN_TxStatus_Failed)
	{
		can_TxAckFailCount++;	//无节点应答或总线出错
	}

	return (st == CAN_TxStatus_Ok) ? CAN_TxStatus_Ok : CAN_TxStatus_Failed;
}

/**
 * @brief  CAN发送多个字节
 * @param  cmd 命令缓冲：[addr, 功能码, 参数..., 校验字节]
 * @param  len 缓冲总长度
 * @retval 最后一帧的发送结果（CAN_TxStatus_Ok / CAN_TxStatus_Failed）
 * @note   帧间是否附加处理余量由 s_txGapUs 决定，见 can_SetTxGapUs()
 * @author camelliahm
 */
uint8_t can_SendCmd(__IO uint8_t *cmd, uint8_t len)
{
	__IO uint8_t i = 0, j = 0, k = 0, l = 0, packNum = 0;
	uint8_t box = 0u;
	uint8_t st  = CAN_TxStatus_Failed;

	// 除去ID地址和功能码后的数据长度
	j = len - 2;

	// 发送数据
	while(i < j)
	{
		// 数据个数
		k = j - i;

		// 填充缓存
		can.CAN_TxMsg.StdId = 0x00;
		can.CAN_TxMsg.ExtId = ((uint32_t)cmd[0] << 8) | (uint32_t)packNum;
		can.CAN_TxMsg.Data[0] = cmd[1];
		can.CAN_TxMsg.IDE = CAN_Id_Extended;
		can.CAN_TxMsg.RTR = CAN_RTR_Data;

		// 小于8字节命令
		if(k < 8)
		{
			for(l=0; l < k; l++,i++) { can.CAN_TxMsg.Data[l + 1] = cmd[i + 2]; } can.CAN_TxMsg.DLC = k + 1;
		}
		// 大于8字节命令，分包发送，每包数据最多发送8个字节
		else
		{
			for(l=0; l < 7; l++,i++) { can.CAN_TxMsg.Data[l + 1] = cmd[i + 2]; } can.CAN_TxMsg.DLC = 8;
		}

		st = can_TransmitFrame(&can.CAN_TxMsg, &box);

		// 记录发送的第几包的数据
		++packNum;

		//一次性命令留出驱动器处理时间；周期速度帧 s_txGapUs = 0，不额外等待
		if (s_txGapUs != 0u)
		{
			can_DelayUs(s_txGapUs);
		}
	}

	return st;
}
