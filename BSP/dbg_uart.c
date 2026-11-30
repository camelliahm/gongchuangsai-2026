#include "dbg_uart.h"

#if DBG_UART

#include "contract.h"
#include "nav.h"
#include "chassis_drive.h"
#include "Emm_V5.h"
#include "imu_filter.h"
#include "FreeRTOS.h"
#include "task.h"

/* UART4 无线调试通道：文本 CSV 遥测 + '#' 开头命令
 * 遥测帧：$T,seq,t_ms,state,seg,type,x,y,yaw10,blocked,obst*cs\n
 *         全整数（mm / 0.1 度），cs = '$' 之后到 '*' 之前的字节异或
 * 命令帧：'#' 开头、'\n' 结束，回 $ACK,<命令> 或 $NAK,<命令>
 *         #M0 底盘测试表 / #M1 找路测试表 / #M9 正式表（仅 IDLE/READY 生效）
 *         #W<轮号1-4><0|1> 单轮点动（原始 dir，单发一次；#W0 停）
 *         #P 立即发一帧 / #Q 停周期上报（#Q1 开，上电默认停） / #B 清障碍记忆 / #X 减速停车 / #R5|10|20|50 改遥测频率
 *         #A 切匿名协议帧 / #E 切 JustFloat 欧拉角（VOFA+ cube）/ #V 切回文本帧（上电默认文本） */

/*---- 参数 ----------------------------------------*/
#define DBG_BAUD			(115200u)				//波特率
#define DBG_RING_SIZE		(128u)					//RX 环形缓冲字节数（2 的幂）
#define DBG_RING_MASK		(DBG_RING_SIZE - 1u)	//环形缓冲下标掩码
#define DBG_LINE_MAX		(80u)					//单条命令的最大字符数
#define DBG_TX_MAX			(128u)					//一帧遥测的缓冲长度
#define DBG_TX_BODY			(DBG_TX_MAX - 4u)		//正文上限：给 '*' + 两位校验 + '\n' 留位
#define DBG_RX_GAP_MS		(300u)					//半条命令的静默超时(ms)：超过即丢弃
#define DBG_PERIOD_DEF_MS	(100u)					//默认遥测周期(ms)，即 10 Hz
#define DBG_WHEEL_RPM		(150u)					//单轮点动速度(RPM)
#define DBG_WHEEL_ACC		(20u)					//单轮点动加速度(0-255)

/*---- 匿名 V8 协议（0xAB 帧）----*/
#define DBG_ANO_HEAD		(0xABu)		//帧头
#define DBG_ANO_SADDR		(0x21u)		//本机设备 ID（1~199 自定义，与上位机配置一致）
#define DBG_ANO_DADDR		(0xFEu)		//上位机 ID
#define DBG_ANO_ID_PATH		(0xF1u)		//灵活格式帧 1：S16 X / S16 Y（mm），画 XY 路径
#define DBG_ANO_ID_STAT		(0xF2u)		//灵活格式帧 2：S16 YAW / STATE / SEG / TYPE / BLOCKED / OBST
#define DBG_ANO_BUF			(32u)		//单帧最大长度：6 字节头 + DATA + 2 字节校验

/*---- 状态 ----------------------------------------*/
static volatile uint8_t  s_ring[DBG_RING_SIZE];	//RX 环形缓冲（中断写、任务读）
static volatile uint16_t s_head;				//环形缓冲写指针（中断侧）
static volatile uint16_t s_tail;				//环形缓冲读指针（任务侧）
static char     s_line[DBG_LINE_MAX + 1u];		//命令行装配缓冲（留结尾 '\0'）
static uint8_t  s_len;							//已装配字符数
static uint32_t s_rxTick;						//最近一次收到字节的 tick
static uint16_t s_seq;							//遥测帧序号
static uint32_t s_txTick;						//上一帧遥测的 tick
static uint32_t s_periodMs = DBG_PERIOD_DEF_MS;	//遥测周期(ms)，由 #R 改写
static uint8_t  s_mode;							//0 = VOFA 文本帧 1 = 匿名 V8 帧 2 = 欧拉 JustFloat
static uint8_t  s_quiet = 1u;						//1 = 停周期上报（上电默认静默；#Q 停 / #Q1 开，#P 仍可手动发一帧）

/*---- 中断服务：收一个字节进环形缓冲 ----------------------------------------*/

/**
 * @brief  UART4 中断：只处理 RXNE，把字节塞进环形缓冲
 * @note   本函数不调用任何 FreeRTOS API；环满丢新字节
 * @author camelliahm
 */
void UART4_IRQHandler(void)
{
	uint8_t  b;
	uint16_t next;

	if (USART_GetITStatus(UART4, USART_IT_RXNE) != RESET)
	{
		b    = (uint8_t)USART_ReceiveData(UART4);
		next = (uint16_t)((s_head + 1u) & DBG_RING_MASK);

		if (next != s_tail)
		{
			s_ring[s_head] = b;
			s_head = next;
		}
	}
}

/*---- 发送 ----------------------------------------*/

/**
 * @brief  发一个字节，忙等 TXE
 * @param  c 字符
 * @note   阻塞发送，只能在任务上下文调用；无线模块未接时每字节等一个字符时间
 * @author camelliahm
 */
static void dbg_PutChar(char c)
{
	while (USART_GetFlagStatus(UART4, USART_FLAG_TXE) == RESET)
	{
	}

	USART_SendData(UART4, (uint16_t)(uint8_t)c);
}

/**
 * @brief  向缓冲追加字符串
 * @param  buf 目标缓冲  pos 写入位置  s 源字符串
 * @retval 追加后的写入位置
 * @author camelliahm
 */
static uint8_t dbg_PutStr(char *buf, uint8_t pos, const char *s)
{
	while ((*s != '\0') && (pos < (uint8_t)DBG_TX_BODY))
	{
		buf[pos++] = *s++;
	}

	return pos;
}

/**
 * @brief  向缓冲追加十进制整数
 * @param  buf 目标缓冲  pos 写入位置  v 数值（含负号）
 * @retval 追加后的写入位置
 * @note   不引入 printf：newlib-nano 的格式化开销远大于这几个字节
 * @author camelliahm
 */
static uint8_t dbg_PutInt(char *buf, uint8_t pos, int32_t v)
{
	char     tmp[12];
	uint8_t  n = 0u;
	uint32_t u;

	if (v < 0)
	{
		if (pos < (uint8_t)DBG_TX_BODY)
		{
			buf[pos++] = '-';
		}
		u = (uint32_t)(-v);
	}
	else
	{
		u = (uint32_t)v;
	}

	do
	{
		tmp[n++] = (char)('0' + (u % 10u));
		u /= 10u;
	} while ((u != 0u) && (n < (uint8_t)sizeof(tmp)));

	while (n > 0u)
	{
		n--;
		if (pos < (uint8_t)DBG_TX_BODY)
		{
			buf[pos++] = tmp[n];
		}
	}

	return pos;
}

/**
 * @brief  向缓冲追加两位大写十六进制
 * @author camelliahm
 */
static uint8_t dbg_PutHex(char *buf, uint8_t pos, uint8_t v)
{
	static const char hex[] = "0123456789ABCDEF";	//十六进制字符表

	buf[pos++] = hex[(v >> 4) & 0x0Fu];
	buf[pos++] = hex[v & 0x0Fu];

	return pos;
}

/**
 * @brief  按行发一段以 '\0' 结尾的文本（补 '\n'）
 * @author camelliahm
 */
static void dbg_SendLine(const char *s)
{
	while (*s != '\0')
	{
		dbg_PutChar(*s);
		s++;
	}

	dbg_PutChar('\n');
}

/**
 * @brief  回一条 ACK / NAK
 * @param  cmd 命令名（不含 '#'）  ok 1 = ACK
 * @author camelliahm
 */
static void dbg_Ack(const char *cmd, uint8_t ok)
{
	char       b[DBG_LINE_MAX + 8u];	//回包长度随命令名，留足余量
	uint8_t    n = 0u;
	const char *p = (ok != 0u) ? "$ACK," : "$NAK,";

	while (*p != '\0')
	{
		b[n++] = *p++;
	}

	while ((*cmd != '\0') && (n < (uint8_t)(sizeof(b) - 1u)))
	{
		b[n++] = *cmd++;
	}

	b[n] = '\0';

	dbg_SendLine(b);
}

/**
 * @brief  发一帧 VOFA 文本遥测
 * @note   位置取车心场地坐标；yaw 为车头相对场地的航向（0.1 度）
 * @author camelliahm
 */
static void dbg_SendText(void)
{
	char     b[DBG_TX_MAX];
	uint8_t  n = 0u;
	uint8_t  i;
	uint8_t  cs = 0u;
	int16_t  x  = 0;
	int16_t  y  = 0;

	nav_GetWorldPos(&x, &y);

	n = dbg_PutStr(b, n, "$T,");
	n = dbg_PutInt(b, n, (int32_t)s_seq);
	n = dbg_PutStr(b, n, ",");
	n = dbg_PutInt(b, n, (int32_t)(xTaskGetTickCount() * (TickType_t)portTICK_PERIOD_MS));
	n = dbg_PutStr(b, n, ",");
	n = dbg_PutInt(b, n, (int32_t)chassis.state);
	n = dbg_PutStr(b, n, ",");
	n = dbg_PutInt(b, n, (int32_t)nav_GetSeg());
	n = dbg_PutStr(b, n, ",");
	n = dbg_PutInt(b, n, (int32_t)nav_GetSegType());
	n = dbg_PutStr(b, n, ",");
	n = dbg_PutInt(b, n, (int32_t)x);
	n = dbg_PutStr(b, n, ",");
	n = dbg_PutInt(b, n, (int32_t)y);
	n = dbg_PutStr(b, n, ",");
	n = dbg_PutInt(b, n, (int32_t)nav_GetWorldYaw10());
	n = dbg_PutStr(b, n, ",");
	n = dbg_PutInt(b, n, (int32_t)nav_GetBlocked());
	n = dbg_PutStr(b, n, ",");
	n = dbg_PutInt(b, n, (int32_t)nav_GetObstNum());

	for (i = 1u; i < n; i++)
	{
		cs ^= (uint8_t)b[i];
	}

	b[n++] = '*';
	n = dbg_PutHex(b, n, cs);
	b[n++] = '\n';

	for (i = 0u; i < n; i++)
	{
		dbg_PutChar(b[i]);
	}

	s_seq++;
}

/**
 * @brief  追加小端 S16
 * @param  buf 目标缓冲  pos 写入位置  v 数值
 * @retval 追加后的写入位置
 * @author camelliahm
 */
static uint8_t dbg_PutS16(uint8_t *buf, uint8_t pos, int16_t v)
{
	buf[pos++] = (uint8_t)((uint16_t)v & 0xFFu);
	buf[pos++] = (uint8_t)(((uint16_t)v >> 8) & 0xFFu);
	return pos;
}

/**
 * @brief  按匿名 V8 帧格式发一帧
 * @param  id 功能码  data 数据区  len 数据区长度
 * @note   校验：SC = 从 0xAB 到 DATA 末逐字节求和；AC = 每步 SC 再累加（均取低 8 位）
 * @author camelliahm
 */
static void dbg_AnoSend(uint8_t id, const uint8_t *data, uint16_t len)
{
	uint8_t  b[DBG_ANO_BUF];
	uint16_t n = 0u;
	uint16_t i;
	uint8_t  sc = 0u;
	uint8_t  ac = 0u;

	if ((uint16_t)(len + 8u) > (uint16_t)sizeof(b))
	{
		return;
	}

	b[n++] = DBG_ANO_HEAD;
	b[n++] = DBG_ANO_SADDR;
	b[n++] = DBG_ANO_DADDR;
	b[n++] = id;
	b[n++] = (uint8_t)(len & 0xFFu);
	b[n++] = (uint8_t)((len >> 8) & 0xFFu);

	for (i = 0u; i < len; i++)
	{
		b[n++] = data[i];
	}

	for (i = 0u; i < n; i++)
	{
		sc = (uint8_t)(sc + b[i]);
		ac = (uint8_t)(ac + sc);
	}

	b[n++] = sc;
	b[n++] = ac;

	for (i = 0u; i < n; i++)
	{
		dbg_PutChar((char)b[i]);
	}
}

/**
 * @brief  发一帧匿名协议遥测（只用灵活格式帧：0xF1 路径 / 0xF2 状态）
 * @note   0xF1 = X/Y(mm) 供 XY 路径图；0xF2 = 航向 / 状态 / 段号 / 段类型 / 堵边 / 障碍数
 * @author camelliahm
 */
static void dbg_SendAno(void)
{
	uint8_t d[16];
	uint8_t n;
	int16_t x;
	int16_t y;

	nav_GetWorldPos(&x, &y);

	//0xF1 灵活帧 1：S16 X / S16 Y（mm）—— 上位机按 2 个 int16 配置
	n = 0u;
	n = dbg_PutS16(d, n, x);
	n = dbg_PutS16(d, n, y);
	dbg_AnoSend(DBG_ANO_ID_PATH, d, n);

	//0xF2 灵活帧 2：S16 YAW(0.1°) / STATE / SEG / TYPE / BLOCKED / OBST —— 按 6 个 int16 配置
	n = 0u;
	n = dbg_PutS16(d, n, nav_GetWorldYaw10());
	n = dbg_PutS16(d, n, (int16_t)chassis.state);
	n = dbg_PutS16(d, n, (int16_t)nav_GetSeg());
	n = dbg_PutS16(d, n, (int16_t)nav_GetSegType());
	n = dbg_PutS16(d, n, (int16_t)nav_GetBlocked());
	n = dbg_PutS16(d, n, (int16_t)nav_GetObstNum());
	dbg_AnoSend(DBG_ANO_ID_STAT, d, n);
}

/**
 * @brief  追加一个小端 float（4 字节）
 * @param  buf 目标缓冲  pos 写入位置（调用后前移 4）
 * @author camelliahm
 */
static void dbg_PutFloat(uint8_t *buf, uint8_t *pos, float v)
{
	union {
		float   f;
		uint8_t b[4];
	} u;

	u.f = v;

	buf[*pos] = u.b[0]; (*pos)++;
	buf[*pos] = u.b[1]; (*pos)++;
	buf[*pos] = u.b[2]; (*pos)++;
	buf[*pos] = u.b[3]; (*pos)++;
}

/**
 * @brief  按 VOFA+ JustFloat 格式发一帧欧拉角
 * @note   3 个 float（roll / pitch / yaw，单位度）+ 帧尾 00 00 80 7F；
 *         上位机协议选 JustFloat，cube 控件用欧拉角模式绑 I0/I1/I2
 * @author camelliahm
 */
static void dbg_SendEuler(void)
{
	float   e[3];
	float   roll;
	float   pitch;
	float   yaw;
	uint8_t b[16];
	uint8_t n = 0u;
	uint8_t i;

	imu_filter_GetEuler(e);

	roll  = e[2] * 57.29578f;
	pitch = e[1] * 57.29578f;
	yaw   = e[0] * 57.29578f;

	//折到 ±180°：cube 按欧拉角显示，连续累加过 180° 后会看起来"转多/转少"
	while (yaw > 180.0f)  { yaw -= 360.0f; }
	while (yaw < -180.0f) { yaw += 360.0f; }

	dbg_PutFloat(b, &n, roll);
	dbg_PutFloat(b, &n, pitch);
	dbg_PutFloat(b, &n, yaw);

	b[n++] = 0x00u;
	b[n++] = 0x00u;
	b[n++] = 0x80u;
	b[n++] = 0x7Fu;

	for (i = 0u; i < n; i++)
	{
		dbg_PutChar((char)b[i]);
	}
}

/**
 * @brief  按当前模式发一帧遥测
 * @author camelliahm
 */
static void dbg_SendFrame(void)
{
	if (s_mode == 1u)
	{
		dbg_SendAno();
	}
	else if (s_mode == 2u)
	{
		dbg_SendEuler();
	}
	else
	{
		dbg_SendText();
	}
}

/*---- 命令解析 ----------------------------------------*/

/**
 * @brief  解析十进制无符号数
 * @retval 数值；存在非数字或超过 999 时返回 0
 * @author camelliahm
 */
static uint16_t dbg_ParseU16(const char *s, uint8_t len)
{
	uint32_t v = 0u;
	uint8_t  i;

	for (i = 0u; i < len; i++)
	{
		if ((s[i] < '0') || (s[i] > '9'))
		{
			return 0u;
		}

		v = v * 10u + (uint32_t)(s[i] - '0');

		if (v > 999u)
		{
			return 0u;
		}
	}

	return (uint16_t)v;
}

/**
 * @brief  执行一条命令
 * @param  line 命令行（以 '#' 开头）  len 字符数
 * @note   切表只在 IDLE / READY 下受理；#X 只做减速停车，不是急停
 * @author camelliahm
 */
static void dbg_HandleLine(const char *line, uint8_t len)
{
	const char *cmd = &line[1];	//回包里的命令名（不含 '#'）
	uint16_t    hz;
	uint8_t     plan;
	uint8_t     i;
	uint8_t     addr;
	uint8_t     ok = 0u;

	if ((len < 2u) || (line[0] != '#'))
	{
		return;
	}

	switch (line[1])
	{
	case 'P':
		dbg_SendFrame();
		ok = 1u;
		break;

	case 'A':
		s_mode = 1u;		//切匿名 V8 帧（0xF1 XY + 0xF2 状态）
		ok = 1u;
		break;

	case 'E':
		s_mode = 2u;		//切 VOFA+ JustFloat：3 个 float（roll/pitch/yaw，度）
		ok = 1u;
		break;

	case 'V':
		s_mode = 0u;		//切回 VOFA 文本帧
		ok = 1u;
		break;

	case 'B':
		nav_ClearObst();
		ok = 1u;
		break;

	/*
	 * #W<轮号><dir>：轮号 1~4 对应地址 0x01~0x04，dir 0/1 是驱动器原始方向，
	 * 不经过轮子符号修正，用于实车逐个确认转向；#W0 停全部四轮（保持使能）。
	 * 只在 IDLE / READY 受理：RUNNING 下底盘速度每 5 ms 覆盖，点不动。
	 */
	case 'W':
		if ((len == 3u) && (line[2] == '0'))
		{
			__IO uint8_t cmd[8];	//0 速速度帧
			uint8_t     retry;

			//逐轮发：先 Stop_Now，再 0 速重试到发送成功，避免尾部轮子被邮箱挤掉
			for (i = 0u; i < CHASSIS_MOTOR_NUM; i++)
			{
				addr = (uint8_t)(CHASSIS_ADDR_MOTOR_BASE + i);

				can_TxLock();
				Emm_V5_Stop_Now(addr, false);
				can_TxUnlock();

				cmd[0] = addr;
				cmd[1] = 0xF6u;				//速度模式
				cmd[2] = 0u;				//方向
				cmd[3] = 0u;				//速度高字节
				cmd[4] = 0u;				//速度低字节
				cmd[5] = DBG_WHEEL_ACC;
				cmd[6] = 0u;				//多机同步
				cmd[7] = 0x6Bu;				//校验字节

				can_TxLock();
				for (retry = 0u; retry < 5u; retry++)
				{
					if (can_SendCmd(cmd, 8u) == CAN_TxStatus_Ok)
					{
						break;
					}
				}
				can_TxUnlock();
			}
			ok = 1u;
		}
		else if ((len >= 4u) && (line[2] >= '1') && (line[2] <= '4') &&
				 ((line[3] == '0') || (line[3] == '1')) &&
				 ((chassis.state == CHS_IDLE) || (chassis.state == CHS_READY)))
		{
			addr = (uint8_t)(CHASSIS_ADDR_MOTOR_BASE + (uint8_t)(line[2] - '1'));

			can_TxLock();
			can_SetTxGapUs(CAN_CMD_GAP_US);	//使能 / 上报 / 速度三帧连发，帧间留余量
			Emm_V5_En_Control(addr, true, false);
			Emm_V5_Auto_Return_Sys_Params_Timed(addr, S_VEL, CHASSIS_FB_PERIOD_MS);
			can_SetTxGapUs(0u);
			can_TxUnlock();

			vTaskDelay(1);	//使能与速度分开：驱动器要先完成使能才接受速度

			can_TxLock();
			Emm_V5_Vel_Control(addr, (uint8_t)(line[3] - '0'),
							   DBG_WHEEL_RPM, DBG_WHEEL_ACC, false);
			can_TxUnlock();
			ok = 1u;
		}
		break;

	case 'Q':
		//#Q / #Q0 = 停周期上报；#Q1 = 开。不要再做成"切换"：默认已停时切换会反而打开
		if ((len == 3u) && (line[2] == '1'))
		{
			s_quiet = 0u;
			ok = 1u;
		}
		else if ((len == 2u) || ((len == 3u) && (line[2] == '0')))
		{
			s_quiet = 1u;
			ok = 1u;
		}
		break;

	case 'X':
		contract_PostEvent(EV_STOP, 0);
		ok = 1u;
		break;

	case 'M':
		if ((len >= 3u) &&
			((chassis.state == CHS_IDLE) || (chassis.state == CHS_READY)))
		{
			plan = (uint8_t)(line[2] - '0');

			if (plan == 9u)
			{
				ok = (nav_LoadDefault() == true) ? 1u : 0u;
			}
			else if (plan == 0u)
			{
				ok = (nav_LoadTest((uint8_t)NAV_TEST_CHASSIS) == true) ? 1u : 0u;
			}
			else if (plan == 1u)
			{
				ok = (nav_LoadTest((uint8_t)NAV_TEST_PATH) == true) ? 1u : 0u;
			}
			else
			{
				ok = 0u;
			}

			if (ok != 0u)
			{
				nav_Reset();		//换表后从第一段开始，等下一次 START
			}
		}
		break;

	case 'R':
		hz = dbg_ParseU16(&line[2], (uint8_t)(len - 2u));

		switch (hz)
		{
		case 5u:  s_periodMs = 200u; ok = 1u; break;
		case 10u: s_periodMs = 100u; ok = 1u; break;
		case 20u: s_periodMs = 50u;  ok = 1u; break;
		case 50u: s_periodMs = 20u;  ok = 1u; break;
		default:                             break;
		}
		break;

	default:
		break;
	}

	dbg_Ack(cmd, ok);
}

/*---- 对外接口 ----------------------------------------*/

/**
 * @brief  调试通道初始化
 * @note   GPIOC 时钟由 servo_Init() 打开，这里再使能一次是幂等的；
 *         中断内不调 FreeRTOS API，抢占优先级按普通外设给 5
 * @author camelliahm
 */
void dbg_uart_Init(void)
{
	GPIO_InitTypeDef  g;
	USART_InitTypeDef u;
	NVIC_InitTypeDef  n;

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);

	//PC10 = UART4_TX，PC11 = UART4_RX，AF8
	g.GPIO_Pin   = GPIO_Pin_10 | GPIO_Pin_11;
	g.GPIO_Mode  = GPIO_Mode_AF;
	g.GPIO_OType = GPIO_OType_PP;
	g.GPIO_PuPd  = GPIO_PuPd_UP;
	g.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOC, &g);

	GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_UART4);
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_UART4);

	//115200 8N1，收发均开
	u.USART_BaudRate            = DBG_BAUD;
	u.USART_WordLength          = USART_WordLength_8b;
	u.USART_StopBits            = USART_StopBits_1;
	u.USART_Parity              = USART_Parity_No;
	u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	u.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
	USART_Init(UART4, &u);

	n.NVIC_IRQChannel                   = UART4_IRQn;
	n.NVIC_IRQChannelPreemptionPriority = 5;
	n.NVIC_IRQChannelSubPriority        = 0;
	n.NVIC_IRQChannelCmd                = ENABLE;
	NVIC_Init(&n);

	USART_ITConfig(UART4, USART_IT_RXNE, ENABLE);
	USART_Cmd(UART4, ENABLE);
}

/**
 * @brief  调试通道周期处理：取出收到的字节拼行、执行命令、按周期发遥测
 * @note   只能在 STATE 任务上下文调用；发送是阻塞的，故不放 5 ms 控制环。
 *         行首只认 '#'，其余字节一律丢弃，用于断帧后重同步
 * @author camelliahm
 */
void dbg_uart_Step(void)
{
	uint32_t now = xTaskGetTickCount();
	uint8_t  c;

	while (s_tail != s_head)
	{
		c       = s_ring[s_tail];
		s_tail  = (uint16_t)((s_tail + 1u) & DBG_RING_MASK);
		s_rxTick = now;

		if (c == '\n')
		{
			if (s_len > 0u)
			{
				s_line[s_len] = '\0';
				dbg_HandleLine(s_line, s_len);
				s_len = 0u;
			}
			continue;
		}

		if (c == '\r')
		{
			continue;
		}

		if ((s_len == 0u) && (c != '#'))
		{
			continue;		//重同步：行首不是 '#' 的字节全部丢掉
		}

		if (s_len < DBG_LINE_MAX)
		{
			s_line[s_len++] = (char)c;
		}
		else
		{
			s_len = 0u;		//超长：整行作废，等下一个 '#'
		}
	}

	//半条命令的静默超时：丢弃未收完的行，避免断帧一直占着缓冲
	if ((s_len > 0u) && ((now - s_rxTick) > pdMS_TO_TICKS(DBG_RX_GAP_MS)))
	{
		s_len = 0u;
	}

	//遥测定时：s_quiet = 1 时停周期上报，仍可用 #P 手动取一帧
	if ((s_quiet == 0u) && ((now - s_txTick) >= pdMS_TO_TICKS(s_periodMs)))
	{
		s_txTick = now;
		dbg_SendFrame();
	}
}

/**
 * @brief  STATE 任务本轮的等待上限
 * @retval 遥测周期(ms)
 * @note   与 dbg_uart_Step() 同一周期，故调频后事件轮询也跟着变；最短 20 ms
 * @author camelliahm
 */
uint32_t dbg_uart_WaitMs(void)
{
	return s_periodMs;
}

#endif
