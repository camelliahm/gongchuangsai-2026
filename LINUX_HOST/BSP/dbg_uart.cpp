#include "dbg_uart.h"
#include <cstdio>

#if DBG_UART

#include "contract.h"
#include "nav.h"
#include "chassis_drive.h"
#include "tick.h"
#include "lidar.h"

/* UART4 无线调试通道：文本 CSV 遥测 + '#' 开头命令
 * 遥测帧：$T,seq,t_ms,state,seg,type,x,y,yaw10,blocked,obst*cs\n
 *         全整数（mm / 0.1 度），cs = '$' 之后到 '*' 之前的字节异或
 * 命令帧：'#' 开头、'\n' 结束，回 $ACK,<命令> 或 $NAK,<命令>
 *         #M0 底盘测试表 / #M1 找路测试表 / #M5 节点序列测试表 / #M9 正式表（仅 IDLE/READY 生效）
 *         #N<数字序列> 装订节点序列（PC 规划结果直接下发，如 #N0369；#N 无参 = 清空）
 *         #P 立即发一帧 / #B 清障碍记忆 / #X 减速停车 / #R5|10|20|50 改遥测频率
 *         #L 立即回一帧雷达位姿（$L,fresh,age,x,y,yaw10,q,pts,seq）
 *         #A 切匿名协议帧 / #V 切回文本帧（上电默认文本） */

/*---- 参数 ----------------------------------------*/
#define DBG_BAUD			(115200u)				//波特率
#define DBG_RING_SIZE		(128u)					//RX 环形缓冲字节数（2 的幂）
#define DBG_RING_MASK		(DBG_RING_SIZE - 1u)	//环形缓冲下标掩码
#define DBG_LINE_MAX		(80u)					//单条命令的最大字符数
#define DBG_TX_MAX			(128u)					//一帧遥测的缓冲长度
#define DBG_TX_BODY			(DBG_TX_MAX - 4u)		//正文上限：给 '*' + 两位校验 + '\n' 留位
#define DBG_RX_GAP_MS		(300u)					//半条命令的静默超时(ms)：超过即丢弃
#define DBG_PERIOD_DEF_MS	(100u)					//默认遥测周期(ms)，即 10 Hz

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
static uint8_t  s_mode;							//0 = VOFA 文本帧 1 = 匿名 V8 帧

/*---- 中断服务：收一个字节进环形缓冲 ----------------------------------------*/

/**
 * @brief  UART4 中断：只处理 RXNE，把字节塞进环形缓冲
 * @note   本函数不调用任何 FreeRTOS API；环满丢新字节
 * @author camelliahm
 */
/**
 * @brief  从标准输入取一个字节（等价 UART4 RXNE）
 * @retval 收到的字节；无数据时返回 0 且 *ok 置 0
 * @note   Linux 侧把原 UART4 中断改成非阻塞读 stdin，环形缓冲与解析逻辑完全不变
 * @author camelliahm
 */
static uint8_t dbg_ReadByte(uint8_t *ok)
{
	int ch = fgetc(stdin);

	if (ch == EOF)
	{
		clearerr(stdin);
		*ok = 0u;
		return 0u;
	}

	*ok = 1u;
	return (uint8_t)ch;
}

/*---- 发送 ----------------------------------------*/

/**
 * @brief  发一个字节（等价 UART4 TXE 忙等发送）
 * @param  c 字符
 * @note   Linux 侧直写 stdout 并立即刷新，保证上位机实时看到遥测帧
 * @author camelliahm
 */
static void dbg_PutChar(char c)
{
	(void)fputc((int)(uint8_t)c, stdout);
	(void)fflush(stdout);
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
	n = dbg_PutInt(b, n, (int32_t)tick_Now());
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
 * @brief  按当前模式发一帧遥测
 * @author camelliahm
 */
static void dbg_SendFrame(void)
{
	if (s_mode == 1u)
	{
		dbg_SendAno();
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

	case 'L':
	{
		LidarPose_t p;
		char        b[DBG_LINE_MAX + 8u];
		uint8_t     n = 0u;

		(void)lidar_GetPose(&p);

		n = dbg_PutStr(b, n, "$L,");
		n = dbg_PutInt(b, n, (int32_t)p.fresh);
		n = dbg_PutStr(b, n, ",");
		n = dbg_PutInt(b, n, (int32_t)p.ageMs);
		n = dbg_PutStr(b, n, ",");
		n = dbg_PutInt(b, n, (int32_t)p.xMm);
		n = dbg_PutStr(b, n, ",");
		n = dbg_PutInt(b, n, (int32_t)p.yMm);
		n = dbg_PutStr(b, n, ",");
		n = dbg_PutInt(b, n, (int32_t)(p.yawDeg * 10.0f));
		n = dbg_PutStr(b, n, ",");
		n = dbg_PutInt(b, n, (int32_t)p.quality);
		n = dbg_PutStr(b, n, ",");
		n = dbg_PutInt(b, n, (int32_t)p.points);
		n = dbg_PutStr(b, n, ",");
		n = dbg_PutInt(b, n, (int32_t)p.seq);
		b[n] = '\0';

		dbg_SendLine(b);
		ok = 1u;
		break;
	}

	case 'A':
		s_mode = 1u;		//切匿名 V8 帧（0xF1 XY + 0xF2 状态）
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

	case 'X':
		contract_PostEvent(EV_STOP, 0);
		ok = 1u;
		break;

	/*
	 * #N<数字序列>：装订节点序列（PC 规划结果直接下发），如 #N0369；#N 无参 = 清空
	 * 只在 IDLE/READY 受理；序列合法后需装 #M5 表再启动
	 */
	case 'N':
		if ((chassis.state == CHS_IDLE) || (chassis.state == CHS_READY))
		{
			if (len == 2u)
			{
				ok = (nav_NodePathSet(NULL, 0u) == true) ? 1u : 0u;
			}
			else
			{
				ok = (nav_NodePathSet(&line[2], (uint8_t)(len - 2u)) == true) ? 1u : 0u;
			}
		}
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
			else if (plan == 5u)
			{
				ok = (nav_LoadTest((uint8_t)NAV_TEST_NODEPATH) == true) ? 1u : 0u;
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
 * @note   Linux 侧无 UART4 硬件，stdin 天然可用；只需把 stdout 设为行缓冲关闭，
 *         保证每帧遥测立即到达终端
 * @author camelliahm
 */
void dbg_uart_Init(void)
{
	(void)setvbuf(stdout, NULL, _IONBF, 0);
	(void)setvbuf(stdin,  NULL, _IONBF, 0);
}

/**
 * @brief  调试通道周期处理：取出收到的字节拼行、执行命令、按周期发遥测
 * @note   只能在 STATE 任务上下文调用；发送是阻塞的，故不放 5 ms 控制环。
 *         行首只认 '#'，其余字节一律丢弃，用于断帧后重同步
 * @author camelliahm
 */
void dbg_uart_Step(void)
{
	uint32_t now = tick_Now();
	uint8_t  c;
	uint8_t  ok;

	//把 stdin 里已到达的字节搬进环形缓冲（替代 UART4 中断）
	for (;;)
	{
		uint16_t next;

		c = dbg_ReadByte(&ok);
		if (ok == 0u)
		{
			break;
		}

		next = (uint16_t)((s_head + 1u) & DBG_RING_MASK);
		if (next == s_tail)
		{
			break;			//环满：丢新字节，与 STM32 版一致
		}

		s_ring[s_head] = c;
		s_head = next;
	}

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
	if ((s_len > 0u) && ((now - s_rxTick) > tick_ToTicks(DBG_RX_GAP_MS)))
	{
		s_len = 0u;
	}

	//遥测定时
	if ((now - s_txTick) >= tick_ToTicks(s_periodMs))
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
