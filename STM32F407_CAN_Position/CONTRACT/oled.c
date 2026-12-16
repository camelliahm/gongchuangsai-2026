#include "oled.h"
#include "oled_font.h"
#include "contract.h"
#include "chassis_drive.h"
#include "auxiliary.h"
#include "servo.h"
#include "input.h"
#include "imu_filter.h"
#include "bmi088.h"
#include "FreeRTOS.h"
#include "task.h"

//软件 I2C GPIO 操作（开漏 + 模块自带上拉；SCL/SDA 须在同一端口）
#define OLED_SCL_H()	GPIO_SetBits(OLED_SCL_PORT, OLED_SCL_PIN)	//SCL 拉高
#define OLED_SCL_L()	GPIO_ResetBits(OLED_SCL_PORT, OLED_SCL_PIN)	//SCL 拉低
#define OLED_SDA_H()	GPIO_SetBits(OLED_SDA_PORT, OLED_SDA_PIN)	//SDA 拉高
#define OLED_SDA_L()	GPIO_ResetBits(OLED_SDA_PORT, OLED_SDA_PIN)	//SDA 拉低

//8x16 字体：每字符 8 列 × 2 页
#define OLED_CHAR_W			(8u)	//字符点阵宽度(列)
#define OLED_CHAR_FIRST		(0x20u)	//可显示的首个 ASCII 码（空格）
#define OLED_CHAR_LAST		(0x7Eu)	//可显示的末个 ASCII 码（'~'）

//显存：按页组织，与 SSD1306 的寻址方式一致
static uint8_t s_gram[OLED_PAGE_NUM][OLED_WIDTH];	//显存：按页组织，一页 8 行 × 128 列
static uint8_t s_addr = OLED_I2C_ADDR;				//当前从机地址（探测后可能为 0x7A）

__IO uint8_t oledComm;	//I2C 应答结果：0=两个地址都无应答 1=0x78 2=0x7A

/*---- 软件 I2C 时序 -----------------------------------*/
#define OLED_I2C_DLY_N		(20u)	//SCL 半周期空转次数：约 1.2 µs @168 MHz，对应 ~400 kHz

/**
 * @brief  I2C 半周期延时
 * @note   纯空转，不依赖 SysTick；次数按 168 MHz 估，实测偏慢可减小
 * @author camelliahm
 */
static void oled_I2cDelay(void)
{
	volatile uint32_t i;

	for (i = 0u; i < OLED_I2C_DLY_N; i++)
	{
		__NOP();
	}
}

/**
 * @brief  I2C 起始条件
 * @author camelliahm
 */
static void oled_I2cStart(void)
{
	OLED_SDA_H();
	oled_I2cDelay();
	OLED_SCL_H();
	oled_I2cDelay();
	OLED_SDA_L();
	oled_I2cDelay();
	OLED_SCL_L();
	oled_I2cDelay();
}

/**
 * @brief  I2C 停止条件
 * @author camelliahm
 */
static void oled_I2cStop(void)
{
	OLED_SDA_L();
	oled_I2cDelay();
	OLED_SCL_H();
	oled_I2cDelay();
	OLED_SDA_H();
	oled_I2cDelay();
}

/**
 * @brief  发送一个字节并读从机应答
 * @param  b 待发送字节
 * @retval 1 = 从机 ACK；0 = 无应答
 * @note   SCL 全由主机驱动，被任务打断只会变慢不会出错，故不需要临界区
 * @author camelliahm
 */
static uint8_t oled_I2cSendByte(uint8_t b)
{
	uint8_t i;
	uint8_t ack;

	for (i = 0u; i < 8u; i++)
	{
		if ((b & 0x80u) != 0u) { OLED_SDA_H(); } else { OLED_SDA_L(); }
		b = (uint8_t)(b << 1);
		oled_I2cDelay();
		OLED_SCL_H();
		oled_I2cDelay();
		OLED_SCL_L();
		oled_I2cDelay();
	}

	//第 9 个时钟：释放 SDA，读从机是否拉低
	OLED_SDA_H();
	oled_I2cDelay();
	OLED_SCL_H();
	oled_I2cDelay();
	ack = (GPIO_ReadInputDataBit(OLED_SDA_PORT, OLED_SDA_PIN) == Bit_RESET) ? 1u : 0u;
	OLED_SCL_L();
	oled_I2cDelay();

	return ack;
}

/**
 * @brief  写一条命令
 * @author camelliahm
 */
static void oled_WriteCmd(uint8_t cmd)
{
	oled_I2cStart();
	(void)oled_I2cSendByte(s_addr);
	(void)oled_I2cSendByte(0x00u);			//控制字节：命令
	(void)oled_I2cSendByte(cmd);
	oled_I2cStop();
}

/**
 * @brief  设置写窗口（页 + 列起点）
 * @author camelliahm
 */
static void oled_SetWindow(uint8_t page, uint8_t x)
{
	oled_WriteCmd((uint8_t)(0xB0u | page));
	oled_WriteCmd((uint8_t)(0x10u | ((x & 0xF0u) >> 4)));
	oled_WriteCmd((uint8_t)(0x00u | (x & 0x0Fu)));
}

/*---- 显存操作 ----------------------------------------*/

/**
 * @brief  清显存（不立即刷面板）
 * @author camelliahm
 */
void oled_Clear(void)
{
	uint8_t page;
	uint8_t x;

	for (page = 0u; page < OLED_PAGE_NUM; page++)
	{
		for (x = 0u; x < OLED_WIDTH; x++)
		{
			s_gram[page][x] = 0x00u;
		}
	}
}

/**
 * @brief  把整块显存刷到面板
 * @note   每页一次 Start/Stop + 连续 128 字节，比"每字节一次事务"快数倍
 * @author camelliahm
 */
void oled_Refresh(void)
{
	uint8_t page;
	uint8_t x;

	for (page = 0u; page < OLED_PAGE_NUM; page++)
	{
		oled_SetWindow(page, 0u);

		oled_I2cStart();
		(void)oled_I2cSendByte(s_addr);
		(void)oled_I2cSendByte(0x40u);		//控制字节：数据
		for (x = 0u; x < OLED_WIDTH; x++)
		{
			(void)oled_I2cSendByte(s_gram[page][x]);
		}
		oled_I2cStop();
	}
}

/**
 * @brief  把一个字符写进显存
 * @param  line 行 1~OLED_LINE_NUM；col 列 1~OLED_COL_NUM
 * @note   越界静默忽略；非可见 ASCII 按空格处理
 * @author camelliahm
 */
static void oled_ShowChar(uint8_t line, uint8_t col, char ch)
{
	const uint8_t *p;
	uint8_t i;
	uint8_t x;
	uint8_t page;

	if ((line < 1u) || (line > OLED_LINE_NUM) || (col < 1u) || (col > OLED_COL_NUM))
	{
		return;
	}

	if (((uint8_t)ch < OLED_CHAR_FIRST) || ((uint8_t)ch > OLED_CHAR_LAST))
	{
		ch = ' ';
	}

	p    = OLED_F8x16[(uint8_t)ch - OLED_CHAR_FIRST];
	x    = (uint8_t)((col - 1u) * OLED_CHAR_W);
	page = (uint8_t)((line - 1u) * 2u);		//8x16 → 每行占 2 页

	for (i = 0u; i < OLED_CHAR_W; i++)
	{
		s_gram[page][x + i]        = p[i];			//上半页
		s_gram[page + 1u][x + i]   = p[i + OLED_CHAR_W];	//下半页
	}
}

/**
 * @brief  在显存里写一个字符串
 * @author camelliahm
 */
void oled_ShowString(uint8_t line, uint8_t col, const char *str)
{
	uint8_t i = 0u;

	if (str == NULL)
	{
		return;
	}

	while ((str[i] != '\0') && ((uint16_t)(col + i) <= OLED_COL_NUM))
	{
		oled_ShowChar(line, (uint8_t)(col + i), str[i]);
		i++;
	}
}

/**
 * @brief  10 的 n 次幂
 * @author camelliahm
 */
static uint32_t oled_Pow10(uint8_t n)
{
	uint32_t r = 1u;
	uint8_t i;

	for (i = 0u; i < n; i++)
	{
		r *= 10u;
	}

	return r;
}

/**
 * @brief  写一个带符号十进制数（固定位数，不足补前导 0）
 * @param  len 数字位数（不含符号占位）
 * @note   用整数显示，避开 microLIB 下的浮点 printf
 * @author camelliahm
 */
void oled_ShowNum(uint8_t line, uint8_t col, int32_t num, uint8_t len)
{
	uint32_t v;
	uint8_t i;
	uint8_t c = col;

	if (num < 0)
	{
		oled_ShowChar(line, c, '-');
		c++;
		v = (uint32_t)(-num);
	}
	else
	{
		v = (uint32_t)num;
	}

	for (i = 0u; i < len; i++)
	{
		oled_ShowChar(line, (uint8_t)(c + i),
			(char)(v / oled_Pow10((uint8_t)(len - i - 1u)) % 10u + (uint32_t)'0'));
	}
}

/**
 * @brief  写一个带符号定点小数（整数部分补前导 0）
 * @param  val 待显示值  intLen 整数位数  decLen 小数位数
 * @note   不用 printf 的 %f（microLIB 不带浮点格式化）；超 intLen 位按上限显示
 * @author camelliahm
 */
void oled_ShowFloat(uint8_t line, uint8_t col, float val, uint8_t intLen, uint8_t decLen)
{
	uint32_t scale  = oled_Pow10(decLen);	//小数位对应的倍率
	uint32_t maxInt = oled_Pow10(intLen);	//整数位上限
	uint32_t scaled;						//放大后的定点整数
	uint32_t ip;							//整数部分
	uint32_t fp;							//小数部分
	uint8_t c = col;

	if (val != val) { val = 0.0f; }			//NaN 保护：滤波器异常时别把转换带进未定义值

	//符号位固定占 1 列（正数留空），过零时小数点不左右跳
	if (val < 0.0f)
	{
		oled_ShowChar(line, c, '-');
		val = -val;
	}
	else
	{
		oled_ShowChar(line, c, ' ');
	}
	c++;

	if (val > (float)(maxInt - 1u) + (float)(scale - 1u) / (float)scale)
	{
		val = (float)(maxInt - 1u) + (float)(scale - 1u) / (float)scale;	//钳到 999.9 这类上限
	}

	scaled = (uint32_t)(val * (float)scale + 0.5f);	//四舍五入到 decLen 位
	ip = scaled / scale;
	fp = scaled % scale;

	oled_ShowNum(line, c, (int32_t)ip, intLen);
	oled_ShowChar(line, (uint8_t)(c + intLen), '.');
	oled_ShowNum(line, (uint8_t)(c + intLen + 1u), (int32_t)fp, decLen);
}

/**
 * @brief  组装整车状态页并刷新
 * @note   数据源：chassis（状态与目标速度）、chassisDrive（里程计）、
 *         chassisMotor[]（在线位图）、lift（升降高度）
 * @author camelliahm
 */
void oled_ShowStatus(void)
{
	char buf[8];	//行内短串缓冲：四轮在线位图 4 位 + '\0'
	uint8_t i;

	oled_Clear();

	//行1：状态名 + 启停区号 + 四轮在线位图（第 1 位 = 0x01，如 "1101" = 0x03 掉线）
	oled_ShowString(1u, 1u, contract_StateName(chassis.state));

	buf[0] = 'D';
	buf[1] = (char)('0' + input_DockSel());		//现场抽签选定的启停区：D1 / D2
	buf[2] = '\0';
	oled_ShowString(1u, 9u, buf);

	for (i = 0u; i < CHASSIS_MOTOR_NUM; i++)
	{
		buf[i] = (chassisMotor[i].online != 0u) ? '1' : '0';
	}
	buf[CHASSIS_MOTOR_NUM] = '\0';
	oled_ShowString(1u, 12u, buf);

	//行2：目标底盘速度 vx / vy (mm/s)
	oled_ShowString(2u, 1u, "V");
	oled_ShowNum(2u, 2u, (int32_t)chassis.vx, 4u);
	oled_ShowNum(2u, 9u, (int32_t)chassis.vy, 4u);

	//行3：四轮逆解目标转速(RPM)，确认导航给的速度是否真的进了下发
	oled_ShowString(3u, 1u, "W");
	oled_ShowNum(3u, 2u, (int32_t)chassisDrive.wheelTarget[0], 3u);
	oled_ShowNum(3u, 6u, (int32_t)chassisDrive.wheelTarget[1], 3u);
	oled_ShowNum(3u, 10u, (int32_t)chassisDrive.wheelTarget[2], 3u);
	oled_ShowNum(3u, 14u, (int32_t)chassisDrive.wheelTarget[3], 3u);

	//行4：实际航向 A（度，±180）+ 姿态环输出 E（0.1°/s，非 0 = 修正在起作用）
	oled_ShowString(4u, 1u, "A");
	oled_ShowNum(4u, 2u, (int32_t)chassisDrive.odomYaw, 3u);
	oled_ShowString(4u, 6u, "E");
	oled_ShowNum(4u, 7u, (int32_t)chassisDrive.yawFix, 4u);

	oled_Refresh();
}

/**
 * @brief  取最接近当前角度的档位序号
 * @param  now 当前角(°)  deg 档位角表  num 档位数
 * @retval 0 ~ num-1；num = 0 时返回 0
 * @note   手动页用它在档位前打星号；斜坡中途取最近档，星号随动作移动
 * @author camelliahm
 */
static uint8_t oled_NearestDeg(float now, const float *deg, uint8_t num)
{
	uint8_t i;
	uint8_t best = 0u;
	float   d;
	float   bestD = 0.0f;

	for (i = 0u; i < num; i++)
	{
		d = now - deg[i];

		if (d < 0.0f)
		{
			d = -d;
		}

		if ((i == 0u) || (d < bestD))
		{
			bestD = d;
			best  = i;
		}
	}

	return best;
}

/**
 * @brief  组装手动调参页并刷新
 * @note   按 input 当前调节对象选页；升降轴页显高度与步进，夹爪页显开/合，
 *         旋转轴页显档位，物料盘页显槽位。仅供标定现场，非自动流程
 * @author camelliahm
 */
void oled_ShowManual(void)
{
	uint8_t obj = input_ManualObj();

	oled_Clear();

	switch (obj)
	{
	case MANUAL_LIFT:
	{
		int32_t h10 = (int32_t)(lift_GetHeightMM() * 10.0f);	//0.1 mm 分辨率

		oled_ShowString(1u, 1u, "LIFT");
		oled_ShowString(1u, 7u, "H:");
		oled_ShowNum(1u, 9u, h10 / 10, 3u);
		oled_ShowString(1u, 12u, ".");
		oled_ShowNum(1u, 13u, (h10 % 10 < 0) ? -(h10 % 10) : (h10 % 10), 1u);
	}

		//第 2 行：零点状态 —— 未标零时高度基准不可信
		if (lift.homed != 0u)
		{
			oled_ShowString(2u, 1u, "ZERO OK");
		}
		else
		{
			oled_ShowString(2u, 1u, "NO ZERO");
		}

		//第 2 行右侧：目标高度
		oled_ShowString(2u, 9u, "T");
		oled_ShowNum(2u, 10u, (int32_t)LIFT_PULSE_TO_MM(lift.target), 4u);

		oled_ShowString(3u, 1u, "DEC INC 5mm");
		oled_ShowString(4u, 1u, "DEC+INC=ZERO");
		break;

	case MANUAL_JAW:
	{
		oled_ShowString(1u, 1u, "JAW");
		//四档实时角度：0 / 45 / 90 / 180，DEC/INC 键逐档切换
		oled_ShowFloat(1u, 5u, servo_GetAngle(GRIP_JAW_CH), 3u, 1u);
		oled_ShowString(2u, 1u, "0 45 90 180");
		oled_ShowString(3u, 1u, "DEC<INC> 4 STEP");
		break;
	}

	case MANUAL_ROT:
	{
		static const float rotDeg[3] = { GRIP_ROT_PICK_DEG, GRIP_ROT_SAFE_DEG, GRIP_ROT_PLACE_DEG };	//旋转轴三档：取料 / 安全 / 落盘
		uint8_t cur = oled_NearestDeg(grip.rotNow, rotDeg, 3u);	//当前最接近哪一档

		oled_ShowString(1u, 1u, "ROT");
		oled_ShowString(2u, 1u, (cur == 0u) ? "* 45 pick" : "  45 pick");
		oled_ShowString(3u, 1u, (cur == 1u) ? "* 135 safe" : "  135 safe");
		oled_ShowString(4u, 1u, (cur == 2u) ? "* 225 place" : "  225 place");
		break;
	}

	case MANUAL_TRAY:
	{
		static const float trayDeg[GRIP_TRAY_POS_NUM] = { GRIP_TRAY_POS1_DEG, GRIP_TRAY_POS2_DEG, GRIP_TRAY_POS3_DEG };	//物料盘三槽角
		uint8_t cur = oled_NearestDeg(grip.trayNow, trayDeg, (uint8_t)GRIP_TRAY_POS_NUM);	//当前最接近哪一槽

		oled_ShowString(1u, 1u, "TRAY");
		oled_ShowString(1u, 7u, "DEC<INC>");
		oled_ShowString(2u, 1u, (cur == 0u) ? "* slot 1" : "  slot 1");
		oled_ShowString(3u, 1u, (cur == 1u) ? "* slot 2" : "  slot 2");
		oled_ShowString(4u, 1u, (cur == 2u) ? "* slot 3" : "  slot 3");
		break;
	}

	case MANUAL_GYRO:
	{
		float gyr[3];
		float euler[3];
		float bias[3];
		float roll;
		float pitch;
		float yaw;
		uint8_t aid;
		uint8_t gid;

		bmi088_GetId(&aid, &gid);	//开机自检缓存的 ID：正常 ACC=30、GYR=15
		imu_filter_GetGyr(gyr);
		imu_filter_GetGyrBias(bias);
		imu_filter_GetEuler(euler);

		roll  = euler[2] * 57.29578f;
		pitch = euler[1] * 57.29578f;
		yaw   = euler[0] * 57.29578f;

		while (roll > 180.0f)   { roll -= 360.0f; }
		while (roll < -180.0f)  { roll += 360.0f; }
		while (pitch > 180.0f)  { pitch -= 360.0f; }
		while (pitch < -180.0f) { pitch += 360.0f; }
		while (yaw > 180.0f)    { yaw -= 360.0f; }
		while (yaw < -180.0f)   { yaw += 360.0f; }

		//第 1 行：两颗芯片 ID
		oled_ShowString(1u, 1u, "ID");
		oled_ShowNum(1u, 4u, aid, 3u);
		oled_ShowNum(1u, 8u, gid, 3u);

		//第 2 行：roll / pitch（度，1 位小数）
		oled_ShowString(2u, 1u, "R");
		oled_ShowFloat(2u, 2u, roll, 3u, 1u);
		oled_ShowString(2u, 9u, "P");
		oled_ShowFloat(2u, 10u, pitch, 3u, 1u);

		//第 3 行：yaw（度，1 位小数）
		oled_ShowString(3u, 1u, "Y");
		oled_ShowFloat(3u, 2u, yaw, 3u, 1u);

		//第 4 行：GZ 角速度（°/s，1 位小数；已去零偏，静止应为 0.0）
		oled_ShowString(4u, 1u, "GZ");
		oled_ShowFloat(4u, 4u, (gyr[2] - bias[2]) * 57.29578f, 3u, 1u);
		break;
	}

	default:
		break;
	}

	oled_Refresh();
}

/**
 * @brief  探测从机是否应答
 * @param  addr 8 位写地址（如 0x78）
 * @retval 1 = 有 ACK
 * @note   只发地址字节，不读写数据；用于开机 / 热插拔时确认通信
 * @author camelliahm
 */
static uint8_t oled_Probe(uint8_t addr)
{
	uint8_t ok;

	oled_I2cStart();
	ok = oled_I2cSendByte(addr);
	oled_I2cStop();

	return ok;
}

/**
 * @brief  SSD1306 上电配置序列
 * @note   须在探测到应答之后调用
 * @author camelliahm
 */
static void oled_Config(void)
{
	oled_WriteCmd(0xAE);		//关显示
	oled_WriteCmd(0xD5);		//时钟分频 / 振荡频率
	oled_WriteCmd(0x80);
	oled_WriteCmd(0xA8);		//多路复用率
	oled_WriteCmd(0x3F);
	oled_WriteCmd(0xD3);		//显示偏移
	oled_WriteCmd(0x00);
	oled_WriteCmd(0x40);		//起始行
	oled_WriteCmd(0xA1);		//左右方向：正常
	oled_WriteCmd(0xC8);		//上下方向：正常
	oled_WriteCmd(0xDA);		//COM 引脚配置
	oled_WriteCmd(0x12);
	oled_WriteCmd(0x81);		//对比度
	oled_WriteCmd(0xCF);
	oled_WriteCmd(0xD9);		//预充电周期
	oled_WriteCmd(0xF1);
	oled_WriteCmd(0xDB);		//VCOMH 电压
	oled_WriteCmd(0x30);
	oled_WriteCmd(0xA4);		//输出跟随显存
	oled_WriteCmd(0xA6);		//正常显示（非反色）
	oled_WriteCmd(0x8D);		//电荷泵
	oled_WriteCmd(0x14);
	oled_WriteCmd(0xAF);		//开显示
}

/**
 * @brief  探测 + 配置
 * @retval 1 = 通信成功（oledComm 已置 1/2）；0 = 两个地址都无应答
 * @note   先试 0x78，再试 0x7A；成功与否写在全局 oledComm 上，调试器可读
 * @author camelliahm
 */
static uint8_t oled_Startup(void)
{
	s_addr = (uint8_t)OLED_I2C_ADDR;

	if (oled_Probe(s_addr) != 0u)
	{
		oledComm = 1u;
	}
	else if (oled_Probe((uint8_t)(OLED_I2C_ADDR | 0x02u)) != 0u)
	{
		s_addr   = (uint8_t)(OLED_I2C_ADDR | 0x02u);
		oledComm = 2u;
	}
	else
	{
		oledComm = 0u;
		return 0u;
	}

	oled_Config();
	oled_Clear();
	oled_Refresh();

	return 1u;
}

/**
 * @brief  初始化（GPIO、上电时序、探测、SSD1306 配置）
 * @note   上电延时用空循环，不依赖 SysTick，故调度器启动前后都能调用；
 *         没探到应答也照常返回，由 oled_Step() 每秒重试一次
 * @author camelliahm
 */
void oled_Init(void)
{
	GPIO_InitTypeDef g;
	uint32_t i;
	uint32_t j;

	//上电稳定延时（约 50ms）
	for (i = 0u; i < 200u; i++)
	{
		for (j = 0u; j < 20000u; j++)
		{
			__NOP();
		}
	}

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

	g.GPIO_Pin   = OLED_SCL_PIN | OLED_SDA_PIN;
	g.GPIO_Mode  = GPIO_Mode_OUT;
	g.GPIO_OType = GPIO_OType_OD;
	g.GPIO_PuPd  = GPIO_PuPd_UP;
	g.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(OLED_SCL_PORT, &g);

	OLED_SCL_H();
	OLED_SDA_H();

	(void)oled_Startup();
}

/**
 * @brief  周期调用：按 OLED_REFRESH_MS 限速刷新，手动模式刷手动页、其余刷状态页
 * @note   还没探到应答时，每秒重试一次探测 + 初始化（方便边接线边看）
 * @author camelliahm
 */
void oled_Step(void)
{
	static uint32_t s_last;	//上次刷新时刻（静态，跨调用保留）
	uint32_t now = xTaskGetTickCount();

	if (oledComm == 0u)
	{
		if ((now - s_last) >= pdMS_TO_TICKS(1000u))
		{
			s_last = now;
			(void)oled_Startup();
		}
		return;
	}

	if ((now - s_last) >= pdMS_TO_TICKS(OLED_REFRESH_MS))
	{
		s_last = now;

		if (input_ManualActive() != 0u)
		{
			oled_ShowManual();
		}
		else
		{
			oled_ShowStatus();
		}
	}
}
