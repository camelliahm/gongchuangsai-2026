#include "bmi088.h"
#include <stddef.h>

/* BMI088 硬件 SPI1 驱动：SCK=PA5、MISO=PA6、MOSI=PA7（AF5，SDO1/SDO2 共用）、CSB1=PB0（ACC）、CSB2=PB1（GYR）。
 * 加速度计与陀螺仪靠 CS 分时选通，共用一根 MISO；初始化阶段先用 GPIO 位操作把芯片从 I2C 切到 SPI。 */

static uint8_t s_accId;		//开机自检读到的加速度计 ID（正常 0x1E）
static uint8_t s_gyrId;		//开机自检读到的陀螺仪 ID（正常 0x0F）

__IO uint8_t bmi088Ok;		//1 = 陀螺仪在线（IMU 可用的前提）
__IO uint8_t bmi088AccOk;	//1 = 加速度计也在线（只影响 pitch/roll，不影响航向）
__IO uint8_t bmi088I2cMask;	//开机 I2C 扫描结果：bit0 0x18 / bit1 0x19 / bit2 0x68 / bit3 0x69
__IO uint8_t bmi088PinUp;	//引脚自检-上拉读数：bit0 PA5(SCK) / bit1 PA6(MISO) / bit2 PA7(MOSI)
__IO uint8_t bmi088PinDn;	//引脚自检-下拉读数：同上位序

/*---- CS 控制（低有效）----*/static void cs_acc(uint8_t en)
{
	if (en) { GPIO_ResetBits(BMI088_CSB1_PORT, BMI088_CSB1_PIN); }	//拉低选通
	else    { GPIO_SetBits(BMI088_CSB1_PORT, BMI088_CSB1_PIN); }
}

static void cs_gyr(uint8_t en)
{
	if (en) { GPIO_ResetBits(BMI088_CSB2_PORT, BMI088_CSB2_PIN); }
	else    { GPIO_SetBits(BMI088_CSB2_PORT, BMI088_CSB2_PIN); }
}

/*---- 初始化用：软件 SPI 位操作（切接口模式时 SPI1 尚未使能）----*/
static void sck_h(void) { GPIO_SetBits(BMI088_SCK_PORT, BMI088_SCK_PIN); }
static void sck_l(void) { GPIO_ResetBits(BMI088_SCK_PORT, BMI088_SCK_PIN); }
static void mosi(uint8_t b) { (b) ? GPIO_SetBits(BMI088_SDI_PORT, BMI088_SDI_PIN) : GPIO_ResetBits(BMI088_SDI_PORT, BMI088_SDI_PIN); }
static uint8_t miso(void)  { return GPIO_ReadInputDataBit(BMI088_SDO_PORT, BMI088_SDO_PIN); }

static void spi_write_byte(uint8_t b)
{
	uint8_t i;
	for (i = 0u; i < 8u; i++)
	{
		mosi((b & 0x80u) ? 1u : 0u);
		b <<= 1;
		sck_h();
		sck_l();
	}
}

static uint8_t spi_read_byte(void)
{
	uint8_t i, r = 0u;
	for (i = 0u; i < 8u; i++)
	{
		r <<= 1;
		sck_h();
		if (miso()) { r |= 1u; }
		sck_l();
	}
	return r;
}

/*---- 硬件 SPI1 收发（模式 3：空闲 SCK 高，第二个边沿采样）----*/

/**
 * @brief  SPI1 初始化：PA5/PA6/PA7 切 AF5，主机、8 位、软件 NSS
 * @note   APB2 84 MHz 分频 16 → 5.25 MHz（BMI088 上限 10 MHz）；
 *         mode 3 让 CS 抬起时 SCK 仍为高，避免芯片按边沿判回 I2C
 * @author camelliahm
 */
static void spi1_HwInit(void)
{
	GPIO_InitTypeDef g;
	SPI_InitTypeDef s;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_SPI1, ENABLE);

	GPIO_PinAFConfig(BMI088_SCK_PORT, GPIO_PinSource5, GPIO_AF_SPI1);	//SCK
	GPIO_PinAFConfig(BMI088_SDO_PORT, GPIO_PinSource6, GPIO_AF_SPI1);	//MISO
	GPIO_PinAFConfig(BMI088_SDI_PORT, GPIO_PinSource7, GPIO_AF_SPI1);	//MOSI

	g.GPIO_Pin   = BMI088_SCK_PIN | BMI088_SDO_PIN | BMI088_SDI_PIN;
	g.GPIO_Mode  = GPIO_Mode_AF;
	g.GPIO_OType = GPIO_OType_PP;
	g.GPIO_PuPd  = GPIO_PuPd_UP;		//MISO 靠上拉保持空闲高
	g.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &g);

	SPI_I2S_DeInit(SPI1);
	s.SPI_Direction         = SPI_Direction_2Lines_FullDuplex;
	s.SPI_Mode              = SPI_Mode_Master;
	s.SPI_DataSize          = SPI_DataSize_8b;
	s.SPI_CPOL              = SPI_CPOL_High;
	s.SPI_CPHA              = SPI_CPHA_2Edge;
	s.SPI_NSS               = SPI_NSS_Soft;
	s.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_16;
	s.SPI_FirstBit          = SPI_FirstBit_MSB;
	s.SPI_CRCPolynomial     = 7;
	SPI_Init(SPI1, &s);

	SPI_Cmd(SPI1, ENABLE);
}

/**
 * @brief  全双工收发一个字节
 * @param  out 待发送字节
 * @retval 同一拍收到的字节（读时 out 传 0x00）
 * @author camelliahm
 */
static uint8_t spi_xfer(uint8_t out)
{
	while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET) { }
	SPI_I2S_SendData(SPI1, out);
	while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET) { }

	return (uint8_t)SPI_I2S_ReceiveData(SPI1);
}

/**
 * @brief  等末字节移完再抬 CS
 * @note   读 RXNE 只说明末位已采样，BSY 未清就抬 CS 会截断尾位
 * @author camelliahm
 */
static void spi_wait_idle(void)
{
	while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_BSY) != RESET) { }
}

/**
 * @brief  空循环延时
 * @param  n 循环次数（约 n/3.3 µs @168 MHz）
 * @author camelliahm
 */
static void bmi088_DelayNop(uint32_t n)
{
	volatile uint32_t i;

	for (i = 0u; i < n; i++)
	{
		__NOP();
	}
}

/*---- 诊断用：PA5/PA6/PA7 引脚自检 ----*/

/**
 * @brief  三根 SPI 线做上拉 / 下拉读数，判断是否被短到地或 3.3 V
 * @note   正常（悬空或接高阻输入）：上拉读 1、下拉读 0，即 up=7 / dn=0；
 *         MISO 短地 → up 的 bit1 为 0；短 3.3 V → dn 的 bit1 为 1
 * @author camelliahm
 */
static void bmi088_PinTest(void)
{
	GPIO_InitTypeDef g;
	uint8_t up = 0u;
	uint8_t dn = 0u;

	g.GPIO_Pin   = BMI088_SCK_PIN | BMI088_SDO_PIN | BMI088_SDI_PIN;
	g.GPIO_Mode  = GPIO_Mode_IN;
	g.GPIO_OType = GPIO_OType_PP;
	g.GPIO_Speed = GPIO_Speed_2MHz;

	g.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_Init(GPIOA, &g);
	bmi088_DelayNop(2000u);

	if (GPIO_ReadInputDataBit(BMI088_SCK_PORT, BMI088_SCK_PIN) != Bit_RESET) { up |= 0x01u; }
	if (GPIO_ReadInputDataBit(BMI088_SDO_PORT, BMI088_SDO_PIN) != Bit_RESET) { up |= 0x02u; }
	if (GPIO_ReadInputDataBit(BMI088_SDI_PORT, BMI088_SDI_PIN) != Bit_RESET) { up |= 0x04u; }

	g.GPIO_PuPd = GPIO_PuPd_DOWN;
	GPIO_Init(GPIOA, &g);
	bmi088_DelayNop(2000u);

	if (GPIO_ReadInputDataBit(BMI088_SCK_PORT, BMI088_SCK_PIN) != Bit_RESET) { dn |= 0x01u; }
	if (GPIO_ReadInputDataBit(BMI088_SDO_PORT, BMI088_SDO_PIN) != Bit_RESET) { dn |= 0x02u; }
	if (GPIO_ReadInputDataBit(BMI088_SDI_PORT, BMI088_SDI_PIN) != Bit_RESET) { dn |= 0x04u; }

	bmi088PinUp = up;
	bmi088PinDn = dn;

	//恢复：SCK/MOSI 推挽输出，MISO 上拉输入
	g.GPIO_Pin   = BMI088_SCK_PIN | BMI088_SDI_PIN;
	g.GPIO_Mode  = GPIO_Mode_OUT;
	g.GPIO_OType = GPIO_OType_PP;
	g.GPIO_PuPd  = GPIO_PuPd_NOPULL;
	g.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &g);

	g.GPIO_Pin  = BMI088_SDO_PIN;
	g.GPIO_Mode = GPIO_Mode_IN;
	g.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_Init(GPIOA, &g);
}

/*---- 诊断用 I2C 扫描：PS 悬空时芯片会落在 I2C 模式，用它判断芯片是否活着 ----*/

/**
 * @brief  I2C 半周期延时（约 3 µs，100~150 kHz）
 * @author camelliahm
 */
static void i2c_Delay(void)
{
	bmi088_DelayNop(60u);
}

/** @brief  I2C 时钟线（PA5） */
static void i2c_Scl(uint8_t v)
{
	if (v) { GPIO_SetBits(BMI088_SCK_PORT, BMI088_SCK_PIN); }
	else   { GPIO_ResetBits(BMI088_SCK_PORT, BMI088_SCK_PIN); }
	i2c_Delay();
}

/** @brief  I2C 数据线（PA7） */
static void i2c_Sda(uint8_t v)
{
	if (v) { GPIO_SetBits(BMI088_SDI_PORT, BMI088_SDI_PIN); }
	else   { GPIO_ResetBits(BMI088_SDI_PORT, BMI088_SDI_PIN); }
	i2c_Delay();
}

/** @brief  读数据线电平 */
static uint8_t i2c_SdaRead(void)
{
	return (GPIO_ReadInputDataBit(BMI088_SDI_PORT, BMI088_SDI_PIN) == Bit_SET) ? 1u : 0u;
}

/** @brief  起始条件 */
static void i2c_Start(void)
{
	i2c_Sda(1);
	i2c_Scl(1);
	i2c_Sda(0);
	i2c_Scl(0);
}

/** @brief  停止条件 */
static void i2c_Stop(void)
{
	i2c_Sda(0);
	i2c_Scl(1);
	i2c_Sda(1);
}

/**
 * @brief  I2C 写一个字节
 * @retval 1 = 从机 ACK
 * @author camelliahm
 */
static uint8_t i2c_Write(uint8_t b)
{
	uint8_t i;
	uint8_t ack;

	for (i = 0u; i < 8u; i++)
	{
		i2c_Sda((uint8_t)((b & 0x80u) ? 1u : 0u));
		b = (uint8_t)(b << 1);
		i2c_Scl(1);
		i2c_Scl(0);
	}

	i2c_Sda(1);		//释放 SDA
	i2c_Scl(1);
	ack = (i2c_SdaRead() == 0u) ? 1u : 0u;
	i2c_Scl(0);

	return ack;
}

/**
 * @brief  探测某个 7 位地址是否有从机应答
 * @author camelliahm
 */
static uint8_t i2c_Probe(uint8_t addr7)
{
	uint8_t ack;

	i2c_Start();
	ack = i2c_Write((uint8_t)(addr7 << 1));
	i2c_Stop();

	return ack;
}

/**
 * @brief  按 I2C 扫描 0x18/0x19/0x68/0x69，结果写入 bmi088I2cMask
 * @note   仅用于诊断；扫完把 PA5/PA7 恢复成推挽输出，稍后由 spi1_HwInit 切成 AF5
 * @author camelliahm
 */
static void bmi088_I2cScan(void)
{
	GPIO_InitTypeDef g;

	g.GPIO_Pin   = BMI088_SCK_PIN | BMI088_SDI_PIN;
	g.GPIO_Mode  = GPIO_Mode_OUT;
	g.GPIO_OType = GPIO_OType_OD;		//I2C 开漏
	g.GPIO_PuPd  = GPIO_PuPd_UP;
	g.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &g);

	i2c_Sda(1);
	i2c_Scl(1);

	bmi088I2cMask = 0u;
	if (i2c_Probe(0x18u) != 0u) { bmi088I2cMask |= 0x01u; }
	if (i2c_Probe(0x19u) != 0u) { bmi088I2cMask |= 0x02u; }
	if (i2c_Probe(0x68u) != 0u) { bmi088I2cMask |= 0x04u; }
	if (i2c_Probe(0x69u) != 0u) { bmi088I2cMask |= 0x08u; }

	g.GPIO_OType = GPIO_OType_PP;		//恢复 SPI 推挽
	g.GPIO_PuPd  = GPIO_PuPd_NOPULL;
	GPIO_Init(GPIOA, &g);
}

/*---- 寄存器读写（ACC / GYR 靠 CS 选通）----*/
static uint8_t acc_read_reg(uint8_t reg)
{
	uint8_t v;
	cs_acc(1);
	(void)spi_xfer(reg | 0x80u);		//读：最高位置 1
	(void)spi_xfer(0x00u);				//加速度计：地址后首字节无效，多读一个哑字节
	v = spi_xfer(0x00u);
	spi_wait_idle();
	cs_acc(0);
	return v;
}

/**
 * @brief  读加速度计任意寄存器（诊断用）
 * @param  reg 寄存器地址
 * @retval 寄存器值
 * @author camelliahm
 */
uint8_t bmi088_AccRegRead(uint8_t reg)
{
	return acc_read_reg(reg);
}

static void acc_write_reg(uint8_t reg, uint8_t val)
{
	cs_acc(1);
	(void)spi_xfer(reg & 0x7Fu);		//写：最高位清 0
	(void)spi_xfer(val);
	spi_wait_idle();
	cs_acc(0);
}

static uint8_t gyr_read_reg(uint8_t reg)
{
	uint8_t v;
	cs_gyr(1);
	(void)spi_xfer(reg | 0x80u);
	v = spi_xfer(0x00u);				//陀螺仪：无哑字节，地址后直接返回
	spi_wait_idle();
	cs_gyr(0);
	return v;
}

static void gyr_write_reg(uint8_t reg, uint8_t val)
{
	cs_gyr(1);
	(void)spi_xfer(reg & 0x7Fu);
	(void)spi_xfer(val);
	spi_wait_idle();
	cs_gyr(0);
}

/**
 * @brief  BMI088 初始化
 * @note   软复位 → 量程（ACC ±3g、GYR ±2000°/s）→ ODR → 自检 ID
 * @author camelliahm
 */
bool bmi088_Init(void)
{
	GPIO_InitTypeDef g;
	volatile uint32_t i;

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB, ENABLE);

	//SCK / MOSI / CSB1 / CSB2 推挽输出；MISO 上拉输入
	g.GPIO_Mode  = GPIO_Mode_OUT;
	g.GPIO_OType = GPIO_OType_PP;
	g.GPIO_PuPd  = GPIO_PuPd_NOPULL;
	g.GPIO_Speed = GPIO_Speed_50MHz;

	g.GPIO_Pin = BMI088_SCK_PIN;
	GPIO_Init(BMI088_SCK_PORT, &g);
	g.GPIO_Pin = BMI088_SDI_PIN;
	GPIO_Init(BMI088_SDI_PORT, &g);
	g.GPIO_Pin = BMI088_CSB1_PIN;
	GPIO_Init(BMI088_CSB1_PORT, &g);
	g.GPIO_Pin = BMI088_CSB2_PIN;
	GPIO_Init(BMI088_CSB2_PORT, &g);

	g.GPIO_Mode  = GPIO_Mode_IN;
	g.GPIO_PuPd  = GPIO_PuPd_UP;
	g.GPIO_Pin   = BMI088_SDO_PIN;
	GPIO_Init(BMI088_SDO_PORT, &g);

	//CS 置高（未选通）、SCK 空闲低
	cs_acc(0);
	cs_gyr(0);
	sck_l();

	//诊断：先做引脚自检（上拉/下拉读数），再按 I2C 扫一遍（PS 悬空时芯片会应答）
	bmi088_PinTest();
	bmi088_I2cScan();
	sck_l();

	//BMI088 上电默认 I2C：CS 上升沿（SCK 保持高）切到 SPI；两种时序各做一次更保险
	cs_acc(1);
	(void)spi_write_byte(0x80u);
	(void)spi_read_byte();
	cs_acc(0);

	sck_h();
	cs_acc(1);
	(void)spi_write_byte(0x80u);
	(void)spi_read_byte();
	sck_h();
	cs_acc(0);

	cs_gyr(1);
	(void)spi_write_byte(0x80u);
	(void)spi_read_byte();
	cs_gyr(0);

	sck_h();
	cs_gyr(1);
	(void)spi_write_byte(0x80u);
	(void)spi_read_byte();
	sck_h();
	cs_gyr(0);

	spi1_HwInit();		//切硬件 SPI1：此刻 SCK 仍为高，AF 接管后空闲态即高

	bmi088_DelayNop(20000u);

	//先读芯片 ID：陀螺仪在线是可用前提；加速度计允许单独失效，不阻断初始化
	for (i = 0u; i < 8u; i++)
	{
		s_accId = acc_read_reg(0x00u);
		s_gyrId = gyr_read_reg(0x00u);

		if ((s_accId == BMI088_ACC_ID) && (s_gyrId == BMI088_GYR_ID))
		{
			break;
		}

		bmi088_DelayNop(20000u);
	}

	bmi088AccOk = (s_accId == BMI088_ACC_ID) ? 1u : 0u;
	bmi088Ok    = (s_gyrId == BMI088_GYR_ID) ? 1u : 0u;

	if (bmi088Ok == 0u)
	{
		return false;		//陀螺仪都不在线：IMU 整体不可用
	}

	//陀螺仪：软复位 → 量程 ±2000°/s → 带宽 → 使能
	gyr_write_reg(0x14u, 0xB6u);
	bmi088_DelayNop(100000u);	//约 30ms 等复位生效
	gyr_write_reg(0x0Fu, 0x00u);
	gyr_write_reg(0x10u, 0x02u);
	gyr_write_reg(0x11u, 0x00u);

	//加速度计：在线才配置（顺序按 Bosch/Linux 驱动：先 0x7D 使能，再 0x7C 退 suspend）
	if (bmi088AccOk != 0u)
	{
		(void)acc_read_reg(0x1Du);			//哑读 INT_STATUS：开 SPI 接口
		acc_write_reg(0x7Eu, 0xB6u);		//软复位
		bmi088_DelayNop(20000u);			//约 6 ms，满足 ≥1 ms
		(void)acc_read_reg(0x1Du);			//复位后再哑读一次，重新开 SPI
		acc_write_reg(0x7Du, 0x04u);		//使能加速度计 + 温度
		bmi088_DelayNop(100000u);			//约 30 ms，满足 ≥5 ms
		acc_write_reg(0x7Cu, 0x00u);		//退出 suspend
		bmi088_DelayNop(20000u);			//≥1 ms
		acc_write_reg(0x41u, 0x00u);		//量程 ±3g
		acc_write_reg(0x40u, 0xA7u);		//ODR/OSR
	}

	//配置后再确认一次：陀螺仪必须仍在，加速度计按实际结果
	s_accId = acc_read_reg(0x00u);
	s_gyrId = gyr_read_reg(0x00u);
	bmi088AccOk = (s_accId == BMI088_ACC_ID) ? 1u : 0u;
	bmi088Ok    = (s_gyrId == BMI088_GYR_ID) ? 1u : 0u;

	return (bmi088Ok != 0u) ? true : false;
}

/**
 * @brief  读开机自检缓存的芯片 ID
 * @param  accId 输出加速度计 ID（可为空）  gyrId 输出陀螺仪 ID（可为空）
 * @note   只读缓存，不碰 SPI；供 OLED 显示，避免与控制环抢总线
 * @author camelliahm
 */
void bmi088_GetId(uint8_t *accId, uint8_t *gyrId)
{
	if (accId != NULL)
	{
		*accId = s_accId;
	}

	if (gyrId != NULL)
	{
		*gyrId = s_gyrId;
	}
}

/**
 * @brief  读加速度计原始值
 * @param  acc 输出 int16[3]（X/Y/Z），单位 = ±3g / 32768
 * @note   从 0x12 起连读 6 字节，小端拼 int16
 * @author camelliahm
 */
void bmi088_ReadAccRaw(int16_t acc[3])
{
	uint8_t buf[6];
	uint8_t i;

	cs_acc(1);
	(void)spi_xfer(0x12u | 0x80u);	//起始寄存器 0x12，读
	(void)spi_xfer(0x00u);			//加速度计：地址后首字节无效
	for (i = 0u; i < 6u; i++) { buf[i] = spi_xfer(0x00u); }
	spi_wait_idle();
	cs_acc(0);

	acc[0] = (int16_t)((uint16_t)buf[1] << 8 | buf[0]);
	acc[1] = (int16_t)((uint16_t)buf[3] << 8 | buf[2]);
	acc[2] = (int16_t)((uint16_t)buf[5] << 8 | buf[4]);
}

/**
 * @brief  读陀螺仪原始值
 * @param  gyr 输出 int16[3]（X/Y/Z），单位 = ±2000°/s / 32768
 * @note   从 0x02 起连读 6 字节，小端拼 int16
 * @author camelliahm
 */
void bmi088_ReadGyrRaw(int16_t gyr[3])
{
	uint8_t buf[6];
	uint8_t i;

	cs_gyr(1);
	(void)spi_xfer(0x02u | 0x80u);	//起始寄存器 0x02，读
	for (i = 0u; i < 6u; i++) { buf[i] = spi_xfer(0x00u); }
	spi_wait_idle();
	cs_gyr(0);

	gyr[0] = (int16_t)((uint16_t)buf[1] << 8 | buf[0]);
	gyr[1] = (int16_t)((uint16_t)buf[3] << 8 | buf[2]);
	gyr[2] = (int16_t)((uint16_t)buf[5] << 8 | buf[4]);
}

/**
 * @brief  读加速度计（m/s²）
 * @param  acc 输出 float[3]
 * @author camelliahm
 */
void bmi088_ReadAccMss(float acc[3])
{
	int16_t raw[3];
	bmi088_ReadAccRaw(raw);
	acc[0] = (float)raw[0] / 32768.0f * BMI088_ACC_RANGE_G * BMI088_G_TO_MSS;
	acc[1] = (float)raw[1] / 32768.0f * BMI088_ACC_RANGE_G * BMI088_G_TO_MSS;
	acc[2] = (float)raw[2] / 32768.0f * BMI088_ACC_RANGE_G * BMI088_G_TO_MSS;
}

/**
 * @brief  读陀螺仪（rad/s）
 * @param  gyr 输出 float[3]
 * @author camelliahm
 */
void bmi088_ReadGyrRad(float gyr[3])
{
	int16_t raw[3];
	bmi088_ReadGyrRaw(raw);
	gyr[0] = (float)raw[0] / 32768.0f * BMI088_GYR_RANGE_DPS * 0.0174533f;
	gyr[1] = (float)raw[1] / 32768.0f * BMI088_GYR_RANGE_DPS * 0.0174533f;
	gyr[2] = (float)raw[2] / 32768.0f * BMI088_GYR_RANGE_DPS * 0.0174533f;
}
