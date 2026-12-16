#include "imu_filter.h"
#include "bmi088.h"
#include "math.h"
#include "FreeRTOS.h"
#include "task.h"

/* IMU 滤波：一阶低通去噪 + 互补滤波解算姿态。
 * 陀螺仪积分得短期姿态（噪声累积会漂），加速度计反推重力方向得长期姿态（稳但怕振动），
 * 按 β 加权融合，抑制漂移又滤掉振动。
 * 例外：航向（yaw）用原始角速度积分，不低通 —— 低通的相位滞后会原样变成航向读数滞后。 */

static float s_lpf_gyr[3];	//陀螺仪低通后的角速度（pitch/roll 与显示用）
static float s_raw_gyr[3];	//最近一帧原始角速度（航向积分用，不经过低通）
static float s_lpf_acc[3];	//加速度计低通后的加速度
static float s_euler[3];	//当前姿态（rad）：yaw/pitch/roll
static float s_accBias[3];	//加速度零偏（上电静止平均，m/s²）
static float s_biasSum[3];	//零偏累加
static uint16_t s_biasCnt;	//零偏累加拍数
static uint8_t s_biasDone;	//1 = 零偏已标定
static float s_gyrBias[3];	//陀螺零偏（上电静止平均，rad/s）
static float s_gbSum[3];	//陀螺零偏累加
static uint16_t s_gbCnt;	//陀螺零偏累加拍数
static uint8_t s_gbDone;	//1 = 陀螺零偏已标定
static uint16_t s_stillCnt;	//静止判据连续拍数（零偏慢速跟踪用）
static uint32_t s_lastTick;	//上次更新的 tick，用于算 dt
static uint8_t s_dtValid;	//1 = tick 基准已建立（首次 Update 后置位）

/**
 * @brief  复位滤波状态
 * @note   不取 tick（调度器启动前可安全调用）；tick 基准在首次 Update 建立
 * @author camelliahm
 */
void imu_filter_Init(void)
{
	s_lpf_gyr[0] = 0.0f; s_lpf_gyr[1] = 0.0f; s_lpf_gyr[2] = 0.0f;
	s_raw_gyr[0] = 0.0f; s_raw_gyr[1] = 0.0f; s_raw_gyr[2] = 0.0f;
	s_lpf_acc[0] = 0.0f; s_lpf_acc[1] = 0.0f; s_lpf_acc[2] = 0.0f;
	s_euler[0] = 0.0f; s_euler[1] = 0.0f; s_euler[2] = 0.0f;
	s_accBias[0] = 0.0f; s_accBias[1] = 0.0f; s_accBias[2] = 0.0f;
	s_biasSum[0] = 0.0f; s_biasSum[1] = 0.0f; s_biasSum[2] = 0.0f;
	s_biasCnt = 0u;
	s_biasDone = 0u;
	s_gyrBias[0] = 0.0f; s_gyrBias[1] = 0.0f; s_gyrBias[2] = 0.0f;
	s_gbSum[0] = 0.0f; s_gbSum[1] = 0.0f; s_gbSum[2] = 0.0f;
	s_gbCnt = 0u;
	s_gbDone = 0u;
	s_stillCnt = 0u;
	s_lastTick = 0u;
	s_dtValid = 0u;
}

/**
 * @brief  喂入原始数据并更新姿态
 * @param  gyr   陀螺仪角速度（rad/s，3 轴）
 * @param  acc   加速度计比力（m/s²，3 轴）；传 NULL 表示加速度计离线，只做陀螺积分
 * @param  euler 输出欧拉角（rad，yaw/pitch/roll）
 * @note   输入由 bmi088_ReadGyrRad / ReadAccMss 提供；dt 用 tick 差值自算，自适应任务抢占抖动
 * @author camelliahm
 */
void imu_filter_Update(float gyr[3], float acc[3], float euler[3])
{
	float norm = 0.0f, accPitch, accRoll, dt;
	float ax, ay, az;
	uint32_t now;

	/*---- 0. tick 差值算 dt（秒）----*/
	now = xTaskGetTickCount();
	if (s_dtValid == 0u)
	{
		s_lastTick = now;		//首次调用：只建立 tick 基准，不算 dt
		s_dtValid = 1u;
		dt = 0.005f;
	}
	else
	{
		dt = (float)(now - s_lastTick) / (float)configTICK_RATE_HZ;
		s_lastTick = now;
		if (dt <= 0.0f || dt > 0.1f) { dt = 0.005f; }	//异常钳到标称 5ms
	}

	/*---- 1. 一阶低通去噪 ----*/
	s_raw_gyr[0] = gyr[0]; s_raw_gyr[1] = gyr[1]; s_raw_gyr[2] = gyr[2];

	s_lpf_gyr[0] += IMU_LPF_ALPHA_GYR * (gyr[0] - s_lpf_gyr[0]);
	s_lpf_gyr[1] += IMU_LPF_ALPHA_GYR * (gyr[1] - s_lpf_gyr[1]);
	s_lpf_gyr[2] += IMU_LPF_ALPHA_GYR * (gyr[2] - s_lpf_gyr[2]);

	if (acc != NULL)
	{
		s_lpf_acc[0] += IMU_LPF_ALPHA_ACC * (acc[0] - s_lpf_acc[0]);
		s_lpf_acc[1] += IMU_LPF_ALPHA_ACC * (acc[1] - s_lpf_acc[1]);
		s_lpf_acc[2] += IMU_LPF_ALPHA_ACC * (acc[2] - s_lpf_acc[2]);
	}

	/* 上电静止约 1 s（200 拍）分别平均出加速度零偏与陀螺零偏；之后不再更新。
	 * 陀螺零偏不标定的话 yaw 积分会一直漂（-0.2°/s → 60 s 漂 12°） */
	if (s_gbDone == 0u)
	{
		s_gbSum[0] += gyr[0];
		s_gbSum[1] += gyr[1];
		s_gbSum[2] += gyr[2];
		s_gbCnt++;

		if (s_gbCnt >= 200u)
		{
			s_gyrBias[0] = s_gbSum[0] / 200.0f;
			s_gyrBias[1] = s_gbSum[1] / 200.0f;
			s_gyrBias[2] = s_gbSum[2] / 200.0f;
			s_gbDone = 1u;
		}
	}

	if ((acc != NULL) && (s_biasDone == 0u))
	{
		s_biasSum[0] += acc[0];
		s_biasSum[1] += acc[1];
		s_biasSum[2] += acc[2];
		s_biasCnt++;

		if (s_biasCnt >= 200u)
		{
			s_accBias[0] = s_biasSum[0] / 200.0f;
			s_accBias[1] = s_biasSum[1] / 200.0f;
			s_accBias[2] = s_biasSum[2] / 200.0f;
			s_biasDone = 1u;
		}
	}

	/*---- 2. 陀螺仪积分（短期姿态，须先扣零偏，否则 yaw 按零偏速率匀速漂）----*/
	s_euler[0] += (s_raw_gyr[2] - s_gyrBias[2]) * dt;	//yaw 绕 z 轴：用原始值，低通会带来约 30ms 滞后（240°/s 时是 7°）
	s_euler[1] += (s_lpf_gyr[1] - s_gyrBias[1]) * dt;	//pitch 绕 y 轴（横向轴）：IMU 的 X 是前后轴
	s_euler[2] += (s_lpf_gyr[0] - s_gyrBias[0]) * dt;	//roll 绕 x 轴（前后轴）：IMU 的 Y 是左右轴

	/*---- 3/4. 加速度计在时才做重力校正；离线时 pitch/roll 保留纯陀螺积分 ----*/
	if (acc != NULL)
	{
		ax = s_lpf_acc[0];
		ay = s_lpf_acc[1];
		az = s_lpf_acc[2];
		norm = sqrtf(ax * ax + ay * ay + az * az);
		if (norm > 1e-6f)		//防除零
		{
			ax /= norm;
			ay /= norm;
			az /= norm;
		}
		accPitch = atan2f(ax, sqrtf(ay * ay + az * az));	//绕 y 轴（横向轴）倾角：重力落到前后轴 ax
		accRoll  = atan2f(ay, az);							//绕 x 轴（前后轴）倾角：重力落到左右轴 ay

		s_euler[1] = (1.0f - IMU_CF_BETA) * s_euler[1] + IMU_CF_BETA * accPitch;
		s_euler[2] = (1.0f - IMU_CF_BETA) * s_euler[2] + IMU_CF_BETA * accRoll;
		//yaw 无法靠重力校正（重力沿 z 轴不提供航向），保持陀螺仪积分
	}

	/*---- 5. 静止时慢速跟踪零偏：上电标定被晃动污染、或温漂，都会让 yaw 匀速漂 ----*/
	if ((s_gbDone != 0u) && (acc != NULL))
	{
		float lim = IMU_STILL_GYR_DPS * 0.0174533f;	//°/s → rad/s

		if ((fabsf(s_raw_gyr[0] - s_gyrBias[0]) < lim)
		 && (fabsf(s_raw_gyr[1] - s_gyrBias[1]) < lim)
		 && (fabsf(s_raw_gyr[2] - s_gyrBias[2]) < lim)
		 && (fabsf(norm - 9.80665f) < IMU_STILL_ACC_DEV))
		{
			if (s_stillCnt < IMU_BIAS_TRACK_CNT) { s_stillCnt++; }
		}
		else
		{
			s_stillCnt = 0u;
		}

		if (s_stillCnt >= IMU_BIAS_TRACK_CNT)
		{
			s_gyrBias[0] += IMU_BIAS_TRACK_ALPHA * (s_raw_gyr[0] - s_gyrBias[0]);
			s_gyrBias[1] += IMU_BIAS_TRACK_ALPHA * (s_raw_gyr[1] - s_gyrBias[1]);
			s_gyrBias[2] += IMU_BIAS_TRACK_ALPHA * (s_raw_gyr[2] - s_gyrBias[2]);
		}
	}

	euler[0] = s_euler[0];
	euler[1] = s_euler[1];
	euler[2] = s_euler[2];
}

/**
 * @brief  周期更新：读 BMI088 → 低通 + 互补融合
 * @note   由控制环每周期调用；内部读原始数据并换算物理量后喂入 Update
 * @author camelliahm
 */
void imu_filter_Step(void)
{
	float gyr[3], acc[3], euler[3];

	if (bmi088Ok == 0u)
	{
		return;		//陀螺仪不在线：姿态保持上次值（航向由里程计兜底）
	}

	bmi088_ReadGyrRad(gyr);

	if (bmi088AccOk != 0u)
	{
		bmi088_ReadAccMss(acc);
		imu_filter_Update(gyr, acc, euler);
	}
	else
	{
		//加速度计不在线：pitch/roll 走纯陀螺积分（会漂，但转动跟手）
		imu_filter_Update(gyr, NULL, euler);
	}
}

/**
 * @brief  读回当前姿态
 * @param  euler 输出欧拉角（rad，yaw/pitch/roll）
 * @note   返回内部暂存的姿态，不触发新采样
 * @author camelliahm
 */
void imu_filter_GetEuler(float euler[3])
{
	euler[0] = s_euler[0];
	euler[1] = s_euler[1];
	euler[2] = s_euler[2];
}

/**
 * @brief  读回低通后的角速度
 * @param  gyr 输出 rad/s（x/y/z）
 * @note   只读缓存，不碰 SPI；供 OLED 等慢任务显示，避免与控制环抢 SPI
 * @author camelliahm
 */
void imu_filter_GetGyr(float gyr[3])
{
	gyr[0] = s_lpf_gyr[0];
	gyr[1] = s_lpf_gyr[1];
	gyr[2] = s_lpf_gyr[2];
}

/**
 * @brief  读回原始（未低通）角速度
 * @param  gyr 输出 rad/s（x/y/z）
 * @note   航向积分必须用这一路：低通在 5ms/α=0.15 下约 30ms 滞后，
 *         240°/s 时会把航向读数拖后 7°，姿态环据此刹车必然冲过目标
 * @author camelliahm
 */
void imu_filter_GetGyrRaw(float gyr[3])
{
	gyr[0] = s_raw_gyr[0];
	gyr[1] = s_raw_gyr[1];
	gyr[2] = s_raw_gyr[2];
}

/**
 * @brief  读回低通后的加速度
 * @param  acc 输出 m/s²（x/y/z）
 * @author camelliahm
 */
void imu_filter_GetAcc(float acc[3])
{
	acc[0] = s_lpf_acc[0];
	acc[1] = s_lpf_acc[1];
	acc[2] = s_lpf_acc[2];
}

/**
 * @brief  读回加速度零偏（上电静止 200 拍平均）
 * @param  bias 输出 m/s²（x/y/z）
 * @author camelliahm
 */
void imu_filter_GetAccBias(float bias[3])
{
	bias[0] = s_accBias[0];
	bias[1] = s_accBias[1];
	bias[2] = s_accBias[2];
}

/**
 * @brief  读回陀螺零偏（上电静止 200 拍平均）
 * @param  bias 输出 rad/s（x/y/z）
 * @author camelliahm
 */
void imu_filter_GetGyrBias(float bias[3])
{
	bias[0] = s_gyrBias[0];
	bias[1] = s_gyrBias[1];
	bias[2] = s_gyrBias[2];
}
