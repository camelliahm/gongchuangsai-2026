#ifndef __IMU_FILTER_H
#define __IMU_FILTER_H

#include "stm32f4xx.h"
#include "FreeRTOS.h"

//IMU 滤波层（一阶低通 + 互补滤波），纯算法不碰硬件，输入由 bmi088 读出后喂入

/*---- 低通滤波系数（一阶 IIR，α 越大越灵敏、越不平滑）----*/
#define IMU_LPF_ALPHA_GYR	(0.15f)		//陀螺仪低通系数
#define IMU_LPF_ALPHA_ACC	(0.10f)		//加速度计低通系数

/*---- 互补滤波增益（β 越大越信任加速度计，越小越信任陀螺仪）----*/
#define IMU_CF_BETA			(0.02f)		//互补滤波增益，典型 0.02~0.05

/*---- 陀螺零偏：静止慢速跟踪（补温漂与"上电时在动"造成的标定误差）----*/
#define IMU_STILL_GYR_DPS	(2.0f)		//静止判据：三轴角速度与零偏之差都低于 2 °/s
#define IMU_STILL_ACC_DEV	(0.6f)		//静止判据：合加速度与 1 g 的偏差上限（m/s²）
#define IMU_BIAS_TRACK_CNT	(100u)		//连续静止 100 拍（5 ms/拍 = 0.5 s）后才开始跟踪
#define IMU_BIAS_TRACK_ALPHA	(0.002f)	//跟踪系数：约 2.5 s 时间常数

//复位滤波状态（清历史值与 tick 基准），可安全在调度器启动前调用一次
void imu_filter_Init(void);

//周期更新：读 BMI088 → 低通 + 互补融合，更新内部姿态；由控制环每周期调用
void imu_filter_Step(void);

//读回当前姿态（rad，yaw/pitch/roll）；无数据时返回上次结果
void imu_filter_GetEuler(float euler[3]);

//读回低通后的角速度(rad/s) / 加速度(m/s²)，不触发新采样（供 OLED 等慢任务看）
//航向积分不要用低通值：用 imu_filter_GetGyrRaw()，低通会带来约 30ms 滞后
void imu_filter_GetGyr(float gyr[3]);
void imu_filter_GetAcc(float acc[3]);

//读回加速度零偏（上电静止平均，m/s²）
void imu_filter_GetAccBias(float bias[3]);

//读回陀螺零偏（上电静止平均，rad/s）
void imu_filter_GetGyrBias(float bias[3]);

#define IMU_GYR_SCALE	(1.0f)		//陀螺比例标定：原地转 360° 实测 n° 时改成 360/n

//读回原始（未低通）角速度(rad/s)：航向积分 / 姿态环的测量值用这一路
void imu_filter_GetGyrRaw(float gyr[3]);

//喂入角速度（rad/s）与加速度（m/s²），低通 + 互补融合，输出欧拉角（rad，yaw/pitch/roll）
void imu_filter_Update(float gyr[3], float acc[3], float euler[3]);

#endif
