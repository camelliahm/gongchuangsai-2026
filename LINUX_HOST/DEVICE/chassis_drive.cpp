#include "chassis_drive.h"

//底盘层（上位机侧）：里程计镜像。四轮运动学、姿态环、停稳判断都在 F4 的 chassis_drive.c

__IO ChassisDrive_t chassisDrive;	//里程计镜像：本侧只读，写者是 F4 的 STAT 帧

/**
 * @brief  里程计镜像清零
 * @note   在 contract_Init() 中调用；实际里程计要等第一帧 STAT 才有值
 * @author camelliahm
 */
void chassis_DriveInit(void)
{
	chassisDrive.odomX       = 0.0f;
	chassisDrive.odomY       = 0.0f;
	chassisDrive.odomYaw     = 0.0f;
	chassisDrive.odomYawCont = 0.0f;
}

/**
 * @brief  把 STAT 帧里的位姿刷进镜像
 * @param  xMM   里程计 X(mm)
 * @param  yMM   里程计 Y(mm)
 * @param  yaw10 航向(0.1 度)，F4 已做 BMI088 + 四轮编码器融合
 * @note   连续域原值直接由 0.1 度还原；归一化副本只给三角函数用
 * @author camelliahm
 */
void chassis_DriveMirror(int16_t xMM, int16_t yMM, int16_t yaw10)
{
	float yaw = (float)yaw10 * 0.1f;

	chassisDrive.odomX       = (float)xMM;
	chassisDrive.odomY       = (float)yMM;
	chassisDrive.odomYawCont = yaw;

	while (yaw >= 180.0f)
	{
		yaw -= 360.0f;
	}

	while (yaw < -180.0f)
	{
		yaw += 360.0f;
	}

	chassisDrive.odomYaw = yaw;
}
