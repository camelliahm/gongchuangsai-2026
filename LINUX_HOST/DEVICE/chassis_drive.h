#ifndef __CHASSIS_DRIVE_H
#define __CHASSIS_DRIVE_H

#include "contract.h"

//底盘层（上位机侧）：只持里程计镜像与目标速度；运动学、四轮闭环与姿态环都在 F4

/*---- 控制环参数 ----*/
#define CHASSIS_CTRL_PERIOD_MS		(5u)	//控制环周期（与 F4 同拍）
#define CHASSIS_ODOM_TIMEOUT_MS		(200u)	//里程计上报超时(ms)：超过即判 F4 上行断流

/* 航向坐标域约定：跨 ±180 的两处误差（导航到位判据、姿态环 PID）必须在
   odomYawCont 上计算。odomYaw 归一化副本只用于内部的三角函数近似。 */
typedef struct {
	float	 odomX;			//里程计累计位移(mm)
	float	 odomY;			//里程计累计位移(mm)
	float	 odomYaw;		//偏航角(度)，归一化到 [-180,180]：仅供内部 sin/cos 近似与显示
	float	 odomYawCont;	//偏航角(度)，连续累加不归一化：航向误差一律读它
} ChassisDrive_t;

extern __IO ChassisDrive_t chassisDrive;

//里程计镜像清零；在 contract_Init() 中调用
void chassis_DriveInit(void);

//把 STAT 帧里的位姿刷进镜像：x/y = mm，yaw10 = 0.1 度（连续域）
void chassis_DriveMirror(int16_t xMM, int16_t yMM, int16_t yaw10);

#endif
