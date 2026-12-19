#ifndef __LIDAR_H
#define __LIDAR_H

#include <stdint.h>

/* LCB 侧雷达位姿接收：独立线程收 UDP 位姿帧，只更新结果槽位
 * 5 ms 控制环只调 lidar_GetPose() 读槽位，不在环内做接收或匹配
 * 数据来源：ROS2 桥接进程（LINUX_HOST/lidar_bridge）经 127.0.0.1:39001 发来 */

/*---- 位姿槽位 ----*/
typedef struct {
	uint8_t  valid;		//1 = 至少收到过一帧合法位姿
	uint8_t  fresh;		//1 = 当前帧未超时（ageMs <= LIDAR_POSE_TIMEOUT_MS）
	uint16_t seq;		//最近一帧的帧号
	uint16_t quality;	//匹配质量 0~1000，0 = 桥接侧未匹配（冻结）
	uint16_t points;	//参与匹配的点数
	uint32_t ageMs;		//距最近一帧的时长(ms)
	uint32_t rxCount;	//累计收到的合法帧数
	float    xMm;		//车体基准点场地 X (mm)
	float    yMm;		//车体基准点场地 Y (mm)
	float    yawDeg;	//车头世界航向(度，+X=0，逆时针为正)
} LidarPose_t;

void    lidar_Init(void);					//创建接收线程并绑定 UDP 端口（幂等）
uint8_t lidar_GetPose(LidarPose_t *out);	//读位姿槽位；返回 1 = 有效且未超时
uint8_t lidar_Fresh(void);					//1 = 位姿未超时

#endif /* __LIDAR_H */
