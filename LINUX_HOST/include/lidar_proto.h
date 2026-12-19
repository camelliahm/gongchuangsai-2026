/* lidar_proto.h —— 雷达位姿桥接协议（LCB 与 ROS2 桥接进程共用）
 *
 * 传输：UDP 回环 127.0.0.1:39001，每帧雷达一次，定长 30 字节小端
 * 语义：车体基准点场地坐标 (mm) + 车头世界航向 (度，+X=0，逆时针为正，−180~180)
 *       车体基准点 = 车体旋转中心地面投影，3D 外参偏移已在桥接侧扣除
 *
 * ⚠ 本文件只放线与公共常量，两端须逐字节一致；改动版本号须同步 */
#ifndef __LIDAR_PROTO_H
#define __LIDAR_PROTO_H

#include <stdint.h>
#include <stddef.h>

/*---- 公共参数 ----*/
#define LIDAR_PROTO_MAGIC		(0x534F504Cu)	//帧头 "LPOS"（小端字节 L P O S）
#define LIDAR_PROTO_VERSION		(1u)			//协议版本，不一致直接丢帧
#define LIDAR_PROTO_PORT		(39001u)		//UDP 端口（回环）
#define LIDAR_POSE_TIMEOUT_MS	(500u)			//位姿超时(ms)：超过即视为桥接进程断流
#define LIDAR_QUALITY_MAX		(1000u)			//匹配质量满值

/*---- 数据帧（30 字节，packed 无填充）----*/
#pragma pack(push, 1)
typedef struct {
	uint32_t magic;		//魔数 LIDAR_PROTO_MAGIC
	uint16_t version;	//协议版本
	uint16_t seq;		//递增帧号（回绕）
	uint32_t stampMs;	//桥接侧发送时刻(ms，单调时钟)
	float    xMm;		//车体基准点场地 X (mm)
	float    yMm;		//车体基准点场地 Y (mm)
	float    yawDeg;	//车头世界航向(度)
	uint16_t quality;	//匹配质量 0~1000：内点占比，0 = 本帧未匹配
	uint16_t points;	//参与匹配的点数
	uint16_t crc16;		//前面全部字节的 CRC16-CCITT
} LidarPosePkt_t;
#pragma pack(pop)

#define LIDAR_POSE_PKT_SIZE		(30u)			//定长帧字节数
#define LIDAR_POSE_CRC_LEN		(28u)			//CRC 覆盖长度（crc16 之前）

/*---- CRC16-CCITT（初值 0xFFFF，多项式 0x1021）----*/
static inline uint16_t lidar_ProtoCrc16(const uint8_t *data, uint32_t len)
{
	uint16_t crc = 0xFFFFu;
	uint32_t i;
	uint8_t  b;

	for (i = 0u; i < len; i++)
	{
		crc ^= (uint16_t)((uint16_t)data[i] << 8);
		for (b = 0u; b < 8u; b++)
		{
			if ((crc & 0x8000u) != 0u)
			{
				crc = (uint16_t)((crc << 1) ^ 0x1021u);
			}
			else
			{
				crc = (uint16_t)(crc << 1);
			}
		}
	}

	return crc;
}

#ifdef __cplusplus
static_assert(sizeof(LidarPosePkt_t) == LIDAR_POSE_PKT_SIZE, "LidarPosePkt_t 必须是 30 字节");
#endif

#endif /* __LIDAR_PROTO_H */
