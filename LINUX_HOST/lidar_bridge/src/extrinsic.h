#ifndef LIDAR_EXTRINSIC_H
#define LIDAR_EXTRINSIC_H

#include <cstdint>
#include <vector>

/* 雷达 3D 外参与标定数学（桥接节点与标定节点共用）
 *
 * 坐标系约定
 *   雷达系 L（Livox MID-360）：x 前、y 左、z 上，右手系，单位 m（本文件接口统一用 mm）
 *   车体系 V：x 前、y 左、z 上，右手系，原点 = 车体旋转中心在地面的投影，单位 mm
 *   平面 2D（nav / 匹配）：x 前、y 右（= −V.y），航向逆时针为正
 *     车体平面点 (x,y) → 世界：wx = px + x·cosθ + y·sinθ
 *                              wy = py + x·sinθ − y·cosθ
 *
 * 外参语义
 *   P_veh = Rz(yaw)·Ry(pitch)·Rx(roll)·P_lidar + (dx, −dy, dz)
 *   dx：雷达原点相对车体基准点前向偏移 (mm)
 *   dy：右向偏移 (mm)
 *   dz：离地高度 (mm)（雷达测量原点相对场地地面）
 *   roll/pitch/yaw：安装姿态角（度），绕各自轴右手为正；yaw 是水平安装偏角 */

struct Vec3f {
	float x;
	float y;
	float z;
};

struct PlanarPoint {
	float x;	//车体系前向 (mm)
	float y;	//车体系右向 (mm)
};

struct LidarExtrinsic {
	float dxMm;
	float dyMm;
	float dzMm;
	float rollDeg;
	float pitchDeg;
	float yawDeg;
};

Vec3f lidarToVehicle(const LidarExtrinsic &e, float lxMm, float lyMm, float lzMm);

PlanarPoint vehToPlanar(const Vec3f &v);

PlanarPoint rotatePlanarYaw(const PlanarPoint &p, float yawDeg);

/*---- 标定结果 ----*/

struct GroundFit {
	bool     ok;			//1 = 拟合成功（地面占优且近似水平）
	float    rollDeg;		//推算的 roll（度）
	float    pitchDeg;		//推算的 pitch（度）
	float    dzMm;			//雷达离地高度 (mm)
	float    residualMm;	//内点 RMS 残差 (mm)
	uint32_t inliers;		//内点数
};

struct YawFit {
	bool  ok;		//1 = 成功
	float yawDeg;	//外参 yaw（度）
	float score;	//墙线轴对齐得分（仅供对比）
};

struct DualFit {
	bool  ok;		//1 = 成功
	float dxMm;		//外参 dx（度→留 mm）
	float dyMm;		//外参 dy
	float score;	//重合得分（仅供对比）
};

/**
 * @brief  静止点云拟合地平面，求 roll / pitch / dz
 * @param  ptsLidarMm 雷达系点集 (mm)
 * @param  inlierMm   平面内点距离门限 (mm)
 * @param  iters      RANSAC 迭代次数
 */
GroundFit fitGroundExtrinsic(const std::vector<Vec3f> &ptsLidarMm,
							 float inlierMm = 25.0f,
							 int iters = 400);

/**
 * @brief  用场地墙线方向校核水平安装偏角 yaw
 * @param  ptsVehiclePlanar 已做 roll/pitch/dz 变换后的车体系平面点（尚未施加 yaw）
 * @param  vehHeadingDeg    当前车体世界航向（度，如 180）
 * @note   场地墙线与世界 X/Y 轴平行，旋转扫描使点云在 X/Y 轴上的投影最集中
 */
YawFit fitYawByWalls(const std::vector<PlanarPoint> &ptsVehiclePlanar,
					 float vehHeadingDeg);

/**
 * @brief  双朝向（原地转 90°）扫描重合，求外参 dx / dy
 * @param  ptsPlanarA/B 两个朝向的车体系平面点（已做 roll/pitch/dz，尚未施加 yaw/dx/dy）
 * @param  headingADeg/B 两个朝向的车体世界航向（如 180 / 270）
 * @param  yawDeg        已标定的外参 yaw
 * @param  searchMm      搜索半径 (mm)
 */
DualFit fitTranslationByDual(const std::vector<PlanarPoint> &ptsPlanarA, float headingADeg,
							 const std::vector<PlanarPoint> &ptsPlanarB, float headingBDeg,
							 float yawDeg,
							 float searchMm = 250.0f,
							 float stepCoarseMm = 25.0f,
							 float stepFineMm = 5.0f);

#endif /* LIDAR_EXTRINSIC_H */
