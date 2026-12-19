#ifndef SCAN_MATCHER_H
#define SCAN_MATCHER_H

#include <cstdint>
#include <string>
#include <vector>

#include "extrinsic.h"

/* 2D 相关匹配（距离场 + 粗搜/精搜）
 * 输入：车体系平面点（x 前、y 右，mm）、预测位姿、距离场
 * 输出：匹配位姿 + 质量（内点占比 0~1000）
 * 坐标系：场地原点左下角，+X 右，+Y 上，yaw 度，+X=0，逆时针为正
 * 不依赖 ROS 与第三方库，可单独编译测试 */

struct Pose2D {
	float x;		//车体基准点场地 X (mm)
	float y;		//车体基准点场地 Y (mm)
	float yawDeg;	//车头世界航向(度)
};

struct MatchConfig {
	float    searchXyMm       = 150.0f;	//粗搜平移半径(mm)
	float    searchYawDeg     = 8.0f;	//粗搜航向半径(度)
	float    coarseXyStepMm   = 50.0f;	//粗搜平移步长(mm)
	float    coarseYawStepDeg = 2.0f;	//粗搜航向步长(度)
	float    fineXyStepMm     = 10.0f;	//精搜平移步长(mm)
	float    fineYawStepDeg   = 0.5f;	//精搜航向步长(度)
	float    inlierMm         = 100.0f;	//内点距离门限(mm)
	float    maxDistMm        = 500.0f;	//距离场计分上限(mm)，超过不计分
	uint16_t minPoints        = 30u;	//参与匹配的最少点数
	uint16_t minQuality       = 250u;	//最小合格质量（内点千分比）
};

struct MatchResult {
	bool     ok;		//1 = 匹配合格（点数与质量均过门限）
	Pose2D   pose;		//匹配位姿（ok = 0 时仍为搜索最优值）
	uint16_t quality;	//内点占比 0~1000
	uint16_t points;	//参与匹配点数
	float    score;		//加权得分（仅供调试）
};

/**
 * @brief  2D 距离场栅格：存每格到最近占用格的距离(mm)
 * @note   两种来源：PGM 先验地图（loadPgm）或点集本地建场（buildFromPoints）
 * @author camelliahm
 */
class DistanceField {
public:
	bool  loadPgm(const std::string &path, float resMm, float originXmm, float originYmm);
	void  buildFromPoints(const std::vector<PlanarPoint> &ptsWorld, float resMm,
						  float padMm, float maxExtentMm);
	float eval(float xMm, float yMm) const;
	bool  valid() const { return (!dist.empty()) && (w > 0) && (h > 0); }
	int   width() const { return w; }
	int   height() const { return h; }
	float resolution() const { return res; }

private:
	void buildChamfer();
	std::vector<float> dist;	//距离值 (mm)，kInf = 无占用
	int   w = 0;				//栅格宽（列）
	int   h = 0;				//栅格高（行）
	float res = 25.0f;			//分辨率 (mm/格)
	float ox = 0.0f;			//左下角格中心场地 X (mm)
	float oy = 0.0f;			//左下角格中心场地 Y (mm)
};

float normalizeYawDeg(float deg);

void toWorldPts(const std::vector<PlanarPoint> &ptsVeh, const Pose2D &pose,
				std::vector<PlanarPoint> &outWorld);

MatchResult scanMatch(const DistanceField &field, const std::vector<PlanarPoint> &ptsVeh,
					  const Pose2D &pred, const MatchConfig &cfg);

#endif /* SCAN_MATCHER_H */
