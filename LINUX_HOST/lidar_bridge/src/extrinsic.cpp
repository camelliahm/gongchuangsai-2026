#include "extrinsic.h"
#include "scan_matcher.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace {

const float kDeg2Rad = 0.01745329252f;	//度 → 弧度
const float kRad2Deg = 57.29577951f;	//弧度 → 度

uint32_t lcgNext(uint32_t &st)
{
	st = st * 1664525u + 1013904223u;
	return st;
}

/**
 * @brief  3x3 线性方程组求解（Cramer 法则）
 * @retval 1 = 成功；0 = 退化
 */
bool solve3x3(const double m[3][3], const double rhs[3], double out[3])
{
	double det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
			   - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
			   + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);

	if (std::fabs(det) < 1.0e-9)
	{
		return false;
	}

	for (int col = 0; col < 3; col++)
	{
		double mm[3][3];
		for (int r = 0; r < 3; r++)
		{
			for (int c = 0; c < 3; c++)
			{
				mm[r][c] = (c == col) ? rhs[r] : m[r][c];
			}
		}
		double d = mm[0][0] * (mm[1][1] * mm[2][2] - mm[1][2] * mm[2][1])
				 - mm[0][1] * (mm[1][0] * mm[2][2] - mm[1][2] * mm[2][0])
				 + mm[0][2] * (mm[1][0] * mm[2][1] - mm[1][1] * mm[2][0]);
		out[col] = d / det;
	}

	return true;
}

/**
 * @brief  由三点求平面 z = a x + b y + c
 */
bool planeFrom3(const Vec3f &p1, const Vec3f &p2, const Vec3f &p3, float &a, float &b, float &c)
{
	double x1 = p1.x, y1 = p1.y, z1 = p1.z;
	double x2 = p2.x, y2 = p2.y, z2 = p2.z;
	double x3 = p3.x, y3 = p3.y, z3 = p3.z;

	double m[3][3] = {
		{ x1, y1, 1.0 },
		{ x2, y2, 1.0 },
		{ x3, y3, 1.0 }
	};
	double rhs[3] = { z1, z2, z3 };
	double out[3];

	if (!solve3x3(m, rhs, out))
	{
		return false;
	}

	a = (float)out[0];
	b = (float)out[1];
	c = (float)out[2];
	return true;
}

/**
 * @brief  对点集做最小二乘平面拟合 z = a x + b y + c
 */
bool planeLeastSquares(const std::vector<Vec3f> &pts, const std::vector<uint8_t> &use,
					   float &a, float &b, float &c)
{
	double n = 0.0, sx = 0.0, sy = 0.0, sz = 0.0;
	double sxx = 0.0, sxy = 0.0, syy = 0.0, sxz = 0.0, syz = 0.0;

	for (std::size_t i = 0; i < pts.size(); i++)
	{
		if (use[i] == 0u)
		{
			continue;
		}
		double x = pts[i].x, y = pts[i].y, z = pts[i].z;
		n += 1.0;
		sx += x; sy += y; sz += z;
		sxx += x * x; sxy += x * y; syy += y * y;
		sxz += x * z; syz += y * z;
	}

	if (n < 3.0)
	{
		return false;
	}

	double m[3][3] = {
		{ sxx, sxy, sx },
		{ sxy, syy, sy },
		{ sx,  sy,  n  }
	};
	double rhs[3] = { sxz, syz, sz };
	double out[3];

	if (!solve3x3(m, rhs, out))
	{
		return false;
	}

	a = (float)out[0];
	b = (float)out[1];
	c = (float)out[2];
	return true;
}

/**
 * @brief  计算某个 yaw 候选下，车体系平面点转到世界后 X/Y 坐标的轴对齐集中度
 */
double yawAxisScore(const std::vector<PlanarPoint> &pts, float vehHeadingDeg, float yawDeg,
					std::vector<long long> &kx, std::vector<long long> &ky)
{
	const float  theta = (vehHeadingDeg + yawDeg) * kDeg2Rad;
	const float  c     = std::cos(theta);
	const float  s     = std::sin(theta);
	const double bin   = 5.0;	//桶宽 (mm)

	kx.clear();
	ky.clear();
	kx.reserve(pts.size());
	ky.reserve(pts.size());

	for (const PlanarPoint &p : pts)
	{
		float wx = p.x * c + p.y * s;
		float wy = p.x * s - p.y * c;
		kx.push_back((long long)std::llround((double)wx / bin));
		ky.push_back((long long)std::llround((double)wy / bin));
	}

	double score = 0.0;

	for (int axis = 0; axis < 2; axis++)
	{
		std::vector<long long> &v = (axis == 0) ? kx : ky;
		std::sort(v.begin(), v.end());
		std::size_t i = 0;
		while (i < v.size())
		{
			std::size_t j = i + 1;
			while ((j < v.size()) && (v[j] == v[i]))
			{
				j++;
			}
			double cnt = (double)(j - i);
			score += cnt * cnt;
			i = j;
		}
	}

	return score;
}

/**
 * @brief  车体系平面点施外参 yaw + 车体航向，转到世界（原点平移取 0）
 */
std::vector<PlanarPoint> toWorldBase(const std::vector<PlanarPoint> &pts, float yawDeg, float headingDeg)
{
	std::vector<PlanarPoint> out;
	out.reserve(pts.size());

	const float theta = headingDeg * kDeg2Rad;
	const float c     = std::cos(theta);
	const float s     = std::sin(theta);

	for (const PlanarPoint &p : pts)
	{
		const PlanarPoint q = rotatePlanarYaw(p, yawDeg);
		PlanarPoint w;
		w.x = q.x * c + q.y * s;
		w.y = q.x * s - q.y * c;
		out.push_back(w);
	}

	return out;
}

PlanarPoint headingShift(const PlanarPoint &t, float headingDeg)
{
	const float theta = headingDeg * kDeg2Rad;
	const float c     = std::cos(theta);
	const float s     = std::sin(theta);
	PlanarPoint out;
	out.x = t.x * c + t.y * s;
	out.y = t.x * s - t.y * c;
	return out;
}

} // namespace

/**
 * @brief  雷达系点 → 车体系点：P_veh = Rz(yaw)·Ry(pitch)·Rx(roll)·P + (dx, −dy, dz)
 */
Vec3f lidarToVehicle(const LidarExtrinsic &e, float lxMm, float lyMm, float lzMm)
{
	const float cr = std::cos(e.rollDeg * kDeg2Rad);
	const float sr = std::sin(e.rollDeg * kDeg2Rad);
	const float cp = std::cos(e.pitchDeg * kDeg2Rad);
	const float sp = std::sin(e.pitchDeg * kDeg2Rad);
	const float cy = std::cos(e.yawDeg * kDeg2Rad);
	const float sy = std::sin(e.yawDeg * kDeg2Rad);

	//Rx(roll)：绕 x 前轴
	const float x1 = lxMm;
	const float y1 = lyMm * cr - lzMm * sr;
	const float z1 = lyMm * sr + lzMm * cr;

	//Ry(pitch)：绕 y 左轴
	const float x2 = x1 * cp + z1 * sp;
	const float y2 = y1;
	const float z2 = -x1 * sp + z1 * cp;

	//Rz(yaw)：绕 z 上轴
	const float x3 = x2 * cy - y2 * sy;
	const float y3 = x2 * sy + y2 * cy;
	const float z3 = z2;

	Vec3f v;
	v.x = x3 + e.dxMm;
	v.y = y3 - e.dyMm;
	v.z = z3 + e.dzMm;
	return v;
}

PlanarPoint vehToPlanar(const Vec3f &v)
{
	PlanarPoint p;
	p.x = v.x;
	p.y = -v.y;
	return p;
}

PlanarPoint rotatePlanarYaw(const PlanarPoint &p, float yawDeg)
{
	const float c = std::cos(yawDeg * kDeg2Rad);
	const float s = std::sin(yawDeg * kDeg2Rad);
	PlanarPoint q;
	q.x = p.x * c + p.y * s;
	q.y = -p.x * s + p.y * c;
	return q;
}

/**
 * @brief  静止地面点云拟合地平面，推算 roll / pitch / dz
 * @note   RANSAC 找占优平面（z = a x + b y + c，需近似水平且在雷达下方），
 *         再用内点做两次最小二乘细化；最后把法向转成车体系竖直方向反解姿态
 */
GroundFit fitGroundExtrinsic(const std::vector<Vec3f> &ptsLidarMm,
							 float inlierMm,
							 int iters)
{
	GroundFit res;
	res.ok = false;
	res.rollDeg = 0.0f;
	res.pitchDeg = 0.0f;
	res.dzMm = 0.0f;
	res.residualMm = 0.0f;
	res.inliers = 0u;

	const std::size_t n = ptsLidarMm.size();
	if (n < 12u)
	{
		return res;
	}

	uint32_t seed = 0x1234567u;
	float    bestA = 0.0f, bestB = 0.0f, bestC = 0.0f;
	std::size_t bestInl = 0u;

	for (int it = 0; it < iters; it++)
	{
		const std::size_t i1 = (std::size_t)(lcgNext(seed) % (uint32_t)n);
		const std::size_t i2 = (std::size_t)(lcgNext(seed) % (uint32_t)n);
		const std::size_t i3 = (std::size_t)(lcgNext(seed) % (uint32_t)n);

		if ((i1 == i2) || (i1 == i3) || (i2 == i3))
		{
			continue;
		}

		float a = 0.0f, b = 0.0f, c = 0.0f;
		if (!planeFrom3(ptsLidarMm[i1], ptsLidarMm[i2], ptsLidarMm[i3], a, b, c))
		{
			continue;
		}

		//地面应近似水平（|a|,|b| 小）且在雷达下方（c < 0）
		if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c))
		{
			continue;
		}
		if ((std::fabs(a) > 0.5f) || (std::fabs(b) > 0.5f) || (c >= 0.0f) || (c < -5000.0f))
		{
			continue;
		}

		std::size_t cnt = 0u;
		for (std::size_t i = 0; i < n; i++)
		{
			const float dz = ptsLidarMm[i].z - (a * ptsLidarMm[i].x + b * ptsLidarMm[i].y + c);
			if (std::fabs(dz) <= inlierMm)
			{
				cnt++;
			}
		}

		if (cnt > bestInl)
		{
			bestInl = cnt;
			bestA = a;
			bestB = b;
			bestC = c;
		}
	}

	if (bestInl < 12u)
	{
		return res;
	}

	//以内点做两次最小二乘细化
	float a = bestA, b = bestB, c = bestC;
	std::vector<uint8_t> use(n, 0u);
	std::size_t inl = bestInl;

	for (int iter = 0; iter < 2; iter++)
	{
		for (std::size_t i = 0; i < n; i++)
		{
			const float dz = ptsLidarMm[i].z - (a * ptsLidarMm[i].x + b * ptsLidarMm[i].y + c);
			use[i] = (std::fabs(dz) <= inlierMm) ? 1u : 0u;
		}
		if (!planeLeastSquares(ptsLidarMm, use, a, b, c))
		{
			return res;
		}
	}

	double sum2 = 0.0;
	inl = 0u;
	for (std::size_t i = 0; i < n; i++)
	{
		const float dz = ptsLidarMm[i].z - (a * ptsLidarMm[i].x + b * ptsLidarMm[i].y + c);
		if (std::fabs(dz) <= inlierMm)
		{
			inl++;
			sum2 += (double)dz * (double)dz;
		}
	}

	if ((inl < 30u) || ((inl * 2u) < n))
	{
		return res;
	}

	//平面法向（指向雷达上方）
	const float len = std::sqrt(a * a + b * b + 1.0f);
	const float nx  = -a / len;
	const float ny  = -b / len;
	const float nz  = 1.0f / len;

	//R = Ry(pitch)·Rx(roll) 把法向转到车体系 +z：先解 roll，再解 pitch
	const float rho   = std::sqrt(ny * ny + nz * nz);

	res.rollDeg    = std::atan2(ny, nz) * kRad2Deg;
	res.pitchDeg   = std::atan2(-nx, rho) * kRad2Deg;
	res.dzMm       = -c / len;
	res.residualMm = (float)std::sqrt(sum2 / (double)inl);
	res.inliers    = (uint32_t)inl;
	res.ok         = true;
	return res;
}

/**
 * @brief  用场地墙线方向校核水平安装偏角 yaw
 * @note   场地墙线与世界 X/Y 轴平行；在假定车体航向下遍历 yaw，
 *         使点云在 X、Y 轴上的坐标投影最集中（20 mm 桶计数平方和最大）
 */
YawFit fitYawByWalls(const std::vector<PlanarPoint> &ptsVehiclePlanar,
					 float vehHeadingDeg)
{
	YawFit res;
	res.ok = false;
	res.yawDeg = 0.0f;
	res.score = 0.0f;

	if (ptsVehiclePlanar.size() < 12u)
	{
		return res;
	}

	std::vector<long long> kx;
	std::vector<long long> ky;
	float bestDeg = 0.0f;
	double bestSc = -1.0;

	for (int i = -75; i <= 75; i++)
	{
		const float deg = (float)i * 0.2f;
		double sc = yawAxisScore(ptsVehiclePlanar, vehHeadingDeg, deg, kx, ky);
		if (sc > bestSc)
		{
			bestSc = sc;
			bestDeg = deg;
		}
	}

	const float coarseBest = bestDeg;
	for (int i = -10; i <= 10; i++)
	{
		const float deg = coarseBest + (float)i * 0.02f;
		double sc = yawAxisScore(ptsVehiclePlanar, vehHeadingDeg, deg, kx, ky);
		if (sc > bestSc)
		{
			bestSc = sc;
			bestDeg = deg;
		}
	}

	res.ok = true;
	res.yawDeg = bestDeg;
	res.score = (float)bestSc;
	return res;
}

/**
 * @brief  双朝向（原地转 90°）扫描重合，求外参 dx / dy
 * @note   两个朝向车体基准点位置相同；同一世界点在两帧里的视差只由
 *         平移外参折算（dx, dy）引起，搜索使两片点云最近邻距离最小的 (dx, dy)
 */
DualFit fitTranslationByDual(const std::vector<PlanarPoint> &ptsPlanarA, float headingADeg,
							 const std::vector<PlanarPoint> &ptsPlanarB, float headingBDeg,
							 float yawDeg,
							 float searchMm,
							 float stepCoarseMm,
							 float stepFineMm)
{
	DualFit res;
	res.ok = false;
	res.dxMm = 0.0f;
	res.dyMm = 0.0f;
	res.score = 0.0f;

	if ((ptsPlanarA.size() < 10u) || (ptsPlanarB.size() < 10u) ||
		(stepCoarseMm <= 0.0f) || (stepFineMm <= 0.0f))
	{
		return res;
	}

	//两帧先按 yaw 外参 + 各自航向转到世界（平移 t 先取 0）
	const std::vector<PlanarPoint> a0 = toWorldBase(ptsPlanarA, yawDeg, headingADeg);
	const std::vector<PlanarPoint> b0 = toWorldBase(ptsPlanarB, yawDeg, headingBDeg);

	DistanceField field;
	field.buildFromPoints(a0, 15.0f, 300.0f, 6000.0f);
	if (!field.valid())
	{
		return res;
	}

	const double maxDist = 300.0;	//计分距离上限 (mm)

	auto evalShift = [&](const PlanarPoint &t, float *scoreOut, int *inlierOut) -> bool {
		//候选平移 t 对 A/B 在世界的位移不同：δ = worldOf(t,B) − worldOf(t,A)
		const PlanarPoint sa = headingShift(t, headingADeg);
		const PlanarPoint sb = headingShift(t, headingBDeg);
		const float dx = sb.x - sa.x;
		const float dy = sb.y - sa.y;
		double sc = 0.0;
		int    inl = 0;

		for (const PlanarPoint &p : b0)
		{
			const float d = field.eval(p.x + dx, p.y + dy);
			if (d <= (float)maxDist)
			{
				sc += 1.0 - (double)d / maxDist;
			}
			if (d <= 100.0f)
			{
				inl++;
			}
		}

		if (scoreOut != nullptr)  { *scoreOut = (float)sc; }
		if (inlierOut != nullptr) { *inlierOut = inl; }
		return true;
	};

	double bestSc = -1.0;
	PlanarPoint bestT = { 0.0f, 0.0f };

	const int nCoarse = (int)std::floor(searchMm / stepCoarseMm);
	for (int iy = -nCoarse; iy <= nCoarse; iy++)
	{
		for (int ix = -nCoarse; ix <= nCoarse; ix++)
		{
			PlanarPoint t;
			t.x = (float)ix * stepCoarseMm;
			t.y = (float)iy * stepCoarseMm;
			float sc = 0.0f;
			evalShift(t, &sc, nullptr);
			if ((double)sc > bestSc)
			{
				bestSc = (double)sc;
				bestT = t;
			}
		}
	}

	const int nFine = (int)std::floor(stepCoarseMm / stepFineMm);
	const float baseX = bestT.x;
	const float baseY = bestT.y;
	for (int iy = -nFine; iy <= nFine; iy++)
	{
		for (int ix = -nFine; ix <= nFine; ix++)
		{
			PlanarPoint t;
			t.x = baseX + (float)ix * stepFineMm;
			t.y = baseY + (float)iy * stepFineMm;
			float sc = 0.0f;
			evalShift(t, &sc, nullptr);
			if ((double)sc > bestSc)
			{
				bestSc = (double)sc;
				bestT = t;
			}
		}
	}

	res.ok = true;
	res.dxMm = bestT.x;
	res.dyMm = bestT.y;
	res.score = (float)bestSc;
	return res;
}
