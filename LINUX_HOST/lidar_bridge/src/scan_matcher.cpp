#include "scan_matcher.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>

namespace {

const float kInf = 1.0e9f;	//距离场自由格初值

float clampYaw(float deg)
{
	while (deg > 180.0f)  { deg -= 360.0f; }
	while (deg < -180.0f) { deg += 360.0f; }
	return deg;
}

/**
 * @brief  读 PGM 头里的下一个整数或单词（跳过 # 注释）
 */
bool pgmNextToken(std::ifstream &f, std::string &out)
{
	char ch;

	out.clear();
	while (f.get(ch))
	{
		if (ch == '#')
		{
			while (f.get(ch) && (ch != '\n')) {}
			continue;
		}
		if ((ch != ' ') && (ch != '\t') && (ch != '\r') && (ch != '\n'))
		{
			out.push_back(ch);
			break;
		}
	}
	if (out.empty())
	{
		return false;
	}

	while (f.get(ch))
	{
		if ((ch == ' ') || (ch == '\t') || (ch == '\r') || (ch == '\n'))
		{
			break;
		}
		if (ch == '#')
		{
			while (f.get(ch) && (ch != '\n')) {}
			break;
		}
		out.push_back(ch);
	}

	return true;
}

} // namespace

float normalizeYawDeg(float deg)
{
	return clampYaw(deg);
}

void toWorldPts(const std::vector<PlanarPoint> &ptsVeh, const Pose2D &pose,
				std::vector<PlanarPoint> &outWorld)
{
	const float rad = pose.yawDeg * 0.01745329252f;
	const float c   = std::cos(rad);
	const float s   = std::sin(rad);

	outWorld.resize(ptsVeh.size());

	for (std::size_t i = 0; i < ptsVeh.size(); i++)
	{
		outWorld[i].x = pose.x + ptsVeh[i].x * c + ptsVeh[i].y * s;
		outWorld[i].y = pose.y + ptsVeh[i].x * s - ptsVeh[i].y * c;
	}
}

/**
 * @brief  建距离场：两遍 Chamfer 距离变换（3-4 邻域近似欧氏）
 */
void DistanceField::buildChamfer(void)
{
	const float d1 = res;
	const float d2 = res * 1.41421356f;
	const int   ww = w;
	const int   hh = h;

	//第一遍：左上 → 右下
	for (int r = 0; r < hh; r++)
	{
		for (int c = 0; c < ww; c++)
		{
			float *p = &dist[(std::size_t)r * (std::size_t)ww + (std::size_t)c];
			float  v = *p;

			if (v <= 0.0f)
			{
				continue;
			}
			if (c > 0)
			{
				v = std::min(v, dist[(std::size_t)r * ww + (c - 1)] + d1);
			}
			if (r > 0)
			{
				v = std::min(v, dist[(std::size_t)(r - 1) * ww + c] + d1);
				if (c > 0)
				{
					v = std::min(v, dist[(std::size_t)(r - 1) * ww + (c - 1)] + d2);
				}
				if (c + 1 < ww)
				{
					v = std::min(v, dist[(std::size_t)(r - 1) * ww + (c + 1)] + d2);
				}
			}
			*p = v;
		}
	}

	//第二遍：右下 → 左上
	for (int r = hh - 1; r >= 0; r--)
	{
		for (int c = ww - 1; c >= 0; c--)
		{
			float *p = &dist[(std::size_t)r * (std::size_t)ww + (std::size_t)c];
			float  v = *p;

			if (v <= 0.0f)
			{
				continue;
			}
			if (c + 1 < ww)
			{
				v = std::min(v, dist[(std::size_t)r * ww + (c + 1)] + d1);
			}
			if (r + 1 < hh)
			{
				v = std::min(v, dist[(std::size_t)(r + 1) * ww + c] + d1);
				if (c + 1 < ww)
				{
					v = std::min(v, dist[(std::size_t)(r + 1) * ww + (c + 1)] + d2);
				}
				if (c > 0)
				{
					v = std::min(v, dist[(std::size_t)(r + 1) * ww + (c - 1)] + d2);
				}
			}
			*p = v;
		}
	}
}

/**
 * @brief  从 PGM 加载先验栅格地图（<128 为占用格）
 * @param  path        PGM 路径（P5 二进制，或 P2 文本）
 * @param  resMm       分辨率 (mm/格)
 * @param  originXmm   图像左下角像素中心场地 X (mm)
 * @param  originYmm   图像左下角像素中心场地 Y (mm)
 */
bool DistanceField::loadPgm(const std::string &path, float resMm, float originXmm, float originYmm)
{
	std::ifstream f(path.c_str(), std::ios::binary);
	std::string   tok;
	int           imgW = 0;
	int           imgH = 0;
	int           maxv = 0;

	if (!f.is_open())
	{
		return false;
	}
	if (!pgmNextToken(f, tok) || (tok != "P5" && tok != "P2"))
	{
		return false;
	}

	bool isAscii = (tok == "P2");

	if (!pgmNextToken(f, tok)) { return false; }
	imgW = std::atoi(tok.c_str());
	if (!pgmNextToken(f, tok)) { return false; }
	imgH = std::atoi(tok.c_str());
	if (!pgmNextToken(f, tok)) { return false; }
	maxv = std::atoi(tok.c_str());

	if ((imgW <= 0) || (imgH <= 0) || (maxv <= 0) || (maxv > 255) ||
		(imgW > 4096) || (imgH > 4096))
	{
		return false;
	}

	const int np = imgW * imgH;
	std::vector<uint8_t> pix((std::size_t)np, 255u);

	if (isAscii)
	{
		for (int i = 0; i < np; i++)
		{
			if (!pgmNextToken(f, tok))
			{
				break;
			}
			pix[(std::size_t)i] = (uint8_t)std::atoi(tok.c_str());
		}
	}
	else
	{
		f.get();	//header 末尾单个空白
		f.read(reinterpret_cast<char *>(pix.data()), np);
	}

	w   = imgW;
	h   = imgH;
	res = resMm;
	ox  = originXmm;
	oy  = originYmm;

	dist.assign((std::size_t)w * (std::size_t)h, kInf);

	for (int r = 0; r < h; r++)
	{
		for (int c = 0; c < w; c++)
		{
			uint8_t v = pix[(std::size_t)r * (std::size_t)w + (std::size_t)c];
			if (v < 128u)
			{
				dist[(std::size_t)r * (std::size_t)w + (std::size_t)c] = 0.0f;
			}
		}
	}

	buildChamfer();
	return true;
}

/**
 * @brief  用点集在本地建距离场（scan-to-scan 兜底）
 * @note   栅格范围 = 点集包围盒外扩 padMm，边长限幅 maxExtentMm
 */
void DistanceField::buildFromPoints(const std::vector<PlanarPoint> &ptsWorld, float resMm,
									float padMm, float maxExtentMm)
{
	if (ptsWorld.empty())
	{
		w = h = 0;
		dist.clear();
		return;
	}

	float minX = ptsWorld[0].x, maxX = ptsWorld[0].x;
	float minY = ptsWorld[0].y, maxY = ptsWorld[0].y;

	for (const PlanarPoint &p : ptsWorld)
	{
		minX = std::min(minX, p.x);
		maxX = std::max(maxX, p.x);
		minY = std::min(minY, p.y);
		maxY = std::max(maxY, p.y);
	}

	if ((maxX - minX) > maxExtentMm)
	{
		float c = 0.5f * (minX + maxX);
		minX = c - 0.5f * maxExtentMm;
		maxX = c + 0.5f * maxExtentMm;
	}
	if ((maxY - minY) > maxExtentMm)
	{
		float c = 0.5f * (minY + maxY);
		minY = c - 0.5f * maxExtentMm;
		maxY = c + 0.5f * maxExtentMm;
	}

	minX -= padMm;
	maxX += padMm;
	minY -= padMm;
	maxY += padMm;

	res = resMm;
	ox  = minX;
	oy  = minY;
	w   = (int)std::ceil((maxX - minX) / resMm) + 1;
	h   = (int)std::ceil((maxY - minY) / resMm) + 1;

	if ((w <= 0) || (h <= 0) || (w > 2048) || (h > 2048))
	{
		w = h = 0;
		dist.clear();
		return;
	}

	dist.assign((std::size_t)w * (std::size_t)h, kInf);

	for (const PlanarPoint &p : ptsWorld)
	{
		int c = (int)std::floor((p.x - ox) / res);
		int r = h - 1 - (int)std::floor((p.y - oy) / res);

		if ((c >= 0) && (c < w) && (r >= 0) && (r < h))
		{
			dist[(std::size_t)r * w + c] = 0.0f;
		}
	}

	buildChamfer();
}

/**
 * @brief  查场地坐标处的距离值(mm)
 * @retval 到最近占用格的距离；越界返回 kInf
 */
float DistanceField::eval(float xMm, float yMm) const
{
	if (!valid())
	{
		return kInf;
	}

	int cc = (int)std::floor((xMm - ox) / res);
	int rr = (int)std::floor((yMm - oy) / res);

	if ((cc < 0) || (cc >= w) || (rr < 0) || (rr >= h))
	{
		return kInf;
	}

	int r = h - 1 - rr;
	return dist[(std::size_t)r * w + cc];
}

/**
 * @brief  2D 相关匹配：粗搜 + 精搜
 * @author camelliahm
 */
MatchResult scanMatch(const DistanceField &field, const std::vector<PlanarPoint> &ptsVeh,
					  const Pose2D &pred, const MatchConfig &cfg)
{
	MatchResult res;
	res.ok      = false;
	res.pose    = pred;
	res.quality = 0u;
	res.points  = (uint16_t)std::min<std::size_t>(ptsVeh.size(), 65535u);
	res.score   = 0.0f;

	if (!field.valid() || (ptsVeh.size() < (std::size_t)cfg.minPoints))
	{
		return res;
	}

	const int n = (int)ptsVeh.size();

	struct Best {
		float x, y, yaw, score;
		int   inliers;
	} best = { pred.x, pred.y, pred.yawDeg, -1.0f, 0 };

	auto evalPose = [&](float px, float py, float pyaw, int *inliers) -> float {
		const float rad = pyaw * 0.01745329252f;
		const float c   = std::cos(rad);
		const float s   = std::sin(rad);
		float score = 0.0f;
		int   inl   = 0;

		for (int i = 0; i < n; i++)
		{
			const float vx = ptsVeh[(std::size_t)i].x;
			const float vy = ptsVeh[(std::size_t)i].y;
			const float wx = px + vx * c + vy * s;
			const float wy = py + vx * s - vy * c;
			const float d  = field.eval(wx, wy);

			if (d <= cfg.inlierMm)
			{
				inl++;
			}
			if (d < cfg.maxDistMm)
			{
				score += 1.0f - (d / cfg.maxDistMm);
			}
		}

		if (inliers != nullptr)
		{
			*inliers = inl;
		}

		return score;
	};

	auto cmpBetter = [](float score, int inl, const Best &b) -> bool {
		if (score > b.score + 1.0e-4f)
		{
			return true;
		}
		if ((std::fabs(score - b.score) <= 1.0e-4f) && (inl > b.inliers))
		{
			return true;
		}
		return false;
	};

	const int nx = (int)std::floor(cfg.searchXyMm / cfg.coarseXyStepMm);
	const int na = (int)std::floor(cfg.searchYawDeg / cfg.coarseYawStepDeg);

	for (int ia = -na; ia <= na; ia++)
	{
		float yaw = pred.yawDeg + (float)ia * cfg.coarseYawStepDeg;

		for (int iy = -nx; iy <= nx; iy++)
		{
			float y = pred.y + (float)iy * cfg.coarseXyStepMm;

			for (int ix = -nx; ix <= nx; ix++)
			{
				float x   = pred.x + (float)ix * cfg.coarseXyStepMm;
				int   inl = 0;
				float sc  = evalPose(x, y, yaw, &inl);

				if (cmpBetter(sc, inl, best))
				{
					best.x = x; best.y = y; best.yaw = yaw; best.score = sc; best.inliers = inl;
				}
			}
		}
	}

	const int fx = (int)std::floor(cfg.coarseXyStepMm / cfg.fineXyStepMm);
	const int fa = (int)std::floor(cfg.coarseYawStepDeg / cfg.fineYawStepDeg);
	const float cx = best.x;
	const float cy = best.y;
	const float cyaw = best.yaw;

	for (int ia = -fa; ia <= fa; ia++)
	{
		float yaw = cyaw + (float)ia * cfg.fineYawStepDeg;

		for (int iy = -fx; iy <= fx; iy++)
		{
			float y = cy + (float)iy * cfg.fineXyStepMm;

			for (int ix = -fx; ix <= fx; ix++)
			{
				float x   = cx + (float)ix * cfg.fineXyStepMm;
				int   inl = 0;
				float sc  = evalPose(x, y, yaw, &inl);

				if (cmpBetter(sc, inl, best))
				{
					best.x = x; best.y = y; best.yaw = yaw; best.score = sc; best.inliers = inl;
				}
			}
		}
	}

	res.pose.x      = best.x;
	res.pose.y      = best.y;
	res.pose.yawDeg = normalizeYawDeg(best.yaw);
	res.score       = best.score;
	res.quality     = (uint16_t)((1000 * best.inliers) / n);
	res.ok          = ((n >= (int)cfg.minPoints) && (res.quality >= cfg.minQuality)) ? true : false;

	return res;
}
