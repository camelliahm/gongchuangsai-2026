#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "extrinsic.h"
#include "scan_matcher.h"

/* 雷达 3D 外参标定节点（离线/静止标定用）
 * mode=ground : 静止地面点云 RANSAC 拟合地平面 → roll / pitch / dz
 * mode=yaw    : 已知车体世界航向，场地墙线轴对齐 → extr_yaw_deg
 * mode=dual   : 两朝向（原地转 90°）扫描重合 → extr_dx_mm / extr_dy_mm
 * 使用：先 ground 填 roll/pitch/dz，再 yaw 填 yaw，再 dual 填 dx/dy */

namespace {

const float kDeg2Rad = 0.01745329252f;	//度 → 弧度

float readF32(const uint8_t *base, int offset)
{
	float v = 0.0f;
	std::memcpy(&v, base + offset, sizeof(float));
	return v;
}

} // namespace

/**
 * @brief  外参标定节点
 * @author camelliahm
 */
class LidarExtrinsicCalib : public rclcpp::Node {
public:
	LidarExtrinsicCalib() : rclcpp::Node("lidar_extrinsic_calib")
	{
		topic_ = declare_parameter<std::string>("topic", "/livox/lidar");
		mode_  = declare_parameter<std::string>("mode", "ground");
		frames_ = declare_parameter<int>("frames", 8);

		extr_.dxMm     = (float)declare_parameter<double>("extr_dx_mm", 0.0);
		extr_.dyMm     = (float)declare_parameter<double>("extr_dy_mm", 0.0);
		extr_.dzMm     = (float)declare_parameter<double>("extr_dz_mm", 0.0);
		extr_.rollDeg  = (float)declare_parameter<double>("extr_roll_deg", 0.0);
		extr_.pitchDeg = (float)declare_parameter<double>("extr_pitch_deg", 0.0);
		extr_.yawDeg   = (float)declare_parameter<double>("extr_yaw_deg", 0.0);

		//地面模式候选点筛选
		inlierMm_          = (float)declare_parameter<double>("inlier_mm", 25.0);
		groundRangeMinMm_  = (float)declare_parameter<double>("ground_range_min_mm", 400.0);
		groundRangeMaxMm_  = (float)declare_parameter<double>("ground_range_max_mm", 4000.0);
		groundZMaxMm_      = (float)declare_parameter<double>("ground_z_max_mm", 100.0);

		//yaw / dual 模式切片与采样
		vehHeadingDeg_ = (float)declare_parameter<double>("veh_heading_deg", 180.0);
		headingADeg_   = (float)declare_parameter<double>("heading_a_deg", 180.0);
		headingBDeg_   = (float)declare_parameter<double>("heading_b_deg", 270.0);
		zMinMm_        = (float)declare_parameter<double>("z_min_mm", 150.0);
		zMaxMm_        = (float)declare_parameter<double>("z_max_mm", 800.0);
		rangeMinMm_    = (float)declare_parameter<double>("range_min_mm", 300.0);
		rangeMaxMm_    = (float)declare_parameter<double>("range_max_mm", 5000.0);
		maxPoints_     = declare_parameter<int>("max_points", 400);

		rclcpp::QoS qos = rclcpp::SensorDataQoS();
		sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
			topic_, qos, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { onCloud(msg); });

		RCLCPP_INFO(get_logger(), "标定节点：topic=%s mode=%s frames=%d",
					topic_.c_str(), mode_.c_str(), frames_);
	}

	/**
	 * @brief  采若干帧（阻塞直到帧数足够或超时）
	 * @param  exec  执行器（主循环里 spin_some）
	 * @param  want  目标帧数
	 * @param  sec   超时秒数
	 * @retval 1 = 达到目标帧数；0 = 超时
	 */
	bool collect(rclcpp::executors::SingleThreadedExecutor &exec, int want, int sec)
	{
		const auto t0 = std::chrono::steady_clock::now();

		while (captured_ < want)
		{
			exec.spin_some();
			std::this_thread::sleep_for(std::chrono::milliseconds(5));
			auto now = std::chrono::steady_clock::now();
			if (std::chrono::duration_cast<std::chrono::seconds>(now - t0).count() >= sec)
			{
				return false;
			}
		}

		return true;
	}

	std::vector<Vec3f>    groundPts_;		//ground 模式累积点（雷达系 mm）
	std::vector<PlanarPoint> planarPts_;	//yaw / dual 模式累积平面点（车体系，已做 roll/pitch/dz）
	int                   captured_ = 0;	//已接收的合格帧数
	bool                  capturing_ = false;	//1 = 正在采集
	bool                  collectGround_ = false;	//1 = 按地面候选筛选
	bool                  collectPlanar_ = false;	//1 = 按车体系切片筛选

private:
	/**
	 * @brief  点云回调：按模式预筛点
	 */
	void onCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
	{
		if (!capturing_)
		{
			return;
		}

		int offsetX = -1, offsetY = -1, offsetZ = -1;

		for (const sensor_msgs::msg::PointField &f : msg->fields)
		{
			if ((f.datatype != sensor_msgs::msg::PointField::FLOAT32) || (f.count != 1u))
			{
				continue;
			}
			if (f.name == "x")      { offsetX = (int)f.offset; }
			else if (f.name == "y") { offsetY = (int)f.offset; }
			else if (f.name == "z") { offsetZ = (int)f.offset; }
		}

		if ((offsetX < 0) || (offsetY < 0) || (offsetZ < 0) ||
			(msg->point_step < (uint32_t)(std::max(offsetX, std::max(offsetY, offsetZ)) + 4)))
		{
			return;
		}

		const int      npts = (int)(msg->width * msg->height);
		const uint8_t *data = msg->data.data();

		if (collectGround_)
		{
			for (int i = 0; i < npts; i++)
			{
				const uint8_t *p  = data + (std::size_t)i * msg->point_step;
				const float    xl = readF32(p, offsetX) * 1000.0f;
				const float    yl = readF32(p, offsetY) * 1000.0f;
				const float    zl = readF32(p, offsetZ) * 1000.0f;

				if (!std::isfinite(xl) || !std::isfinite(yl) || !std::isfinite(zl))
				{
					continue;
				}

				const float r = std::sqrt(xl * xl + yl * yl);
				if ((r < groundRangeMinMm_) || (r > groundRangeMaxMm_) || (zl > groundZMaxMm_))
				{
					continue;
				}

				Vec3f v;
				v.x = xl; v.y = yl; v.z = zl;
				groundPts_.push_back(v);
			}
		}
		else if (collectPlanar_)
		{
			//roll/pitch/dz 先转车体系；dx/dy/yaw 留作待标定量（置 0）
			LidarExtrinsic e = extr_;
			e.dxMm   = 0.0f;
			e.dyMm   = 0.0f;
			e.yawDeg = 0.0f;

			const int bins = (maxPoints_ > 8) ? maxPoints_ : 8;
			std::vector<float>       bestDist((std::size_t)bins, 1.0e9f);
			std::vector<PlanarPoint> bestPt((std::size_t)bins);

			for (int i = 0; i < npts; i++)
			{
				const uint8_t *p  = data + (std::size_t)i * msg->point_step;
				const float    xl = readF32(p, offsetX);
				const float    yl = readF32(p, offsetY);
				const float    zl = readF32(p, offsetZ);

				if (!std::isfinite(xl) || !std::isfinite(yl) || !std::isfinite(zl))
				{
					continue;
				}

				const Vec3f v = lidarToVehicle(e, xl * 1000.0f, yl * 1000.0f, zl * 1000.0f);

				if ((v.z < zMinMm_) || (v.z > zMaxMm_))
				{
					continue;
				}

				const PlanarPoint q = vehToPlanar(v);
				const float       r = std::sqrt(q.x * q.x + q.y * q.y);
				if ((r < rangeMinMm_) || (r > rangeMaxMm_))
				{
					continue;
				}

				const float ang = std::atan2(q.y, q.x);
				int         b   = (int)std::floor((ang + 3.14159265358979f) / 6.28318530717959f * (float)bins);
				if (b < 0)       { b = 0; }
				if (b >= bins)   { b = bins - 1; }

				const float d2 = q.x * q.x + q.y * q.y;
				if (d2 < bestDist[(std::size_t)b])
				{
					bestDist[(std::size_t)b] = d2;
					bestPt[(std::size_t)b]   = q;
				}
			}

			for (int b = 0; b < bins; b++)
			{
				if (bestDist[(std::size_t)b] < 1.0e8f)
				{
					planarPts_.push_back(bestPt[(std::size_t)b]);
				}
			}
		}

		captured_++;
	}

public:
	std::string getMode() const { return mode_; }
	int         getFrames() const { return frames_; }
	const LidarExtrinsic &getExtr() const { return extr_; }
	float getVehHeadingDeg() const { return vehHeadingDeg_; }
	float getHeadingADeg() const { return headingADeg_; }
	float getHeadingBDeg() const { return headingBDeg_; }
	float getInlierMm() const { return inlierMm_; }

	void beginCaptureGround(void)
	{
		groundPts_.clear();
		planarPts_.clear();
		captured_ = 0;
		collectGround_ = true;
		collectPlanar_ = false;
		capturing_ = true;
	}

	void beginCapturePlanar(void)
	{
		groundPts_.clear();
		planarPts_.clear();
		captured_ = 0;
		collectGround_ = false;
		collectPlanar_ = true;
		capturing_ = true;
	}

	void stopCapture(void)
	{
		capturing_ = false;
	}

private:
	std::string topic_;
	std::string mode_;
	int         frames_;
	LidarExtrinsic extr_ = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };

	float inlierMm_         = 25.0f;
	float groundRangeMinMm_ = 400.0f;
	float groundRangeMaxMm_ = 4000.0f;
	float groundZMaxMm_     = 100.0f;

	float vehHeadingDeg_ = 180.0f;
	float headingADeg_   = 180.0f;
	float headingBDeg_   = 270.0f;
	float zMinMm_        = 150.0f;
	float zMaxMm_        = 800.0f;
	float rangeMinMm_    = 300.0f;
	float rangeMaxMm_    = 5000.0f;
	int   maxPoints_     = 400;

	rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<LidarExtrinsicCalib>();
	rclcpp::executors::SingleThreadedExecutor exec;
	exec.add_node(node);

	const std::string mode = node->getMode();
	const int frames = node->getFrames();

	if (mode == "ground")
	{
		std::cout << "== ground 模式：请保持静止,开始采集 " << frames << " 帧 ==" << std::endl;
		node->beginCaptureGround();
		if (!node->collect(exec, frames, 10))
		{
			std::cerr << "采集超时（未收到足够点云帧）" << std::endl;
			node->stopCapture();
			rclcpp::shutdown();
			return 1;
		}
		node->stopCapture();

		const GroundFit gf = fitGroundExtrinsic(node->groundPts_, node->getInlierMm());
		if (!gf.ok)
		{
			std::cerr << "地面拟合失败（点太少或地面不占优）" << std::endl;
			rclcpp::shutdown();
			return 1;
		}

		std::cout << "== 地面拟合结果 ==" << std::endl;
		std::cout << "extr_roll_deg: " << gf.rollDeg << std::endl;
		std::cout << "extr_pitch_deg: " << gf.pitchDeg << std::endl;
		std::cout << "extr_dz_mm: " << gf.dzMm << std::endl;
		std::cout << "(inliers=" << gf.inliers << " residual_mm=" << gf.residualMm << ")" << std::endl;
	}
	else if (mode == "yaw")
	{
		std::cout << "== yaw 模式：车头世界航向 " << node->getVehHeadingDeg()
				  << "°，请保持静止并保证场地墙线可见 ==" << std::endl;
		node->beginCapturePlanar();
		if (!node->collect(exec, frames, 10))
		{
			std::cerr << "采集超时" << std::endl;
			node->stopCapture();
			rclcpp::shutdown();
			return 1;
		}
		node->stopCapture();

		const YawFit yf = fitYawByWalls(node->planarPts_, node->getVehHeadingDeg());
		if (!yf.ok)
		{
			std::cerr << "yaw 估计失败（点太少）" << std::endl;
			rclcpp::shutdown();
			return 1;
		}

		std::cout << "== yaw 标定结果 ==" << std::endl;
		std::cout << "extr_yaw_deg: " << yf.yawDeg << std::endl;
		std::cout << "(score=" << yf.score << " points=" << node->planarPts_.size() << ")" << std::endl;
	}
	else if (mode == "dual")
	{
		std::cout << "== dual 模式：第一组朝向 " << node->getHeadingADeg()
				  << "°，请保持静止 ==" << std::endl;
		node->beginCapturePlanar();
		if (!node->collect(exec, frames, 10))
		{
			std::cerr << "第一组采集超时" << std::endl;
			node->stopCapture();
			rclcpp::shutdown();
			return 1;
		}
		node->stopCapture();

		const std::vector<PlanarPoint> ptsA = node->planarPts_;

		std::cout << "第一组完成（" << ptsA.size() << " 点）。请将车原地逆时针转 90° 到车头航向 "
				  << node->getHeadingBDeg() << "°，到位后按回车采集第二组" << std::endl;
		std::string dummy;
		std::getline(std::cin, dummy);

		node->beginCapturePlanar();
		if (!node->collect(exec, frames, 10))
		{
			std::cerr << "第二组采集超时" << std::endl;
			node->stopCapture();
			rclcpp::shutdown();
			return 1;
		}
		node->stopCapture();

		const std::vector<PlanarPoint> ptsB = node->planarPts_;

		const DualFit df = fitTranslationByDual(ptsA, node->getHeadingADeg(),
												ptsB, node->getHeadingBDeg(),
												node->getExtr().yawDeg);
		if (!df.ok)
		{
			std::cerr << "双朝向平移标定失败" << std::endl;
			rclcpp::shutdown();
			return 1;
		}

		std::cout << "== 双朝向平移标定结果 ==" << std::endl;
		std::cout << "extr_dx_mm: " << df.dxMm << std::endl;
		std::cout << "extr_dy_mm: " << df.dyMm << std::endl;
		std::cout << "(score=" << df.score << " A=" << ptsA.size() << "pts B=" << ptsB.size() << "pts)" << std::endl;
	}
	else
	{
		std::cerr << "未知 mode：" << mode << "（应为 ground / yaw / dual）" << std::endl;
		rclcpp::shutdown();
		return 1;
	}

	rclcpp::shutdown();
	return 0;
}
