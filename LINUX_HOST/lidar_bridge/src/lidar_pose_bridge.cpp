#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "extrinsic.h"
#include "scan_matcher.h"
#include "lidar_proto.h"

/* 雷达位姿桥接节点
 * 订阅 /livox/lidar → 3D 外参转到车体系（先旋转再切高度层）→ 平面投影
 * → 2D 相关匹配（先验 PGM 或上一帧本地建场）→ UDP 发位姿给 LCB
 * 输出位姿为车体基准点（旋转中心地面投影）场地坐标 x/y 与车头世界航向 yaw */

namespace {

float readF32(const uint8_t *base, int offset)
{
	float v = 0.0f;
	std::memcpy(&v, base + offset, sizeof(float));
	return v;
}

} // namespace

/**
 * @brief  雷达位姿桥接节点
 * @author camelliahm
 */
class LidarPoseBridge : public rclcpp::Node {
public:
	LidarPoseBridge() : rclcpp::Node("lidar_pose_bridge")
	{
		topic_   = declare_parameter<std::string>("topic", "/livox/lidar");
		udpHost_ = declare_parameter<std::string>("udp_host", "127.0.0.1");
		udpPort_ = declare_parameter<int>("udp_port", (int)LIDAR_PROTO_PORT);

		extr_.dxMm     = (float)declare_parameter<double>("extr_dx_mm", 0.0);
		extr_.dyMm     = (float)declare_parameter<double>("extr_dy_mm", 0.0);
		extr_.dzMm     = (float)declare_parameter<double>("extr_dz_mm", 0.0);
		extr_.rollDeg  = (float)declare_parameter<double>("extr_roll_deg", 0.0);
		extr_.pitchDeg = (float)declare_parameter<double>("extr_pitch_deg", 0.0);
		extr_.yawDeg   = (float)declare_parameter<double>("extr_yaw_deg", 0.0);

		zMinMm_     = (float)declare_parameter<double>("z_min_mm", 100.0);
		zMaxMm_     = (float)declare_parameter<double>("z_max_mm", 900.0);
		rangeMinMm_ = (float)declare_parameter<double>("range_min_mm", 150.0);
		rangeMaxMm_ = (float)declare_parameter<double>("range_max_mm", 5000.0);
		maxPoints_  = declare_parameter<int>("max_points", 240);

		pose_.x      = (float)declare_parameter<double>("init_x_mm", 2250.0);
		pose_.y      = (float)declare_parameter<double>("init_y_mm", 2250.0);
		pose_.yawDeg = (float)declare_parameter<double>("init_yaw_deg", 180.0);

		mapPgm_       = declare_parameter<std::string>("map_pgm", "");
		mapResMm_     = (float)declare_parameter<double>("map_res_mm", 25.0);
		mapOriginXmm_ = (float)declare_parameter<double>("map_origin_x_mm", 0.0);
		mapOriginYmm_ = (float)declare_parameter<double>("map_origin_y_mm", 0.0);

		cfg_.inlierMm         = (float)declare_parameter<double>("inlier_mm", 100.0);
		cfg_.maxDistMm        = (float)declare_parameter<double>("max_dist_mm", 500.0);
		cfg_.searchXyMm       = (float)declare_parameter<double>("search_xy_mm", 150.0);
		cfg_.searchYawDeg     = (float)declare_parameter<double>("search_yaw_deg", 8.0);
		cfg_.coarseXyStepMm   = (float)declare_parameter<double>("coarse_xy_step_mm", 50.0);
		cfg_.coarseYawStepDeg = (float)declare_parameter<double>("coarse_yaw_step_deg", 2.0);
		cfg_.fineXyStepMm     = (float)declare_parameter<double>("fine_xy_step_mm", 10.0);
		cfg_.fineYawStepDeg   = (float)declare_parameter<double>("fine_yaw_step_deg", 0.5);
		cfg_.minPoints        = (uint16_t)declare_parameter<int>("min_points", 30);
		cfg_.minQuality       = (uint16_t)declare_parameter<int>("min_quality", 250);

		scanResMm_    = (float)declare_parameter<double>("scan_to_scan_res_mm", 50.0);
		scanPadMm_    = (float)declare_parameter<double>("scan_to_scan_pad_mm", 300.0);
		scanExtentMm_ = (float)declare_parameter<double>("scan_to_scan_max_extent_mm", 6000.0);

		if (mapPgm_.empty() == false)
		{
			if (mapField_.loadPgm(mapPgm_, mapResMm_, mapOriginXmm_, mapOriginYmm_))
			{
				RCLCPP_INFO(get_logger(), "已加载先验地图 %s（%dx%d 格，%.0f mm/格）",
							mapPgm_.c_str(), mapField_.width(), mapField_.height(), mapField_.resolution());
			}
			else
			{
				RCLCPP_ERROR(get_logger(), "加载先验地图失败：%s（退回 scan-to-scan）", mapPgm_.c_str());
			}
		}

		if (mapField_.valid() == false)
		{
			RCLCPP_WARN(get_logger(), "未提供先验地图：当前为 scan-to-scan 相对跟踪，位姿会累计漂移");
		}

		udpSock_ = socket(AF_INET, SOCK_DGRAM, 0);
		std::memset(&udpAddr_, 0, sizeof(udpAddr_));
		udpAddr_.sin_family = AF_INET;
		udpAddr_.sin_port   = htons((uint16_t)udpPort_);
		if (inet_pton(AF_INET, udpHost_.c_str(), &udpAddr_.sin_addr) <= 0)
		{
			RCLCPP_ERROR(get_logger(), "udp_host 非法：%s", udpHost_.c_str());
		}

		rclcpp::QoS qos = rclcpp::SensorDataQoS();
		sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
			topic_, qos, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { onCloud(msg); });

		RCLCPP_INFO(get_logger(),
					"订阅 %s；外参 dx=%.1f dy=%.1f dz=%.1f roll=%.2f pitch=%.2f yaw=%.2f；"
					"切片 z=[%.0f, %.0f] mm（地面以上）；初始位姿 (%.0f, %.0f, %.1f°)",
					topic_.c_str(), extr_.dxMm, extr_.dyMm, extr_.dzMm,
					extr_.rollDeg, extr_.pitchDeg, extr_.yawDeg,
					zMinMm_, zMaxMm_, pose_.x, pose_.y, pose_.yawDeg);
	}

private:
	/**
	 * @brief  点云 → 车体系平面点集（3D 外参旋转 → 高度切片 → 平面投影 → 角向降采样）
	 * @retval 有效点数
	 */
	std::size_t extractScan(const sensor_msgs::msg::PointCloud2 &msg, std::vector<PlanarPoint> &out)
	{
		int offsetX = -1, offsetY = -1, offsetZ = -1;

		for (const sensor_msgs::msg::PointField &f : msg.fields)
		{
			if ((f.datatype != sensor_msgs::msg::PointField::FLOAT32) || (f.count != 1u))
			{
				continue;
			}
			if (f.name == "x")      { offsetX = (int)f.offset; }
			else if (f.name == "y") { offsetY = (int)f.offset; }
			else if (f.name == "z") { offsetZ = (int)f.offset; }
		}

		out.clear();

		if ((offsetX < 0) || (offsetY < 0) || (offsetZ < 0) ||
			(msg.point_step < (uint32_t)(std::max(offsetX, std::max(offsetY, offsetZ)) + 4)))
		{
			return 0u;
		}

		const int bins = (maxPoints_ > 8) ? maxPoints_ : 8;
		std::vector<float>       bestDist((std::size_t)bins, 1.0e9f);
		std::vector<PlanarPoint> bestPt((std::size_t)bins);

		const int      npts = (int)(msg.width * msg.height);
		const uint8_t *data = msg.data.data();

		for (int i = 0; i < npts; i++)
		{
			const uint8_t *p  = data + (std::size_t)i * msg.point_step;
			const float    xl = readF32(p, offsetX);
			const float    yl = readF32(p, offsetY);
			const float    zl = readF32(p, offsetZ);

			if (!std::isfinite(xl) || !std::isfinite(yl) || !std::isfinite(zl))
			{
				continue;
			}

			//雷达系 (m) → 车体系 (mm)，原点为车体基准点（地面投影）
			const Vec3f v = lidarToVehicle(extr_, xl * 1000.0f, yl * 1000.0f, zl * 1000.0f);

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
				out.push_back(bestPt[(std::size_t)b]);
			}
		}

		return out.size();
	}

	/**
	 * @brief  经 UDP 发一帧位姿
	 * @param  quality 匹配质量 0~1000（0 = 本帧未匹配、位姿冻结）
	 * @param  points  参与匹配点数
	 */
	void sendPose(uint16_t quality, uint16_t points)
	{
		LidarPosePkt_t pkt;
		std::memset(&pkt, 0, sizeof(pkt));

		pkt.magic   = LIDAR_PROTO_MAGIC;
		pkt.version = LIDAR_PROTO_VERSION;
		pkt.seq     = seq_++;
		pkt.stampMs = (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(
						  std::chrono::steady_clock::now().time_since_epoch()).count();
		pkt.xMm     = pose_.x;
		pkt.yMm     = pose_.y;
		pkt.yawDeg  = pose_.yawDeg;
		pkt.quality = quality;
		pkt.points  = points;
		pkt.crc16   = lidar_ProtoCrc16(reinterpret_cast<const uint8_t *>(&pkt), LIDAR_POSE_CRC_LEN);

		if (udpSock_ >= 0)
		{
			(void)sendto(udpSock_, &pkt, sizeof(pkt), 0,
						 (const struct sockaddr *)&udpAddr_, sizeof(udpAddr_));
		}
	}

	/**
	 * @brief  点云回调：切片 → 匹配 → 发位姿
	 */
	void onCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
	{
		std::vector<PlanarPoint> pts;
		std::size_t n = extractScan(*msg, pts);

		if (n < (std::size_t)cfg_.minPoints)
		{
			//点太少：冻结位姿，质量置 0，让 LCB 知道本帧不可用
			sendPose(0u, (uint16_t)n);
			return;
		}

		MatchResult mr;
		mr.ok = false;

		if (mapField_.valid())
		{
			mr = scanMatch(mapField_, pts, pose_, cfg_);
		}
		else if (hasPrev_)
		{
			std::vector<PlanarPoint> worldPrev;
			toWorldPts(prevPts_, pose_, worldPrev);

			DistanceField local;
			local.buildFromPoints(worldPrev, scanResMm_, scanPadMm_, scanExtentMm_);

			if (local.valid())
			{
				mr = scanMatch(local, pts, pose_, cfg_);
			}
		}
		else
		{
			//首帧无参考：先记扫描，位姿保持初始值
			prevPts_ = pts;
			hasPrev_ = true;
			sendPose(0u, (uint16_t)n);
			RCLCPP_INFO(get_logger(), "首帧建立参考扫描（%zu 点）", n);
			return;
		}

		uint16_t q = 0u;

		if (mr.ok)
		{
			pose_    = mr.pose;
			prevPts_ = pts;
			hasPrev_ = true;
			q        = mr.quality;
		}

		sendPose(q, (uint16_t)std::min<std::size_t>(n, 65535u));

		if ((++frame_ % 10u) == 0u)
		{
			RCLCPP_INFO(get_logger(), "pose=(%.0f, %.0f, %.1f°) q=%u pts=%zu%s",
						pose_.x, pose_.y, pose_.yawDeg, (unsigned)q, n, mr.ok ? "" : " [冻结]");
		}
	}

private:
	std::string topic_;
	std::string udpHost_;
	int         udpPort_ = (int)LIDAR_PROTO_PORT;

	LidarExtrinsic extr_ = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };

	float zMinMm_     = 100.0f;
	float zMaxMm_     = 900.0f;
	float rangeMinMm_ = 150.0f;
	float rangeMaxMm_ = 5000.0f;
	int   maxPoints_  = 240;

	Pose2D pose_ = { 2250.0f, 2250.0f, 180.0f };

	std::string mapPgm_;
	float       mapResMm_     = 25.0f;
	float       mapOriginXmm_ = 0.0f;
	float       mapOriginYmm_ = 0.0f;
	DistanceField mapField_;

	MatchConfig cfg_;

	float scanResMm_    = 50.0f;
	float scanPadMm_    = 300.0f;
	float scanExtentMm_ = 6000.0f;

	std::vector<PlanarPoint> prevPts_;
	bool                     hasPrev_ = false;
	uint16_t                 seq_ = 0u;
	uint32_t                 frame_ = 0u;

	int  udpSock_ = -1;
	sockaddr_in udpAddr_{};

	rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<LidarPoseBridge>());
	rclcpp::shutdown();
	return 0;
}
