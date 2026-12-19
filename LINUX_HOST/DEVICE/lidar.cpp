#include "lidar.h"
#include "lidar_proto.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>
#include <thread>

/*-------- 内部状态 --------*/
static std::mutex  s_mtx;					//保护槽位读写
static LidarPose_t s_slot;					//最近一帧合法位姿（不含 ageMs/fresh）
static uint32_t    s_lastRxMs;				//最近一帧接收时刻（单调时钟）
static bool        s_started = false;		//1 = 接收线程已创建
static std::atomic<uint32_t> s_rxCount(0u);//累计合法帧数

static uint32_t lidar_MonoMs(void)
{
	using namespace std::chrono;
	return (uint32_t)duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

/**
 * @brief  接收线程：poll 收 UDP 位姿帧，校验后更新槽位
 * @note   只做收帧校验，不阻塞、不做重活
 * @author camelliahm
 */
static void lidar_RxLoop(void)
{
	int                fd;
	struct sockaddr_in addr;
	uint8_t            buf[64];

	fd = socket(AF_INET, SOCK_DGRAM, 0);
	if (fd < 0)
	{
		return;
	}

	std::memset(&addr, 0, sizeof(addr));
	addr.sin_family      = AF_INET;
	addr.sin_port        = htons((uint16_t)LIDAR_PROTO_PORT);
	addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

	if (bind(fd, (const struct sockaddr *)&addr, sizeof(addr)) < 0)
	{
		close(fd);
		return;
	}

	for (;;)
	{
		struct pollfd pfd;
		int           rc;
		ssize_t       n;

		pfd.fd      = fd;
		pfd.events  = POLLIN;
		pfd.revents = 0;

		rc = poll(&pfd, 1, 100);
		if ((rc <= 0) || ((pfd.revents & POLLIN) == 0))
		{
			continue;
		}

		n = recvfrom(fd, buf, sizeof(buf), 0, NULL, NULL);
		if ((n < (ssize_t)LIDAR_POSE_PKT_SIZE) || ((size_t)n != (size_t)LIDAR_POSE_PKT_SIZE))
		{
			continue;
		}

		LidarPosePkt_t pkt;
		std::memcpy(&pkt, buf, sizeof(pkt));

		if ((pkt.magic != LIDAR_PROTO_MAGIC) || (pkt.version != LIDAR_PROTO_VERSION))
		{
			continue;
		}

		uint16_t crc = lidar_ProtoCrc16(buf, LIDAR_POSE_CRC_LEN);
		if (crc != pkt.crc16)
		{
			continue;
		}

		uint32_t now = lidar_MonoMs();

		std::lock_guard<std::mutex> lk(s_mtx);
		s_slot.valid   = 1u;
		s_slot.seq     = pkt.seq;
		s_slot.quality = pkt.quality;
		s_slot.points  = pkt.points;
		s_slot.xMm     = pkt.xMm;
		s_slot.yMm     = pkt.yMm;
		s_slot.yawDeg  = pkt.yawDeg;
		s_lastRxMs     = now;
		s_rxCount.fetch_add(1u);
	}

	close(fd);
}

/**
 * @brief  创建接收线程并绑定 UDP 端口（幂等）
 * @author camelliahm
 */
void lidar_Init(void)
{
	if (s_started)
	{
		return;
	}

	s_started = true;

	std::lock_guard<std::mutex> lk(s_mtx);
	std::memset(&s_slot, 0, sizeof(s_slot));
	s_lastRxMs = 0u;

	std::thread t(lidar_RxLoop);
	t.detach();
}

/**
 * @brief  读位姿槽位
 * @param  out 输出槽位（含 ageMs / fresh）
 * @retval 1 = 有效且未超时；0 = 无有效位姿或已超时
 * @author camelliahm
 */
uint8_t lidar_GetPose(LidarPose_t *out)
{
	if (out == NULL)
	{
		return 0u;
	}

	std::lock_guard<std::mutex> lk(s_mtx);
	*out = s_slot;

	if (s_slot.valid == 0u)
	{
		out->fresh = 0u;
		out->ageMs = 0u;
		out->rxCount = 0u;
		return 0u;
	}

	uint32_t now    = lidar_MonoMs();
	uint32_t age    = now - s_lastRxMs;
	uint32_t rxCnt  = s_rxCount.load();

	out->ageMs   = age;
	out->rxCount = rxCnt;
	out->fresh   = (age <= LIDAR_POSE_TIMEOUT_MS) ? 1u : 0u;

	return out->fresh;
}

/**
 * @brief  位姿是否未超时
 * @author camelliahm
 */
uint8_t lidar_Fresh(void)
{
	LidarPose_t p;

	return lidar_GetPose(&p);
}
