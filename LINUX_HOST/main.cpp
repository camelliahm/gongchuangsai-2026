#include "contract.h"
#include "input.h"
#include "vision.h"
#include "nav.h"
#include "link.h"
#include "dbg_uart.h"
#include "lidar.h"

#include <thread>

/**
 * @brief  创建并挂起两个任务线程（与原 FreeRTOS 任务表一一对应）
 * @note   C 侧任务体原型是 void(void)，std::thread 直接可接；
 *         两个线程永不退出，join 只是挂住主线程，等价原调度器 start 不返回
 * @author camelliahm
 */
static void App_TaskCreate(void)
{
	static std::thread tCtrl(contract_CtrlTask);
	static std::thread tState(contract_StateTask);

	tCtrl.join();
	tState.join();
}

/**
 * @brief  集中初始化（顺序与原 ALL_Init 一致）
 * @note   链路先就绪再起控制环：contract_Init() 只清镜像槽位，
 *         真正的位姿与机构状态要等第一帧 STAT 帧进
 * @author camelliahm
 */
static void ALL_Init(void)
{
	input_Init();		//三路串口（视觉 1 / 视觉 2 / 板间链路）
	vision_Init();		//视觉 1 / 2 帧槽位归零（须在 input_Init 之后）
	nav_Init();			//导航状态与默认地图
	link_Init();		//板间链路解析器
	dbg_uart_Init();	//无线调试通道（DBG_UART=0 时为空宏）
	lidar_Init();		//雷达位姿接收（UDP 回环，无桥接时不阻塞）
	contract_Init();	//黑板与各模块镜像槽位
}

int main(void)
{
	ALL_Init();
	App_TaskCreate();

	return 0;
}
