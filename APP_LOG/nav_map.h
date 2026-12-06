#ifndef __NAV_MAP_H
#define __NAV_MAP_H

#include "nav.h"
#include "nav_geom.h"
#include "nav_path.h"

/*---- 默认路线 ----------------------------------------*/

/* 初赛全程：读码 → 第一批（原料区取 / 粗加工区放 / 取回 / 暂存区放）
   → 回原料区取第二批（粗加工区放 / 取回 / 暂存区码垛）→ 回抽签选定的启停区
   作业姿态：车头与区域长边平行、区域位于车体右侧，换位靠沿机头前进，故跨区全走外围通道
   位号一律由任务码给出：NAV_SEG_RING 取 task[组][件]，NAV_SEG_STACK 取第一批同色物料的位
   跨区只写 NAV_SEG_HOP（去哪个节点、到那朝哪），具体走哪几条走廊由 nav_PathFind() 运行时算
   段值全取 nav_geom.h 的常量，行尾注是段末机器人中心的场地坐标；转向正 = 逆时针
   末段必须是 NAV_SEG_END */
static const NavSeg_t s_defaultMap[] = {	//地图
	/* 启停区 → 二维码板：读取任务码 */
	{ NAV_SEG_HOP,     NAV_HOP(NAV_NODE_QR, NAV_DIR_PX), NAV_MAP_SPEED_LANE, NAV_HOP_TIMEOUT_MS },	//01 去读码点 (2250,1200)，到达机头 +X
	{ NAV_SEG_DWELL,   NAV_MAP_DWELL_QR_MS, 0, 0 },	//02 停车读码 + 任务码上屏

	/* 第一批：原料区取料（任务码第 1 组） */
	{ NAV_SEG_HOP,     NAV_HOP(NAV_NODE_MAT, NAV_DIR_NX), NAV_MAP_SPEED_LANE, NAV_HOP_TIMEOUT_MS },	//03 去原料区 (1200,2029)，到达机头 -X
	{ NAV_SEG_HOME,    0, 0, NAV_HOME_TIMEOUT_MS },	//04 零点确认（装载的前置条件）
	{ NAV_SEG_ALIGN,   0, 0, NAV_ALIGN_TIMEOUT_MS },	//05 视觉对准（视觉模块 1）
	{ NAV_SEG_LOAD,    (int16_t)NAV_TASK_G_ORDER1, 0, NAV_LOAD_TIMEOUT_MS },	//06 三轮装载，每轮等色 → 对准 → 抓取

	/* 粗加工区：放第一批（任务码第 2 组） */
	{ NAV_SEG_HOP,     NAV_HOP(NAV_NODE_ROU, NAV_DIR_PX), NAV_MAP_SPEED_LANE, NAV_HOP_TIMEOUT_MS },	//07 去粗加工区 (1200,296)，到达机头 +X
	{ NAV_SEG_RING,    (int16_t)(NAV_TASK_G_POS1 * 10 + 0), NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//08 前进到第 1 件的位号
	{ NAV_SEG_UNLOAD,  1, 0, NAV_UNLOAD_TIMEOUT_MS },	//09 卸第 1 槽
	{ NAV_SEG_RING,    (int16_t)(NAV_TASK_G_POS1 * 10 + 1), NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//10 前进到第 2 件的位号
	{ NAV_SEG_UNLOAD,  2, 0, NAV_UNLOAD_TIMEOUT_MS },	//11 卸第 2 槽
	{ NAV_SEG_RING,    (int16_t)(NAV_TASK_G_POS1 * 10 + 2), NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//12 前进到第 3 件的位号
	{ NAV_SEG_UNLOAD,  3, 0, NAV_UNLOAD_TIMEOUT_MS },	//13 卸第 3 槽

	/* 粗加工区：取回第一批（同一组位号，按序装回物料盘） */
	{ NAV_SEG_RING,    (int16_t)(NAV_TASK_G_POS1 * 10 + 0), NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//14 前进到第 1 件的位号
	{ NAV_SEG_RELOAD,  1, 0, NAV_RELOAD_TIMEOUT_MS },	//15 取回第 1 件
	{ NAV_SEG_RING,    (int16_t)(NAV_TASK_G_POS1 * 10 + 1), NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//16 前进到第 2 件的位号
	{ NAV_SEG_RELOAD,  2, 0, NAV_RELOAD_TIMEOUT_MS },	//17 取回第 2 件
	{ NAV_SEG_RING,    (int16_t)(NAV_TASK_G_POS1 * 10 + 2), NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//18 前进到第 3 件的位号
	{ NAV_SEG_RELOAD,  3, 0, NAV_RELOAD_TIMEOUT_MS },	//19 取回第 3 件
	{ NAV_SEG_RING_BASE, 0, NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//20 回 2 号位 → (1200,296)

	/* 暂存区：放第一批（任务码第 2 组、与粗加工区同号） */
	{ NAV_SEG_HOP,     NAV_HOP(NAV_NODE_BUF, NAV_DIR_NY), NAV_MAP_SPEED_LANE, NAV_HOP_TIMEOUT_MS },	//21 去暂存区 (296,1200)，到达机头 -Y
	{ NAV_SEG_RING,    (int16_t)(NAV_TASK_G_POS1 * 10 + 0), NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//22 前进到第 1 件的位号
	{ NAV_SEG_UNLOAD,  1, 0, NAV_UNLOAD_TIMEOUT_MS },	//23 卸第 1 槽
	{ NAV_SEG_RING,    (int16_t)(NAV_TASK_G_POS1 * 10 + 1), NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//24 前进到第 2 件的位号
	{ NAV_SEG_UNLOAD,  2, 0, NAV_UNLOAD_TIMEOUT_MS },	//25 卸第 2 槽
	{ NAV_SEG_RING,    (int16_t)(NAV_TASK_G_POS1 * 10 + 2), NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//26 前进到第 3 件的位号
	{ NAV_SEG_UNLOAD,  3, 0, NAV_UNLOAD_TIMEOUT_MS },	//27 卸第 3 槽
	{ NAV_SEG_RING_BASE, 0, NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//28 回 2 号位 → (296,1200)

	/* 回原料区：取第二批（任务码第 3 组） */
	{ NAV_SEG_HOP,     NAV_HOP(NAV_NODE_MAT, NAV_DIR_NX), NAV_MAP_SPEED_LANE, NAV_HOP_TIMEOUT_MS },	//29 去原料区 (1200,2029)，到达机头 -X
	{ NAV_SEG_HOME,    0, 0, NAV_HOME_TIMEOUT_MS },	//30 零点确认（已标零则本段秒过）
	{ NAV_SEG_ALIGN,   0, 0, NAV_ALIGN_TIMEOUT_MS },	//31 视觉对准
	{ NAV_SEG_LOAD,    (int16_t)NAV_TASK_G_ORDER2, 0, NAV_LOAD_TIMEOUT_MS },	//32 三轮装载（第二批顺序）

	/* 粗加工区：放第二批（任务码第 4 组） */
	{ NAV_SEG_HOP,     NAV_HOP(NAV_NODE_ROU, NAV_DIR_PX), NAV_MAP_SPEED_LANE, NAV_HOP_TIMEOUT_MS },	//33 去粗加工区 (1200,296)，到达机头 +X
	{ NAV_SEG_RING,    (int16_t)(NAV_TASK_G_POS2 * 10 + 0), NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//34 前进到第 1 件的位号
	{ NAV_SEG_UNLOAD,  1, 0, NAV_UNLOAD_TIMEOUT_MS },	//35 卸第 1 槽
	{ NAV_SEG_RING,    (int16_t)(NAV_TASK_G_POS2 * 10 + 1), NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//36 前进到第 2 件的位号
	{ NAV_SEG_UNLOAD,  2, 0, NAV_UNLOAD_TIMEOUT_MS },	//37 卸第 2 槽
	{ NAV_SEG_RING,    (int16_t)(NAV_TASK_G_POS2 * 10 + 2), NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//38 前进到第 3 件的位号
	{ NAV_SEG_UNLOAD,  3, 0, NAV_UNLOAD_TIMEOUT_MS },	//39 卸第 3 槽

	/* 粗加工区：取回第二批（同一组位号） */
	{ NAV_SEG_RING,    (int16_t)(NAV_TASK_G_POS2 * 10 + 0), NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//40 前进到第 1 件的位号
	{ NAV_SEG_RELOAD,  1, 0, NAV_RELOAD_TIMEOUT_MS },	//41 取回第 1 件
	{ NAV_SEG_RING,    (int16_t)(NAV_TASK_G_POS2 * 10 + 1), NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//42 前进到第 2 件的位号
	{ NAV_SEG_RELOAD,  2, 0, NAV_RELOAD_TIMEOUT_MS },	//43 取回第 2 件
	{ NAV_SEG_RING,    (int16_t)(NAV_TASK_G_POS2 * 10 + 2), NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//44 前进到第 3 件的位号
	{ NAV_SEG_RELOAD,  3, 0, NAV_RELOAD_TIMEOUT_MS },	//45 取回第 3 件
	{ NAV_SEG_RING_BASE, 0, NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//46 回 2 号位 → (1200,296)

	/* 暂存区：第二批码垛（叠到第一批同色物料之上） */
	{ NAV_SEG_HOP,     NAV_HOP(NAV_NODE_BUF, NAV_DIR_NY), NAV_MAP_SPEED_LANE, NAV_HOP_TIMEOUT_MS },	//47 去暂存区 (296,1200)，到达机头 -Y
	{ NAV_SEG_STACK,   0, NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//48 前进到第 1 件的码垛位
	{ NAV_SEG_STACKED, 1, 0, NAV_UNLOAD_TIMEOUT_MS },	//49 码垛第 1 槽
	{ NAV_SEG_STACK,   1, NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//50 前进到第 2 件的码垛位
	{ NAV_SEG_STACKED, 2, 0, NAV_UNLOAD_TIMEOUT_MS },	//51 码垛第 2 槽
	{ NAV_SEG_STACK,   2, NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//52 前进到第 3 件的码垛位
	{ NAV_SEG_STACKED, 3, 0, NAV_UNLOAD_TIMEOUT_MS },	//53 码垛第 3 槽
	{ NAV_SEG_RING_BASE, 0, NAV_MAP_SPEED_DOCK, NAV_RING_TIMEOUT_MS },	//54 回 2 号位 → (296,1200)

	/* 回抽签选定的启停区 */
	{ NAV_SEG_HOP,     NAV_HOP(NAV_NODE_S, NAV_DIR_PX), NAV_MAP_SPEED_LANE, NAV_HOP_TIMEOUT_MS },	//55 回抽签起点 (2250,2250) 或 (2250,150)，到达机头 +X
	{ NAV_SEG_END,     0, 0, 0 },	//56 终点
};

#define NAV_DEFAULT_NUM		((uint16_t)(sizeof(s_defaultMap) / sizeof(s_defaultMap[0])))	//航段数

/*---- 调试测试表（NAV_TEST_PLAN = 1 时编译，供 UART4 调试通道 #M0/#M1 装订）----*/
#if NAV_TEST_PLAN
/* 底盘动作表：验证里程计 / 转向 / 横移动作是否与指令同向（⚠ 麦轮参数未标定，量值仅示意） */
static const NavSeg_t s_testChassisMap[] = {	//底盘动作表
	{ NAV_SEG_FORWARD, 1200, 300, NAV_SEG_TIMEOUT_MS },				//前进 1200 mm（两块 600 瓷砖，便于量）
	{ NAV_SEG_DWELL,   500,  0,   0 },								//停 0.5 s
	{ NAV_SEG_TURN,    NAV_MAP_TURN_90, 0, NAV_TURN_TIMEOUT_MS },	//原地左转 90°（相对）
	{ NAV_SEG_STRAFE,  1200, 200, NAV_SEG_TIMEOUT_MS },				//右移 1200 mm（200 mm/s：降低打滑概率）
	{ NAV_SEG_TURN_ABS, 0,   0, NAV_TURN_TIMEOUT_MS },				//回到导航起始航向（绝对 0°，残差不累积）
	{ NAV_SEG_DWELL,   500,  0,   0 },								//停 0.5 s
	{ NAV_SEG_END,     0,    0,   0 },								//终点
};
#define NAV_TEST_CHASSIS_NUM	((uint16_t)(sizeof(s_testChassisMap) / sizeof(s_testChassisMap[0])))	//底盘动作表段数

/* 节点序列表：序列由 #P 下发，段内展开成"逐边转向 + 直行"；未下发时本段直接完成 */
static const NavSeg_t s_nodePathMap[] = {	//节点序列表
	{ NAV_SEG_NODEPATH, 0, 0, 0 },									//按 #P 序列走
	{ NAV_SEG_END,      0, 0, 0 },									//终点
};
#define NAV_NODE_PATH_MAP_NUM	((uint16_t)(sizeof(s_nodePathMap) / sizeof(s_nodePathMap[0])))	//节点序列表段数

/* 找路表：只走 HOP，验证走廊图 / 逐边转向 / 遇障退回重找 / 障碍记忆绕行 */
static const NavSeg_t s_testPathMap[] = {	//找路表
	{ NAV_SEG_HOP, NAV_HOP(NAV_NODE_QR, NAV_DIR_PX),  NAV_MAP_SPEED_LANE, NAV_HOP_TIMEOUT_MS },	//S → 读码点
	{ NAV_SEG_HOP, NAV_HOP(NAV_NODE_MAT, NAV_DIR_NX), NAV_MAP_SPEED_LANE, NAV_HOP_TIMEOUT_MS },	//读码点 → 原料区
	{ NAV_SEG_HOP, NAV_HOP(NAV_NODE_BUF, NAV_DIR_NY), NAV_MAP_SPEED_LANE, NAV_HOP_TIMEOUT_MS },	//原料区 → 暂存区
	{ NAV_SEG_HOP, NAV_HOP(NAV_NODE_ROU, NAV_DIR_PX), NAV_MAP_SPEED_LANE, NAV_HOP_TIMEOUT_MS },	//暂存区 → 粗加工区
	{ NAV_SEG_HOP, NAV_HOP(NAV_NODE_S, NAV_DIR_PX),   NAV_MAP_SPEED_LANE, NAV_HOP_TIMEOUT_MS },	//粗加工区 → 起点
	{ NAV_SEG_END, 0, 0, 0 },																	//终点
};
#define NAV_TEST_PATH_NUM		((uint16_t)(sizeof(s_testPathMap) / sizeof(s_testPathMap[0])))		//找路表段数

/* 纯自转表：只有一个 TURN 段，供 #Y 验证顺/逆时针与姿态环方向 */
static const NavSeg_t s_spinCcwMap[] = {	//逆时针自转表
	{ NAV_SEG_TURN,  NAV_MAP_TURN_90,  0, NAV_TURN_TIMEOUT_MS },	//原地左转 90°
	{ NAV_SEG_END,   0, 0, 0 },										//终点
};
static const NavSeg_t s_spinCwMap[] = {		//顺时针自转表
	{ NAV_SEG_TURN,  -NAV_MAP_TURN_90, 0, NAV_TURN_TIMEOUT_MS },	//原地右转 90°
	{ NAV_SEG_END,   0, 0, 0 },										//终点
};
#define NAV_SPIN_CCW_NUM	((uint16_t)(sizeof(s_spinCcwMap) / sizeof(s_spinCcwMap[0])))	//逆时针自转表段数
#define NAV_SPIN_CW_NUM		((uint16_t)(sizeof(s_spinCwMap) / sizeof(s_spinCwMap[0])))		//顺时针自转表段数
#endif

#endif
