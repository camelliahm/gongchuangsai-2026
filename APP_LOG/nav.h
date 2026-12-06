#ifndef __NAV_H
#define __NAV_H

#include "contract.h"
#include "dbg_uart.h"

//编排层（任务层）：航段序列 → 逐周期底盘速度与目标航向；nav_Step() 须在 RUNNING 闸门之前调用

/*---- 航段类型 ----*/
typedef enum {
	NAV_SEG_END = 0,	//终点：清速度并结束
	NAV_SEG_TURN,		//原地转向：value = 相对转角(0.1 度)，正 = 逆时针
	NAV_SEG_FORWARD,	//直行：value = 相对位移(mm)，正 = 前进
	NAV_SEG_STRAFE,		//横移：value = 相对位移(mm)，正 = 右移
	NAV_SEG_DWELL,		//停留：value = 时长(ms)
	NAV_SEG_HOME,		//零点确认：车停原地等 lift.homed，value 忽略
	NAV_SEG_ALIGN,		//视觉对准：读视觉1 相对距离微调底盘，value 忽略
	NAV_SEG_LOAD,		//三轮装载：每轮先对准再抓取，轮数由 GRIP_LOAD_TOTAL 定，value = 颜色组号
	NAV_SEG_UNLOAD,		//单次卸载：从物料盘第 value 槽取料并放到车外目标区，value = 槽位(1~3)
	NAV_SEG_RELOAD,		//单次取回：把车外目标区的物料装回物料盘第 value 槽，value = 槽位(1~3)
	NAV_SEG_RING,		//步进到任务码指定位置：value = 组号×10 + 件序号，位置号取 task[组][件]
	NAV_SEG_STACK,		//步进到码垛位：value = 第二批件序号(0~2)，位置取第一批同色物料所在位
	NAV_SEG_STACKED,	//单次码垛卸载：动作同 NAV_SEG_UNLOAD，放置高度抬一个料高，value = 槽位(1~3)
	NAV_SEG_RING_BASE,	//回入口基准位：沿机头方向退回 NAV_MAP_RING_DOCK_NUM 号位，value 忽略
	NAV_SEG_HOP,		//去某节点：value = NAV_HOP(节点号, 到达方向)，怎么走由 nav_PathFind() 运行时算
	NAV_SEG_TURN_ABS,	//绝对航向转向：value = 相对导航起始航向的绝对角(0.1 度)，取最近的等价角
	NAV_SEG_NODEPATH,	//按 #P 下发的节点序列走：段内展开成"逐边转向 + 直行"，value 忽略
} NavSegType_t;

/*---- 路径跳转段（NAV_SEG_HOP）----*/
#define NAV_HOP(node, dir)	((int16_t)((uint16_t)(node) | ((uint16_t)(dir) << 8)))	//段值：低字节 = 目标节点，高字节 = 到达方向(NAV_DIR_*)
#define NAV_HOP_TIMEOUT_MS	(120000u)	//跳转段超时(ms)：要容下多段走廊平移、逐边转向与一次遇障退回重找
#define NAV_AVOID_MARGIN_MM	(200)		//遇障余量(mm)：车半长 150 + 障碍半径 25 + 安全距离，整定项
#define NAV_AVOID_HALF_MM	(200)		//遇障横向半宽(mm)：走廊半宽，障碍偏离本边超过此值就不算挡这条边

//航段：位移/转角用 value + 符号表达，speed 只对平移段有效
//⚠ value 的语义随 type 变：位移 / 转角 / 时长 / 槽位 / 组号×10+件序号 / 件序号
typedef struct {
	uint8_t  type;		//NavSegType_t
	int16_t  value;		//位移(mm) / 转角(0.1 度) / 时长(ms) / 槽位 / 组号×10+件序号 / 件序号
	int16_t  speed;		//平移速度(mm/s)，恒正；转向与停留段忽略
	uint32_t timeout;	//本段超时(ms)；0 = 用 NAV_SEG_TIMEOUT_MS。转向/对准/装载/取放/零点确认段应显式给（默认值会提前打断）
} NavSeg_t;

/*---- 导航状态 ----*/
typedef enum {
	NAV_IDLE = 0,		//未启动
	NAV_RUN,			//执行航段中
	NAV_DONE,			//全部航段完成，已投 EV_STOP
	NAV_ABORT,			//被中止（故障 / 急停 / 外部调用 nav_Abort）
} NavState_t;

/*---- 参数 ----*/
#define NAV_SEG_MAX			(96u)		//单张地图最大航段数
#define NAV_CTRL_PERIOD_MS	(5u)		//须与 CHASSIS_CTRL_PERIOD_MS 一致
#define NAV_TURN_WINDOW_DEG	(3.0f)		//转向到位窗口(度)
#define NAV_TURN_HOLD_MS	(200u)		//转向到位后需保持的时长
#define NAV_DECEL_MM		(80)		//剩余距离小于此值即降速，减小过冲
#define NAV_DECEL_VEL		(120)		//降速后的速度(mm/s)
#define NAV_SEG_TIMEOUT_MS	(20000u)	//平移/停留段的默认超时；转向段应显式给 timeout
#define NAV_TURN_TIMEOUT_MS	(40000u)	//转向段建议超时（姿态环收敛慢，180° 约需 24s）
#define NAV_TURN_HOLD_ENABLE	(1)		//1 = 转身时用加速度计守中心；0 = 只转不补
#define NAV_TURN_HOLD_KP	(1.2f)		//旋转守中心：位置误差(mm) → 速度(mm/s)
#define NAV_TURN_HOLD_MAX	(60.0f)		//守中心补偿速度上限(mm/s)
#define NAV_TURN_HOLD_DEAD	(6.0f)		//守中心死区(mm)：小于它不动，避免抖
#define NAV_TURN_REPO_KP	(1.5f)		//转身后回位：位置误差(mm) → 速度(mm/s)
#define NAV_TURN_REPO_MAX	(100.0f)	//回位速度上限(mm/s)
#define NAV_REBASE_YAW_DEG	(1.5f)		//段末重基准容差：转角残差在 ±1.5° 内才吸附（5° 会把斜着走掩盖掉）
#define NAV_REBASE_MM		(15.0f)		//段末重基准容差：位移残差在 ±15 mm 内才吸附

/*---- 调试测试表（仅 UART4 调试通道用）----*/
#ifndef NAV_TEST_PLAN
#define NAV_TEST_PLAN		(1)			//1 = 编译底盘动作表与找路表，nav_LoadTest() 才有效
#endif
#define NAV_TEST_CHASSIS	(1u)		//测试表号：底盘动作（前进 / 转向 / 横移 / 停留）
#define NAV_TEST_PATH		(2u)		//测试表号：只走 HOP，验证找路与障碍记忆
#define NAV_TEST_SPIN_CCW	(3u)		//测试表号：纯自转 90° 逆时针
#define NAV_TEST_SPIN_CW	(4u)		//测试表号：纯自转 90° 顺时针
#define NAV_TEST_NODEPATH	(5u)		//测试表号：按 #P 下发的节点序列走

#define NAV_NODE_PATH_MAX	(100u)		//#N 节点序列上限：绕行时同一节点会重复出现；100 段展开表约占 2.4 KB RAM

/*---- 对准段（NAV_SEG_ALIGN）：⚠ 除窗口外全为占位值，待实测 ----*/
#define NAV_ALIGN_TOL_MM		(10)		//对准到位窗口(mm)：前后 / 左右同时进入才算居中
#define NAV_ALIGN_HOLD_MS		(200u)		//居中后需保持的时长：停住等车稳，防带速进入抓取
#define NAV_ALIGN_KP			(0.8f)		//相对距离(mm) → 底盘速度(mm/s)，单位 1/s
#define NAV_ALIGN_SLOW_MM		(30)		//剩余距离小于此值即降速，减小过冲
#define NAV_ALIGN_SLOW_VEL		(30)		//降速后的速度(mm/s)
#define NAV_ALIGN_VEL_MAX		(100)		//对准速度上限(mm/s)
#define NAV_ALIGN_TRY_TIMEOUT_MS (6000u)	//单次对准的时限(ms)
#define NAV_ALIGN_RETRY			(3u)		//对准超时后的重试次数（含首次共 4 次尝试）
#define NAV_ALIGN_TIMEOUT_MS	(30000u)	//对准段的段超时(ms)：须覆盖全部重试

/*---- 装载段（NAV_SEG_LOAD）----*/
#define NAV_LOAD_RETRY			(2u)		//装载失败后的重试次数（与段内对准共用该计数）
#define NAV_LOAD_TIMEOUT_MS		(240000u)	//装载段的段超时(ms)：须覆盖三轮"等色 + 对准 + 动作"与全部重试  ⚠ 占位值

/*---- 挑色（装载段每轮的前置）：等本轮目标色转到取料点 ----*/
#define NAV_COLOR_HOLD_FRAMES	(3u)		//同色需连续通过的帧数，确认转盘已停稳  ⚠ 占位值
#define NAV_COLOR_TIMEOUT_MS	(25000u)	//单轮等色的上限(ms)：无任务码 / 目标色迟迟不出现即判故障

/*---- 零点确认段（NAV_SEG_HOME）----*/
#define NAV_HOME_TIMEOUT_MS		(20000u)	//零点确认段的段超时(ms)：到点仍未建立零点则按逻辑失败跳过续走

/*---- 卸载段（NAV_SEG_UNLOAD）----*/
#define NAV_UNLOAD_TIMEOUT_MS	(60000u)	//卸载段的段超时(ms)：须覆盖一次完整取放  ⚠ 占位值

/*---- 取回段（NAV_SEG_RELOAD）----*/
#define NAV_RELOAD_TIMEOUT_MS	(60000u)	//取回段的段超时(ms)：须覆盖一次完整取放  ⚠ 占位值

/*---- 横移对准段（NAV_SEG_RING / NAV_SEG_STACK）----*/
#define NAV_RING_TIMEOUT_MS		(15000u)	//横移对准段的段超时(ms)：跨 2 个位号 = 300 mm，按进位速度约 2 s

/*---- 任务码（视觉2 上报，4 组 × 3 位）----*/
/* 原文为 12 位数字（如 "156123516231"），组间无分隔符，故按固定位序切分而非按 '+'
 * 颜色编号 1 红 / 2 黄 / 3 蓝 / 4 绿 / 5 黑 / 6 浅蓝（见 DOC/07 号文档 §3.4） */
#define NAV_TASK_GROUP_NUM	(4u)	//任务码组数
#define NAV_TASK_GROUP_LEN	(3u)	//每组位数（须与 GRIP_TRAY_POS_NUM 一致）

#define NAV_TASK_G_ORDER1	(0u)	//第 1 组：第一批三个物料的颜色与搬运顺序
#define NAV_TASK_G_POS1		(1u)	//第 2 组：第一批物料在粗加工区 / 暂存区的放置位号
#define NAV_TASK_G_ORDER2	(2u)	//第 3 组：第二批三个物料的颜色与搬运顺序
#define NAV_TASK_G_POS2		(3u)	//第 4 组：第二批物料在粗加工区的放置位号

#define NAV_TASK_COLOR_MIN	(1u)	//颜色编号下限
#define NAV_TASK_COLOR_MAX	(6u)	//颜色编号上限

/*---- 任务统计（供上屏：抓取正确次数 / 放置正确次数）----*/
/* 按动作计：每次夹取成功记一次抓取，每次放置成功记一次放置。
 * 满载全程 = 装载 6（两批各 3）+ 取回 6 = 12 抓；放粗加工区 6 + 放暂存区 3 + 码垛 3 = 12 放 */
#define NAV_STAT_GET_TOTAL	(12u)	//全程抓取动作总数（作分母）
#define NAV_STAT_PUT_TOTAL	(12u)	//全程放置动作总数（作分母）

typedef struct {
	uint8_t okGet;		//成功完成的抓取动作数
	uint8_t okPut;		//成功完成的放置动作数
	uint8_t errGet;		//判失败的抓取次数（重试用尽 / 段超时）
	uint8_t errPut;		//判失败的放置次数
	uint8_t skip;		//跳过的航段数（逻辑失败续走，不投 FAULT）
} NavStats_t;

void nav_Init(void);

//装订地图（只存指针，调用者须保证生命周期，通常用 static const 表）
bool nav_Load(const NavSeg_t *segs, uint16_t num);

//请求启动（只置标志；实际装载在 nav_Step() 的控制环上下文里完成）
void nav_Start(void);

//选择启停区（现场抽签结果）：1 或 2，其他值忽略
void nav_SetStart(uint8_t sel);

//读当前选定的启停区号
uint8_t nav_GetStart(void);

//中止并清速度。正常路径由 nav_Step() 在离开 RUNNING 时自动调用
void nav_Abort(void);

//把导航状态复位回 IDLE（不装订地图、不清统计），供任务收尾回 IDLE 后复用
void nav_Reset(void);

//READY 态跑纯自转 TURN 表（不进 RUNNING）：dir 1 = 逆时针、0 = 顺时针
//姿态环判据与正式 TURN 段完全一致，跑完回 READY 停住
void nav_TestSpin(uint8_t dir);

//1 = 测试自转进行中；控制环据此在 READY 也驱动底盘，为 0 时行为与正式流程一致
uint8_t nav_TestSpinActive(void);

//控制环周期调用（5ms）。须置于 RUNNING 闸门之前，见 .c 内说明
void nav_Step(void);

NavState_t nav_GetState(void);
uint16_t   nav_GetSeg(void);

//读当前航段类型（NavSegType_t）；越界时返回 NAV_SEG_END
uint8_t nav_GetSegType(void);

//读任务统计（上屏 / 诊断）；dst 为空指针时不动
void nav_GetStats(NavStats_t *dst);

//读任务码原文（视觉2 上报的数字串）：拷进 buf 并补 '\0'，返回字符数；0 = 尚未取到
uint8_t nav_GetTaskCode(char *buf, uint8_t max);

//姿态环给定：平移段锁"进入本段时的航向"，转向段推到目标航向
//驱动层经黑板 chassis.yawTarget 读取；本函数仅供观察调试
float nav_GetTargetYaw(void);

/*---- 诊断 / 调试读接口（随 UART4 调试通道一起编译）----*/
#if DBG_UART
void    nav_GetWorldPos(int16_t *x, int16_t *y);	//车心场地坐标(mm)；指针可为空
int16_t nav_GetWorldYaw10(void);	//车头相对场地航向(0.1°，-1800~1800)
uint8_t nav_GetObstNum(void);		//已记忆的障碍点数
bool    nav_GetObst(uint8_t idx, int16_t *x, int16_t *y);	//第 idx 个障碍点的场地坐标
uint16_t nav_GetBlocked(void);		//堵边位图：bit i = 第 i 条边不可走
void    nav_ClearObst(void);		//清障碍记忆与堵边位图

/*---- 地图装订（调试通道换表用）----*/
bool nav_LoadDefault(void);			//装订正式路线表
bool nav_LoadTest(uint8_t plan);	//装订测试表：NAV_TEST_CHASSIS / NAV_TEST_PATH / NAV_TEST_SPIN_CCW / NAV_TEST_SPIN_CW / NAV_TEST_NODEPATH
bool nav_NodePathSet(const char *digits, uint8_t n);	//装订 #P 节点序列（NULL/0 = 清空）；返回是否合法
#endif

#endif
