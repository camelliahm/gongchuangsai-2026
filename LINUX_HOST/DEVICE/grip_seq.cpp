#include "grip_seq.h"

//夹持机构（上位机侧）：动作码代理。本文件不碰舵机、不推斜坡 ——
// 只把 grip_* 语义翻成一次性动作码，由 contract 打进下一帧 NAV；进度读 STAT 镜像

__IO Grip_t grip;	//夹持机构镜像 + 待发动作码

/**
 * @brief  镜像槽位与动作码槽位清零
 * @note   在 contract_Init() 中调用
 * @author camelliahm
 */
void grip_Init(void)
{
	grip.phase     = 0u;
	grip.busy      = 0u;
	grip.fault     = 0u;
	grip.loadCount = 0u;
	grip.pendAct   = 0u;
	grip.pendArg   = 0u;
}

/**
 * @brief  把 STAT 帧里的夹持状态刷进镜像
 * @param  phase F4 侧 GripPhase_t
 * @param  busy  1 = 动作序列进行中
 * @param  fault 1 = 本序列中断
 * @param  load  已完成的装载轮数
 * @author camelliahm
 */
void grip_Mirror(uint8_t phase, uint8_t busy, uint8_t fault, uint8_t load)
{
	grip.phase     = phase;
	grip.busy      = (busy != 0u) ? 1u : 0u;
	grip.fault     = (fault != 0u) ? 1u : 0u;
	grip.loadCount = load;
}

/**
 * @brief  登记一个待发动作码
 * @param  act ChassisCmd_t 的 0x30 段消息码
 * @param  arg 动作参数（槽位 1~3）
 * @retval true = 已登记；false = 上一条还没发出去
 * @note   只有一条待发槽：同一刻只允许一个动作在途，避免"装载 + 安全位"互相顶掉。
 *         两个例外允许顶替 —— SAFE 本身含"中止序列"，RESET 是计数与归位，
 *         越早生效越好；不让它们顶替会出现"只发了 ABORT、安全位丢掉"的残留姿态
 * @author camelliahm
 */
static bool grip_Request(uint8_t act, uint8_t arg)
{
	if (grip.pendAct != 0u)
	{
		if ((act != (uint8_t)CMD_GRIP_SAFE) && (act != (uint8_t)CMD_GRIP_RESET))
		{
			return false;
		}
	}

	grip.pendAct = act;
	grip.pendArg = arg;

	return true;
}

/**
 * @brief  中止动作序列
 * @author camelliahm
 */
void grip_Abort(void)
{
	(void)grip_Request((uint8_t)CMD_GRIP_ABORT, 0u);
}

/**
 * @brief  安全姿态：旋转 90° + 夹子张开 + 中止序列
 * @author camelliahm
 */
void grip_Safe(void)
{
	(void)grip_Request((uint8_t)CMD_GRIP_SAFE, 0u);
}

/**
 * @brief  跑一轮装载
 * @retval true = 已登记；false = 上一条动作尚未发出
 * @note   F4 侧的前置条件（READY/RUNNING、已标零、不忙）由段超时兜底，
 *         本侧拿不到拒绝原因，故不在此处判
 * @author camelliahm
 */
bool grip_LoadOnce(void)
{
	return grip_Request((uint8_t)CMD_GRIP_LOAD, 0u);
}

/**
 * @brief  从物料盘第 slot 槽取料放到车外
 * @param  slot 槽位 1~GRIP_TRAY_POS_NUM
 * @retval true = 已登记；false = 槽位越界或上一条动作尚未发出
 * @author camelliahm
 */
bool grip_UnloadOnce(uint8_t slot)
{
	if ((slot < 1u) || (slot > (uint8_t)GRIP_TRAY_POS_NUM))
	{
		return false;
	}

	return grip_Request((uint8_t)CMD_GRIP_UNLOAD, slot);
}

/**
 * @brief  码垛卸载
 * @param  slot 槽位 1~GRIP_TRAY_POS_NUM
 * @retval true = 已登记
 * @author camelliahm
 */
bool grip_StackOnce(uint8_t slot)
{
	if ((slot < 1u) || (slot > (uint8_t)GRIP_TRAY_POS_NUM))
	{
		return false;
	}

	return grip_Request((uint8_t)CMD_GRIP_STACK, slot);
}

/**
 * @brief  车外取料装回物料盘第 slot 槽
 * @param  slot 槽位 1~GRIP_TRAY_POS_NUM
 * @retval true = 已登记
 * @author camelliahm
 */
bool grip_ReloadOnce(uint8_t slot)
{
	if ((slot < 1u) || (slot > (uint8_t)GRIP_TRAY_POS_NUM))
	{
		return false;
	}

	return grip_Request((uint8_t)CMD_GRIP_RELOAD, slot);
}

/**
 * @brief  装载计数清零 + 物料盘归槽位一
 * @note   计数镜像同步清零：F4 的清零要等下一帧动作码到才生效，
 *         若不同步清，nav 会把旧计数当成本轮完成数重复记账
 * @author camelliahm
 */
void grip_ResetLoad(void)
{
	grip.loadCount = 0u;
	(void)grip_Request((uint8_t)CMD_GRIP_RESET, 0u);
}

/**
 * @brief  动作序列是否进行中
 * @author camelliahm
 */
bool grip_IsBusy(void)
{
	return (grip.busy != 0u) ? true : false;
}

/**
 * @brief  三轮是否已装满
 * @author camelliahm
 */
bool grip_AllLoaded(void)
{
	return (grip.loadCount >= (uint8_t)GRIP_LOAD_TOTAL) ? true : false;
}

/**
 * @brief  取一个待发动作码
 * @param  arg 输出：动作参数（槽位）
 * @retval 动作码；0 = 本拍无动作
 * @note   读取后即归 0 —— F4 侧按"动作码变化"触发一次，不归 0 会让同一动作重发
 * @author camelliahm
 */
uint8_t grip_TakeAction(uint8_t *arg)
{
	uint8_t act = grip.pendAct;

	if (arg != NULL)
	{
		*arg = grip.pendArg;
	}

	grip.pendAct = 0u;
	grip.pendArg = 0u;

	return act;
}
