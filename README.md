# STM32F407 CAN 底盘固件

四轮麦轮小车固件。主控 STM32F407VETx，FreeRTOS，通过 CAN1 与 Emm_V5 / ZDT（张大头）
步进闭环驱动器通信，并同时在该总线上接收上位机指令。

> 本文只讲**代码架构**：分层、模块契约、消息通路、状态机、协议、扩展落点。
> 代码注释只讲"这个函数干什么、参数怎么传、有什么坑"；模块定位、分层规则、扩展指引这类说明性内容写在这里。

---

## 0. 构建（唯一链路：arm-none-eabi-gcc + CMake）

Keil（ARMCC）与 EIDE（AC5）两条链路已于 2026-10-28 移除，工程只保留 GCC。

| 项 | 内容 |
| --- | --- |
| 配置 | 根目录 `CMakeLists.txt` + `CMakePresets.json` |
| 编译器 | arm-none-eabi-gcc（官方 Arm GNU Toolchain） |
| 产物 | `build-gcc/{Debug,Release}/`（elf / hex / bin / map / compile_commands.json） |

```bash
# Debug：-Og -g3 -gdwarf-2，日常开发与单步调试
cmake --preset debug   && cmake --build --preset debug
# Release：-Os，体积优先
cmake --preset release && cmake --build --preset release
```

VSCode 里 `Ctrl+Shift+B` 默认就是 `gcc: build (debug)`；任务面板另有
`gcc: configure (debug)`、`gcc: rebuild (debug)`、`gcc: build (release)`、`gcc: clean`、`gcc: flash (J-Link)`。

工具链默认取 `C:/Program Files (x86)/Arm/GNU Toolchain mingw-w64-i686-arm-none-eabi/bin`，
换机器或换系统用 `-DARM_TOOLCHAIN_DIR=<工具链 bin 目录>` 覆盖；Linux 下留空即从 PATH 查找。

CMake 侧的支撑文件都在 `cmake/`：`arm-none-eabi.cmake`（工具链）、`STM32F407VETx_FLASH.ld`（链接脚本）、
`startup_stm32f40_41xxx.S`（GCC 语法启动文件）、`syscalls.c`（newlib 裸机桩）、`flash.jlink`（J-Link 烧写脚本）。

三处容易踩的点：

- `-funsigned-char`：历史上 ARMCC 的 `char` 默认无符号、GCC 默认有符号。不加这条，`oled_font` 与字符串处理行为会变。
- `-lm` 必须走 `target_link_libraries`：放进 `target_link_options` 会排在目标文件之前，
  ld 单遍扫描时 `cosf`/`sinf` 尚未被引用，`libm` 成员不会被拉入 → `undefined reference`。
- 链接脚本**不能**保留 ST 模板的 `/DISCARD/ { libm.a(*) }`：那条会把整个 `libm` 丢掉，同样导致 `cosf` 未定义。

新增 `.c` 文件时只需加进 `CMakeLists.txt` 对应的 `*_SOURCES` 列表（`.h` 不用登记）。

IntelliSense 走 CMake 导出的 `build-gcc/Debug/compile_commands.json`，参数与真实编译一致；
若该文件不存在，先跑一次 `gcc: configure (debug)`。

---

## 1. 分层结构

| 文件 | 职责 | 不该放什么 |
| --- | --- | --- |
| `CONTRACT/contract.h` | **公共契约层**：消息码分段、地址宏、状态/事件枚举、`Chassis_t`、任务参数、`contract_*` 接口 | 各层私有类型与宏 |
| `CONTRACT/contract.c` | **状态机 + 系统级调度**：迁移表、`contract_OnEnter`、消息路由派发、三个任务体、控制环编排 | 任何控制算法 |
| `CONTRACT/oled.c/.h`<br>`CONTRACT/oled_font.h` | **显示层**：SSD1306 128x64 状态屏（软件 I2C，只读黑板，不参与控制） | 状态机迁移、任何控制逻辑 |
| `CONTRACT/PID_Mod.c/.h` | **通用算法层**：PID 控制器（外部移植，只引用不修改） | 状态机迁移、硬件访问 |
| `DEVICE/chassis_drive.c/.h` | **底盘驱动层**：四轮动作 / 反馈 / 看门狗 / 停稳判断 + 里程计 / 麦轮逆解 / 姿态环 | 状态机迁移、升降轴 |
| `DEVICE/lift_axis.c/.h` | **升降轴层**：T8 丝杆 + Emm_V5 步进闭环（CAN `0x05`）的指令下发、反馈解析、看门狗与到位判断 | 状态机迁移、底盘四轮 |
| `DEVICE/grip_seq.c/.h` | **夹持机构层**：旋转轴 / 夹子 / 车载物料盘三路舵机 + **装载 / 卸载 / 取回**三条动作序列（`GripPhase_t` 状态机） | 状态机迁移、底盘四轮 |
| `DEVICE/input.c/.h` | **输入汇聚层**：三条串口的硬件配置、DMA 与字节管道（USART1 视觉1 / USART3 视觉2 / USART2 串口屏）+ **摁键（自启动，板内自举的唯一入口）** | 帧解析、执行机构、状态机迁移 |
| `DEVICE/vision.c/.h` | **视觉层**：两个视觉模块的帧解析（同一种匿名协议精简帧；视觉1 用 `0xF5` 报物块颜色 + 对准相对距离，视觉2 用 `0xF3` / `0xF4`） | 串口硬件、执行机构、状态机迁移 |
| `DEVICE/servo.c/.h` | **执行机构（PWM）**：3 路 50Hz 舵机（TIM3 CH1/CH2/CH3 = PC6/PC7/PC8）；**角度语义由 `grip_seq.c` 的夹持机构定义**（CH1 = 旋转轴、CH2 = 夹子、CH3 = 车载物料盘）；量程按通道给（CH1 旋转轴 / CH3 物料盘是 270° 舵机，CH2 夹子是 180°） | 状态机迁移、底盘四轮、舵机角度语义 |
| `APP_LOG/nav.c/.h` | **编排层（任务层）· 调度与入口**：航段序列驱动、段起点与判据复位、超时重试、对外接口（引擎部分） | 段内控制律、地图数据 |
| `APP_LOG/nav_priv.h` | **nav 内部头**：`s_nav` 状态结构、内部宏、跨文件函数原型（仅供 `nav*.c` 使用） | 对外接口（在 `nav.h`） |
| `APP_LOG/nav_seg.c` | **编排层 · 航段实现**：平移 / 横移到位判据、对准段、装载段、取放段 | 状态机迁移、地图数据 |
| `APP_LOG/nav_align.c` | **编排层 · 对准与挑色**：视觉1 闭环对准、任务码解析、目标色 / 位号查询 | 状态机迁移、直接下发 CAN |
| `APP_LOG/nav_util.c` | **编排层 · 工具与读接口**：角度折算、绝对值、`nav_Load` / `nav_GetState` / `nav_GetStats` / `nav_GetTaskCode` 等只读接口 | 控制律、状态迁移 |
| `APP_LOG/nav_geom.h` | **场地几何常量**：区域位置与尺寸、停靠点、车体尺寸、位号步距、航段速度（纯宏，供路线表与走廊图共用） | 任何逻辑代码、类型定义 |
| `APP_LOG/nav_map.h` | **默认路线表**：初赛全程 `s_defaultMap[]` + `NAV_SEG_HOP` 的段值编码（纯数据，无逻辑） | 任何逻辑代码、里程计状态 |
| `APP_LOG/nav_path.c/.h` | **走廊图与找路**：10 节点 13 边的可行驶图（S 节点按抽签装订）、带转向等效里程的最短路（遇障后按堵边位图重找） | 车体动作与航段展开（在 `nav.c`） |
| `APP_LOG/avoid.c/.h` | **避障层**：只把视觉2 的 `0xF3` 折成「是否有障碍 + 横向偏移 + 纵向距离」，**不产生速度**；让行与换路由 `nav` 的遇障接管负责 | 状态机迁移、航段序列、直接下发 CAN |
| `IFACE/auxiliary.c/.h` | **辅助机构接入层**：对上层只暴露 `aux_Init()` / `aux_HandleCmd()` / `aux_Step()` 三个入口，对内聚合 `DEVICE/` 下机构层；`CFG_HOST_CAN_ENABLED` 的指令闸门也在此 | 状态机迁移、底盘四轮 |
| `IFACE/screen.c/.h` | **串口屏协议层**：TJC（淘晶驰）"ASCII 指令 + `FF FF FF`"的组帧、发送与事件解析；USART2 硬件配置在 `input.c` | 其他串口通道、状态机迁移 |

> **目录约定**：自研代码按四层分目录 —— `CONTRACT/`（契约 / 调度 / 显示 / 通用算法）、`DEVICE/`（硬件抽象与机构执行）、
> `APP_LOG/`（应用决策，即虚拟上位机 `nav` / 避障层 `avoid`）、`IFACE/`（接入与人机：`auxiliary` / `screen`）。
> `APP/` 只保留 `main.c` 与 ST 模板（`stm32f4xx_conf.h`、`stm32f4xx_it.c/.h`）。

三层之间**不直接互相调用**，通过两条通道交互：

- **向上报事件**：`contract_PostEvent(EV_FAULT, ...)` 投给状态机
- **向下读状态**：只读 `chassis.state`

---

## 2. 模块间通信：模拟 ROS 方案

**一句话：用「消息」连接模块，而不是用函数调用。**

这不是要把 ROS 搬进单片机，而是把「**统一接口形状 + 一张注册表**」定为新增模块的标准接入方式。
目的只有两个：**加模块不用改已有模块；多人可以按冻结的契约并行开发。**

> **现状**：接口形状、**路由注册表**（L2）与**编排层 `nav`** 均已就位，`nav` 已接入控制环。

### 2.1 五个要素

| 要素 | 内容 | 现状 |
| --- | --- | --- |
| **契约** | 地址宏、消息码枚举、消息结构体 —— 集中在 `CONTRACT/contract.h` | 已有 |
| **节点** | 每个机构 = 一个 `xxx_HandleCmd()` + 一个 `xxx_Step()`，**不新开任务** | 已有（`auxiliary.c` 的 `aux_HandleCmd()` / `aux_Step()` 就是这个形状） |
| **路由** | 一张 `{ 消息码段 → handler }` 注册表 | **已有**（`contract.c` 的 `s_routeTable[]`，`contract_HandleCmd()` 按段查表派发） |
| **黑板** | 全局 `chassis` 结构体：编排层写目标，模块写状态 | 已有 |
| **编排** | 任务层 `nav`：决定机构的组合与先后顺序 | **已建**（已接入控制环） |

### 2.2 消息码分段

沿用现有功能码（在代码与本节中统一称"消息码"），但**按段划分归属**：

| 段 | 归属 |
| --- | --- |
| `0x00` ~ `0x0F` | 系统（`CMD_ENABLE` / `CMD_START` / `CMD_STOP` / `CMD_ESTOP` / `CMD_CLEAR_FAULT`） |
| `0x10` ~ `0x1F` | 底盘（`CMD_SET_VEL`） |
| `0x20` ~ `0x2F` | 升降轴（`CMD_LIFT_*`） |
| `0x30` ~ `0x3F` | 夹持机构（`CMD_GRIP_*`，走舵机） |
| `0x40` ~ `0x4F` | 任务层 / 地图（规划） |
| `0x50` ~ `0x5F` | 视觉 / 二维码（规划） |

分段的意义：新模块申请一个段就不会与别人撞码；路由表按段匹配，一张表即可路由到所有模块。

### 2.3 投递：双模，同步为主

| 场景 | 机制 | 延迟量级 |
| --- | --- | --- |
| 同任务、同控制周期内 | **同步派发**（直接调用 handler） | 亚微秒 |
| 跨执行上下文（CAN 接收任务 → 状态机任务） | **RTOS 队列** | 见下 |

**为什么这里的异步队列几乎不慢**（这是"能不能用异步"的依据）：

- 载荷只有几个字节，`xQueueSend` 的拷贝成本是几十个周期；
- 本工程所有投递都是"高优先级 → 低优先级"（`CAN_RX`(3)→`STATE`(2)、`CTRL`(4)→`STATE`(2)），
  `xQueueSend` **不会**触发立即切换；
- 因此延迟上界是 **发送方本周期的剩余执行时间**，而不是 1 个 tick（1 ms）：
  `CAN_RX` 投完立刻回去阻塞 → 几十 µs；`CTRL` 投完跑完本周期 → 百 µs 量级；
- 即便退到最坏的 1 个 tick，**事件层是低频语义事件**（`EV_ENABLE` / `EV_FAULT` / `EV_ARRIVED`），
  1 ms 抖动无害 —— 它**不落在 5 ms 控制环的数据通路上**。

> 结论：**异步不是需要回避的成本**。但仍建议"同步为主"——同步可以直接读调用栈调试，
> 异步只在"跨越执行上下文"这一种情况下才别无选择。

### 2.4 六条边界

1. **总线只传请求，不绕过安全闸门。** handler 可以拒绝请求；"允不允许动"始终由状态机决定
   （`CMD_SET_VEL` 被 `RUNNING` 闸住就是范例）。
2. **不新增任务。** 一个控制任务按序 tick 各机构 —— `contract_ControlStep()` 已经是这个形状。
   16 KB 堆撑不住 N 个机构各一个任务。
3. **同步派发必须同一拍内处理完**，不许留待下一拍。
4. **持续状态走黑板，不走消息。** 位姿、位置、电机状态这类"随时可读"的量放结构体；
   消息只承载"瞬时意图"。混用会让队列要么丢帧、要么被状态刷新刷爆。
5. **消息载荷用结构体，不用裸字节。** CAN 帧在入口解析/校验后转成结构体再派发，
   让编译器帮忙查参数错误。
6. **不做动态分配。** 消息是定长副本、值传递，不存在"谁申请谁释放"的问题。

### 2.5 新增模块的四个动作

1. **申请消息码** —— 在对应段里加一个枚举（`contract.h`）
2. **实现 handler + step** —— `xxx_HandleCmd()` / `xxx_Step()`，**新建设备模块文件**（`DEVICE/` 下），再由 `IFACE/auxiliary.c` 这类接入层聚合
3. **注册到路由表** —— 在 `contract.c` 的 `s_routeTable[]` 加一行（段基址 + 段掩码 + 该模块的 handler）；不属于任何已注册段的消息会被忽略并累加 `chassis.evtIgnored`
4. **在 `contract_OnEnter()` 登记状态动作** —— IDLE 失能、FAULT/ESTOP 安全停
   （**与接口无关，这一步一直都要做**）

### 2.6 收益与代价（如实）

**收益**

- 新增模块**不改已有模块**：加一行注册，而不是改一处 `switch` / `else if`；
- **多人可并行**：冻结契约后各自实现自己的 handler，互不阻塞；
- 接口形状统一，新人看一个例子就能照做。

**代价**

- 调试路径变长：调用栈多跨一层派发器；
- 跨任务的那部分时序不可复现（同步部分不受影响）；
- **注册表要维护**：漏注册 = 模块静默不响应 —— 建议注册表带计数校验或逐个断言；
- 若用裸字节传参会丢失编译期类型检查 —— 因此第 5 条边界要求用结构体。

> **诚实的边界**：这套方案买到的便利集中在「**加模块**」和「**多人分工**」，
> 它不会让单个模块的调试变简单，也不会提升运行时性能。

### 2.7 与真 ROS 的差别（划清边界）

| | 真 ROS / ROS 2 | 本方案 |
| --- | --- | --- |
| 传输 | DDS over UDP | 直接函数调用 + 少量 RTOS 队列 |
| 节点发现 | 运行期动态发现 | 编译期静态注册 |
| 序列化 | IDL 生成 | 不需要（同一地址空间） |
| 跨节点 | 支持多机 | 仅单芯片 |
| 服务 / RPC | 有 | 无 |

**所以本方案的本质是"统一接口形状 + 一张注册表"，不是"把 ROS 搬进单片机"。**

### 2.8 演进路线

| 级 | 内容 | 触发条件 / 状态 |
| --- | --- | --- |
| L1 | 接口形状（handler + step） | 已具备 —— 每个机构一个 handler 一个周期函数 |
| L2 | 注册表 + 同步派发 | **现状** —— `s_routeTable[]` 已建（系统 / 底盘 / 升降轴 / 夹持机构 **4 段**，全部指向已有模块） |
| L3 | 异步主题（队列 + 多订阅者） | 出现真正的多对多（如视觉反过来订阅底盘位姿做闭环） |

---

## 3. 启动与任务

`main()` 只做两件事：集中初始化 + 启动调度器，不含业务逻辑。

```
ALL_Init()            ① 全部初始化（顺序见下表）
vTaskStartScheduler() ② 启动调度器（不返回）
```

`ALL_Init()` 内部按依赖顺序展开：

| 序 | 调用 | 作用 |
| --- | --- | --- |
| 1 | `board_init()` | 硬件初始化（NVIC、时钟、GPIO、CAN） |
| 2 | `servo_Init()` | 三路舵机 PWM（TIM3 CH1~CH3）— 三路语义都已由夹持机构下发（旋转轴 / 夹子 / 车载物料盘） |
| 3 | `input_Init()` | 三条串口（USART1 视觉1 / USART3 视觉2 / USART2 串口屏）+ 摁键 GPIO；**只配硬件与字节管道，不做任何帧解析** — 三条通道的解析都已接入（`vision1_Step()` / `vision_Step()` / `screen_Step()`） |
| 4 | `vision_Init()` | 视觉 1 / 2 的帧槽位与组帧状态归零（须在 `input_Init()` 之后） |
| 5 | `screen_Init()` | 串口屏上报事件槽位与收帧状态归零（USART2 硬件在 `input_Init()`） |
| 6 | `oled_Init()` | OLED 状态屏（软件 I2C）；周期刷新由 STATE 任务调 `oled_Step()` |
| 7 | `nav_Init()` | 编排层：装载默认地图，不自动启动（启动由进入 RUNNING 触发） |
| 8 | `can_RtosInit()` | 建 CAN 接收队列 + 发送互斥锁 |
| 9 | `contract_Init()` | 建事件队列 → `chassis_DriveInit()` + `aux_Init()` + `avoid_Init()` |
| 10 | `App_TaskCreate()` | 按任务表 `s_tasks[]` 建任务 |

第 1 项须最先执行 —— 后序模块的时钟与 GPIO 由它打开；第 8~10 项须在建任务之前
—— 任务一起来就立刻用队列和互斥锁。

| 任务 | 优先级 | 栈（字） | 入口 | 职责 |
| --- | --- | --- | --- | --- |
| `CTRL` | 4 | 512 | `contract_CtrlTask` | 5 ms 绝对节拍，每拍调 `contract_ControlStep()` |
| `CAN_RX` | 3 | 256 | `contract_CanRecvTask` | 阻塞 `can_RecvFrame()` 取帧 → `contract_HandleFrame()` 分流 |
| `STATE` | 2 | 256 | `contract_StateTask` | 带超时等事件 → `contract_Step()` 查表迁移；超时走 `contract_UiStep()` 刷屏 + `oled_Step()` 刷状态页（本任务兼作低速后台） |

急停为什么快：`CAN_RX` 优先级高于 `STATE`，帧一到就抢占运行，投完事件 `STATE`
立即就绪；`CTRL` 每 5 ms 只占极短时间。最坏等待 = 一次控制脉冲（几十 µs 量级）。

控制环周期定 5 ms（200 Hz）而非 1 ms：四轮闭环在驱动器内部完成，MCU 无需高频闭合；
且 1 ms × 4 台电机 = 4000 帧/s，已超出 500 kbit/s 总线约 3817 帧/s 的物理上限。
**改周期必须同步重算总线负载并重新整定 PID。**

---

## 4. CAN 地址分配

遵循 ZDT 帧布局：`ExtId[28:8]` = 地址，`ExtId[7:0]` = 包序号。

| 地址 | 归属 | 处理 |
| --- | --- | --- |
| `0x01` ~ `0x04` | 四台 Emm_V5 驱动器（麦轮） | `chassis_HandleFeedback()`，更新电机槽位 |
| `0x05` | 升降轴驱动器（丝杆） | `aux_HandleLiftFeedback()` |
| `0xFE` | 本机（上位机发给底盘的指令帧） | `contract_HandleCmd()` |
| `0x00` | ZDT **广播地址** | **禁止占用**，收到一律忽略 |
| 其它 | 无关帧 | 忽略 |

> **本表只描述"挂在 CAN1 上"的设备。** 目前只有步进类（四轮 + 升降丝杆）走 CAN。
> 后续若新增非 CAN 机构（PWM / GPIO / 串口），不占这里的地址，也不进
> `contract_HandleFrame()` 的分流。

**升降轴为什么挂在同一条总线上**：四轮下发 800 帧/s + 反馈 200 帧/s，加升降轴约
225 帧/s，合计约 1225 帧/s ≈ 32%，远低于物理上限，无需第二路 CAN 分流。上 CAN2 要改
`can.c` 里全部硬编码的 `CAN1`、划分过滤器 bank、加第二路收发器与终端电阻，收益仅为
"物理隔离"，不划算。**若日后升降大功率动作导致总线误码（观察 `can_TxDropCount` 异常
增长），再考虑拆分独立总线。**

> **发送邮箱只有 3 个，四台连发必须等邮箱腾出、并等前一帧真正上线**：四轮的下发一律是
> `for 4 台` 零间隔连发（使能 / 上报配置 / 零速 / 速度）。500 kbit/s 下单帧扩展帧约 **220 µs**，
> 几微秒跑完的循环必然丢掉尾部几条 —— 曾表现为"进 READY 后只有两台电机有反馈、
> `can_TxDropCount` 持续增长"。
>
> `can_TransmitFrame()` 因此分两步等：① 邮箱满时等 `CAN_TX_MAILBOX_WAIT_US`（2 ms）重试，
> 等不到才 `can_TxDropCount++` 丢弃；② 装入后再轮询该邮箱直到非 `Pending`，
> **保证前一帧真的发上总线才发下一帧**（邮箱腾空只表示帧已搬进移位寄存器，不代表已上线）。
> 帧间隔由此等于实际总线时间，驱动器才有解析余量，不再被连续帧冲击。
>
> ⚠ **超时一律按 DWT 周期计数换算成微秒**（`can_ElapsedUs()`），不用空转次数。
> 用"循环次数当超时"会随优化级别漂移：同一份代码在 `-O0` 与 `-Os` 下实际等待时长可差 3~5 倍，
> 导致 Debug 判"发送成功"、Release 判"失败"。
> DWT 不可用时退化为固定比例粗延时并保留 `CAN_TX_LOOP_GUARD` 循环上限兜底。
>
> 副作用是 `chassis_SendWheelVel()` 每 5 ms 会忙等约 0.9 ms（4 × 220 µs），
> 进 READY 时的 8 条连发约 1.8 ms（在 STATE 任务，不占 5 ms 控制环）。
> 无节点应答的帧因 `CAN_NART = ENABLE` 立即判失败、不重传，等待时间不额外增加，
> 失败次数记入 `can_TxAckFailCount`（仅调试器观察，不上屏）。
>
> ⚠ **`can_TxAckFailCount` 不能用来判断"某个地址有没有电机"**：CAN 的 ACK 槽由任何
> 正确接收该帧的节点拉低，与该帧 ID 是否被它接受无关（ISO 11898-1）。只要总线上还有
> 一台电机，发往任意地址的帧都会被 ACK。判断某台在不在，只能看它是否回了数据帧
> （`chassisMotor[i].online` / `rxCount`）。
>
> **一次性命令另加处理余量**：使能 / 断使能 / 急停 / 上报配置在每帧发完后
> 再等 `CAN_CMD_GAP_US`（500 µs），由 `can_SetTxGapUs()` 在批量下发前后配对设置。
> 原因是"帧发上总线"不等于"驱动器处理完这条命令"，连续命令仍会被固件丢弃。
> 周期速度帧必须保持余量为 0，否则 4 条 × 500 µs 会撑破 5 ms 控制环。

### 消息码表（`Data[0]` = 消息码，`Data[1..]` = 参数；即原"上位机指令功能码"）

| 功能码 | 名称 | 参数 | 效果 |
| --- | --- | --- | --- |
| `0x01` | `CMD_ENABLE` | 无 | IDLE → READY |
| `0x02` | `CMD_DISABLE` | 无 | 任意 → IDLE |
| `0x03` | `CMD_START` | 无 | READY → RUNNING |
| `0x04` | `CMD_STOP` | 无 | RUNNING → BRAKING |
| `0x05` | `CMD_ESTOP` | 无 | 任意 → ESTOP（最高优先） |
| `0x06` | `CMD_CLEAR_FAULT` | 无 | FAULT → READY；ESTOP → IDLE |
| `0x10` | `CMD_SET_VEL` | `vx, vy, w` 各 int16 大端（6 字节，DLC ≥ 7） | 仅 RUNNING 下生效 |
| `0x20` | `CMD_LIFT_POS` | 见下 | 升降轴相对位移（**脉冲**单位，单帧上限 ≈ 41 mm） |
| `0x22` | `CMD_LIFT_STOP` | 无 | 立即停止升降轴 |
| `0x23` | `CMD_LIFT_SETZERO` | 无 | 当前位置清零（需先卸负载） |
| `0x24` | `CMD_LIFT_CLEARF` | 无 | 解除升降轴堵转保护 |
| `0x25` | `CMD_LIFT_MM` | 同 `0x20`，位移量单位换成 **0.1 mm** | **推荐上位机用这条**：单帧可到 6553.5 mm，目标高度自动夹到行程内 |
| `0x30` | `CMD_GRIP_LOAD` | 无 | 跑一轮装载（取料 → 转 225° → 落盘 → 回 135°）；前置条件见下 |
| `0x31` | `CMD_GRIP_ABORT` | 无 | 中止装载动作序列（保持当前姿态）；任何状态受理 |
| `0x32` | `CMD_GRIP_SAFE` | 无 | 安全姿态（旋转 135° + 夹子张开 + 中止序列）；任何状态受理 |
| `0x33` / `0x34` | `CMD_GRIP_OPEN` / `CMD_GRIP_CLOSE` | 无 | 夹子张开 / 夹紧（标定用） |
| `0x35` / `0x36` / `0x37` | `CMD_GRIP_ROTPICK` / `ROTPLACE` / `ROTSAFE` | 无 | 旋转轴 → 取料位(45°) / 落盘位(225°) / 安全位(135°)（标定用） |

> 夹持机构的**非安全指令只在 READY / RUNNING 下受理**（`0x31` / `0x32` 除外），
> 与升降轴同一条闸门；`CMD_GRIP_LOAD` 另需 `lift.homed = 1`，否则拒绝并计入 `evtIgnored`。

`CMD_LIFT_POS`(0x20) / `CMD_LIFT_MM`(0x25) 帧格式（DLC = 9，单帧塞满，无需分包）：

```
Data[0]     功能码 0x20 / 0x25
Data[1]     方向：0 = 上升(正)  1 = 下降(负)
Data[2..3]  位移量（uint16 大端）
            0x20 → 单位「脉冲」；0x25 → 单位「0.1 mm」(120 = 12.0 mm)
Data[4..5]  速度（RPM，uint16 大端）
Data[6]     加速度（0-255，0 = 直接启动）
Data[7]     保留填 0
```

位移量是**相对当前位置**而非绝对位置 —— 这样 8 字节恰好塞进单帧，避开
`Emm_V5` 多包分包的字节序风险。

> **⚠ 为什么要有 0x25**：导程 2 mm + 16 细分 = 1600 脉冲/mm，`0x20` 的 uint16
> 脉冲字段单帧最多 `65535` 脉冲 ≈ **41 mm**，走满行程要连发好几条。`0x25` 把单位
> 换成 0.1 mm，一次到位。

**C 侧控制接口**（`DEVICE/lift_axis.c`，两套并存）：

| 函数 | 单位 | 说明 |
| --- | --- | --- |
| `lift_MoveToMM(mm, vel, acc)` | mm | 升降到绝对高度（0 = 原点，向上为正），目标夹到 `[0, LIFT_STROKE_MM]` |
| `lift_MoveByMM(deltaMM, vel, acc)` | mm | 相对当前高度升降（正升 / 负降） |
| `lift_GetHeightMM()` | mm | 读当前高度 |
| `lift_MoveTo(clk, dir, vel, acc)` / `lift_MoveBy(delta, vel, acc)` | 脉冲 | 底层接口，mm 接口内部换算后转调它们 |

### 升降轴参数与换算（`lift_axis.h`）

| 字段 / 宏 | 含义 |
| --- | --- |
| `lift.online` | 反馈未超时（`LIFT_FB_TIMEOUT_MS = 200 ms`） |
| `lift.homed` | 零点基准已建立（上电自动标零或人工 `lift_SetZero()`） |
| `lift.moving` | 已下发位置指令且尚未判到位 |
| `lift.pos` / `lift.target` | 实时位置 / 目标位置（`int32_t`，脉冲，**有符号**） |
| `LIFT_FB_PERIOD_MS = 50` | 位置上报周期（比四轮慢，丝杆响应本就慢，省带宽） |
| `LIFT_BOOT_ZERO_MS = 1500` | **上电自动标零延时**：等驱动器上电稳定后把当前位置记为 0，即零点 |
| `LIFT_SCREW_LEAD_MM = 2.0f`（**已实测确认**）/ `LIFT_SCREW_MICROSTEP = 16`（**占位**）/ `LIFT_SCREW_STEP_PER_REV = 200` | T8 丝杆规格：导程 **2 mm/圈**、驱动器细分、整步数/圈 |
| `LIFT_PULSE_PER_MM` | = `200 × 细分 / 导程` = `200 × 16 / 2` = **1600 脉冲/mm** |
| `LIFT_MM_TO_PULSE(mm)` / `LIFT_PULSE_TO_MM(clk)` | mm ↔ 脉冲 换算宏（四舍五入到整脉冲） |
| `LIFT_RPM_TO_MMPS(rpm)` / `LIFT_MMPS_TO_RPM(mmps)` | RPM ↔ 直线速度(mm/s)：`mm/s = RPM / 60 × 导程`。默认 300 RPM = 10 mm/s |
| `LIFT_STROKE_MM = 300.0f` | 丝杆有效行程(mm)，**⚠ 占位待实测**；mm 接口会把目标高度夹到 `[0, 行程]` |
| `LIFT_ARRIVE_LEN_MM = 0.05` / `LIFT_ARRIVE_WINDOW` | 到位窗口：先给物理位移(mm)，再 × `LIFT_PULSE_PER_MM` 换算成脉冲（= **80**） |
| `LIFT_ARRIVE_VEL_TH = 30` / `LIFT_ARRIVE_HOLD_MS = 200` | 到位判据：转速阈值(RPM) + 持续时长 |

- 速度想按 mm/s 给，用 `LIFT_MMPS_TO_RPM(10)` 换算（导程 2 mm 时 10 mm/s = 300 RPM）。
- **夹行程只在 `homed = 1` 之后才有意义**——未标零时零点不在行程最低点。
  `homed` 由 `lift_BootZero()` 在上电 1.5 s 后自动置 1（`lift_Init()` 里先置 0，
  到点发 `Emm_V5_Reset_CurPos_To_Zero` 清零）。现场发现零点不对时，手动模式下 **PE4+PE5 同按 2 s** 重标。
- 对外接口（均在 `lift_axis.h` 声明，内部统一用 `can_TxLock/Unlock` 包住发送）：
  `lift_SetEnable()`、`lift_EnableFeedback()`、`lift_ClearOnline()`、`lift_MoveTo()`、`lift_MoveBy()`、
  `lift_MoveToMM()`、`lift_MoveByMM()`、`lift_GetHeightMM()`、`lift_Home()`、`lift_StopNow()`、
  `lift_SetZero()`、`lift_ClearClog()`、`lift_IsMoving()`。

### 夹持机构（`grip_seq.c`，旋转轴 + 夹子 + 车载物料盘）

**无水平伸缩机构**：水平那一维没有机构可挂，只能由**底盘全向移动 + 视觉1 距离闭环**代偿
（落在编排层的对准段）；机构侧只有**升降**（复用升降轴）与**180° 旋转**两个自由度。

| 项 | 取值 / 说明 |
| --- | --- |
| 旋转轴 | `servo_SetAngle(0, …)` = TIM3 **CH1**（PC6） |
| 夹子 | `servo_SetAngle(1, …)` = TIM3 **CH2**（PC7） |
| 端点角 | `GRIP_ROT_PICK_DEG = 45°`（取料位，朝原料区）、`GRIP_ROT_PLACE_DEG = 225°`（落盘位，朝车上物料盘）；270° 舵机上下各留 45° 余量 |
| 安全位 | `GRIP_ROT_SAFE_DEG = 135°`（270° 舵机中点，两工位中间）——上电姿态与**急停 / 故障 / IDLE 姿态** |
| 斜坡 | 两轴**都必须限速**：`grip_RotTo()` / `grip_TrayTo()` 只记目标，`rot_Step()` / `tray_Step()` 每控制周期各逼近一步（`GRIP_ROT_SLEW_DEG` / `GRIP_TRAY_SLEW_DEG`，占位 1.0°/周期 → 180° 约 0.9 s），**不可一次给大目标差** |
| 车载物料盘 | `servo_SetAngle(2, …)` = TIM3 **CH3**（PC8），**270° 舵机** —— 量程按通道单独标定（`servo.h` 的 `SERVO_*_CH3`），否则 180° 槽位正好顶在默认量程边界 |
| 三个槽位 | `GRIP_TRAY_POS1/2/3_DEG = 0° / 90° / 180°`（每档 90°）；**槽位角即指令角**，机械上把槽位 k 装成该角正对落料点 —— 任务码顺序第 k 位就落进槽位 k |
| 上电姿态 | `servo_Init()` 按通道给初始角：CH1 旋转轴 135°（安全位）、CH2 夹子 10°（张开）、CH3 物料盘 90°（槽位二）—— 与 `grip_Init()` / `grip_Safe()` 一致，上电不再先摆到 45° |
| 换批复位 | 装满 `GRIP_LOAD_TOTAL` 轮后自动转回位置一（`GRIP_TRAY_HOME` 阶段）；装载段入口的 `grip_ResetLoad()` 也会顺带归位 |

**一轮装载动作序列**（`grip_LoadOnce()` 启动，`grip_Step()` 由 `aux_Step()` 每 5 ms 推进）：

```
旋转→取料位(45°)  下降→抓取高度  夹紧  抬起→安全高度
   → 旋转→落盘位(225°) ‖ 物料盘→本轮槽位   下降→落盘高度  松开  升高让开料盘  旋转→安全位(135°)
   （第 3 轮装完再多一步：物料盘→位置一）
```

- 每个升降阶段等 `lift_IsMoving()` 归零，每个旋转阶段等角度进入 `GRIP_ROT_TOL_DEG`，
  **两者都有超时兜底**（`GRIP_MOVE_TIMEOUT_MS` / `GRIP_ROT_TIMEOUT_MS`），超时置 `grip.fault` 并中止。
- **落盘旋转是两轴并行**：进入该阶段时旋转轴与物料盘**同时起步**，各自按自己的斜坡逼近；
  该阶段的判据要求**两轴都到位**才允许下降放料。
- **物料盘不在 `grip_Safe()` 内**：盘上可能已有物料，急停时转动会把它们甩出去，故安全姿态只动旋转轴与夹子。
- 一轮结束 `grip.loadCount++`；**共 `GRIP_LOAD_TOTAL = 3` 轮**，全部完成才 `grip_AllLoaded()`。
- 每轮都回到安全位（135°），下一轮从 135° 再回取料位 —— 与"车停原处、每轮视觉微调后取"一致。
- **序列 ≠ 编排**：本层只管机构动作，不含底盘移动，也不判断"什么时候该装"；
  对准与"三轮何时结束"由编排层的 `NAV_SEG_ALIGN` / `NAV_SEG_LOAD` 决定（见 §6）。

**卸载 / 取回动作序列**（`grip_UnloadOnce(slot)` / `grip_ReloadOnce(slot)`）：

| 序列 | 方向 | 动作链 |
| --- | --- | --- |
| 卸载 | 物料盘 → 车外目标区 | 转车内位(225°) ‖ 物料盘→槽位 → 下降→槽内高度 → 夹紧 → 抬升 → 转车外位(45°) → 下降→放置高度 → 松开 → 抬升 → 回安全位 |
| 取回 | 车外目标区 → 物料盘 | **与装载同向、复用装载的阶段**：转车外位(45°) → 下降→圆环取料高度 → 夹紧 → 抬升 → 转车内位(225°) ‖ 物料盘→槽位 → 下降→落盘高度 → 松开 → 抬升 → 回安全位 |

- 两者都**复用 45° / 225° 两个端点角**，只是角色对调（45° = 车外、225° = 车内）。
- **取回复用装载阶段**，与装载只差两点：**抓取高度**（`GRIP_H_R_PICK_MM` 地面圆环 ≠
  `GRIP_H_PICK_MM` 原料区转盘）与**完成动作**（取回是一次性的，不计 `grip.loadCount`）。
  为此装载阶段被参数化：`GRIP_LOWER_PICK` 用 `Grip_t.pickH`，`GRIP_ROT_PLACE` 用 `Grip_t.traySlot`，
  收尾按 `Grip_t.seqLoad` 分流（`= 0` 即取回，直接 `grip_Abort()`）。
- **车停在哪由编排层负责**：物料盘只能把槽位转到同一个落料点，覆盖不了间距 150 mm 的三个圆环，
  故"每放一个 → 横移一段"由 `nav` 的平移段表达，本层只管一次取放（与装载侧分工一致）。

| 对外接口 | 说明 |
| --- | --- |
| `grip_LoadOnce()` | 启动一轮装载；状态不符 / 序列忙 / **升降轴未标零**都返回 false |
| `grip_UnloadOnce(slot)` | 启动一次卸载（物料盘第 slot 槽 → 车外）；前置条件同上，另加 slot 越界检查 |
| `grip_ReloadOnce(slot)` | 启动一次取回（车外 → 物料盘第 slot 槽）；前置条件同 `grip_UnloadOnce()` |
| `grip_Safe()` | 安全姿态：旋转 90° + 夹子张开 + 中止序列（`contract_OnEnter()` 调用） |
| `grip_Abort()` / `grip_RotTo()` / `grip_SetJaw()` | 中止序列 / 设旋转目标角 / 夹子开合 |
| `grip_TrayTo()` / `grip_TrayHome()` | 物料盘转到第 pos 个槽位（1~3）/ 回位置一 |
| `grip_ResetLoad()` | 装载计数清零（**每批装载开始必须调**，否则装载段秒过） |
| `grip_IsBusy()` / `grip_AllLoaded()` | 序列进行中 / 三轮是否装完（由 `nav_LoadStep()` 调用） |

> ⚠ **占位值待实测**：`GRIP_H_PICK_MM` / `GRIP_H_PLACE_MM` / `GRIP_H_SAFE_MM`（三个高度）、
> `GRIP_JAW_OPEN_DEG` / `GRIP_JAW_CLOSE_DEG`（夹子开合角）、`GRIP_ROT_SLEW_DEG` / `GRIP_TRAY_SLEW_DEG`（两条斜坡速率）、
> `GRIP_JAW_SETTLE_MS`（夹子动作等待）、`GRIP_TRAY_POS1/2/3_DEG`（槽位角，须按实车落料点核对）、
> `SERVO_PULSE_MIN/MAX_US_CH1` / `_CH3`（两路 270° 舵机的脉宽量程）。

---

## 5. 状态机

六个状态：`IDLE` / `READY` / `RUNNING` / `BRAKING` / `FAULT` / `ESTOP`。
纯数据驱动，迁移规则在 `contract.c` 的 `s_transTable[]`。

| 当前状态 | 事件 | 目标状态 |
| --- | --- | --- |
| IDLE | `EV_ENABLE` | READY |
| READY | `EV_START` | RUNNING |
| READY | `EV_DISABLE` | IDLE |
| READY | `EV_FAULT` | FAULT |
| RUNNING | `EV_STOP` | BRAKING |
| RUNNING | `EV_FAULT` | FAULT |
| RUNNING | `EV_DISABLE` | IDLE |
| BRAKING | `EV_ARRIVED` | READY |
| BRAKING | `EV_FAULT` | FAULT |
| BRAKING | `EV_DISABLE` | IDLE |
| FAULT | `EV_CLEAR_FAULT` | READY |
| FAULT | `EV_DISABLE` | IDLE |
| ESTOP | `EV_CLEAR_FAULT` | IDLE |

规则：

- **`EV_ESTOP` 不在表里**。它在 `contract_Step()` 查表之前单独拦截，任何非 ESTOP
  状态一律直接进 ESTOP。
- **三个监视态（READY / RUNNING / BRAKING）都保留 `EV_FAULT` 出口** —— 表项留着是为了
  后门或将来新增的故障源能进 `FAULT`；但四个轮子的看门狗只在 `RUNNING` / `BRAKING` 下投递它。
- `READY` 下四轮看门狗**只刷新在线标志、不投事件**：`READY` 是启动前的确认窗口，缺台时
  车要能停在原地让人接线重试，不能一掉线就锁进 `FAULT`。缺台的启动请求由
  `contract_Step()` 在查表前拦下（见下方「启动前置」）。
- `EV_ARRIVED` / `EV_FAULT` 是**内部事件**，由停稳判断与看门狗投递，上位机指令不产生它们。
- **`EV_ENABLE` / `EV_START` 有两个来源**：板内摁键（自启动，见 §6「摁键自启动」）与 CAN 后门
  （`CMD_ENABLE` / `CMD_START`）。摁键只在 `IDLE` / `READY` 下受理，**不改变本表的迁移规则**。
- 表里没有的组合 = "该状态不接受此事件"，被忽略并累加 `chassis.evtIgnored`（调试可观察）。

### 进入各状态的动作（`contract_OnEnter()`）

| 状态 | 四轮 | 升降轴 | 夹持机构 |
| --- | --- | --- | --- |
| IDLE | 断使能 + 清在线标志 | 断使能 + 清在线 | **安全姿态**（`grip_Safe()`：旋转 90° + 夹子张开 + 中止序列） |
| READY | 使能 + 开 `S_VEL` 上报（20 ms）+ 重置心跳 | 使能 + 开 `S_CPOS` 上报（50 ms） | —— |
| RUNNING | 清 `vx/vy/w` | —— | —— |
| BRAKING | 清 `vx/vy/w`；控制环逐周期下发零速软停（**不是**急停） | —— | —— |
| FAULT / ESTOP | `Stop_Now` 立即停止 + `faultCnt++` | 断使能（**不是** `Stop_Now`，见 §7） | **安全姿态**（同上） |

> ⚠ **BRAKING 的减速由控制环执行，不在 `contract_OnEnter()` 里**：`contract_ControlStep()`
> 在 BRAKING 分支里每周期调 `chassis_BrakeWheels()` 下发零速。只发一次是不够的 —— 状态机任务
> 优先级低于控制环，存在"控制环已进入 `chassis_DriveStep()` 下发旧速度、状态机随后改成
> BRAKING"的交叠窗口，那帧旧速度会盖掉先发的零速。

### 两条自动保护

| 保护 | 判据 | 事件 |
| --- | --- | --- |
| `chassis_DriveWatchdog()` | 四轮超 100 ms 没回帧 | `online` 置 0；`RUNNING` / `BRAKING` 下跳变沿投 `EV_FAULT`，`READY` 只观测不投 |
| `chassis_CheckBraking()` | BRAKING 下四轮转速 < 30 RPM 且持续 200 ms | `EV_ARRIVED` |
| `lift_Watchdog()` | READY/RUNNING 下升降轴超 200 ms 没回帧 | 只置 `lift.online=0`（**不投事件**，交导航层跳过续走） |
| `lift_CheckArrive()` | 到位：位置窗口 + 转速 + 持续 200 ms → 清 `moving` | 无（**不投事件**） |

> 看门狗用**跳变沿判据**：只在"在线 → 掉线"那一拍投递一次。若每 5 ms 都投，会刷爆
> 8 深的事件队列并淹没真正的事件。
>
> `online` **只由 `chassis_HandleFeedback()` 收到真帧时置 1**，看门狗只负责超时清零 ——
> 所以进 `READY` 后第 1 行位图从 `0000` 起步、逐台点亮，不会出现"心跳刚重置就算在线"的假读数。
>
> **启动前置**：`contract_Step()` 在 `READY` 下收到 `EV_START` 时先查四轮，
> 有任何一台 `online == 0` 就吃掉这次事件，车留在 `READY`。
> 必要性：`READY` 期间不报故障，若放行启动，那台**从头到尾没上线**的电机构不成
> "在线 → 掉线"跳变，进了 `RUNNING` 也永远不会被抓到。
>
> **故障分层**：只有「四轮在 `RUNNING` / `BRAKING` 期间掉线」进 `FAULT` 终态（车动不了，物理上无法继续）；其余一切
> 逻辑失败（段超时 / 越界 / 无色 / 未标零 / 升降轴掉线 / 取放序列超时）由导航层
> `nav_SkipSeg()` 安全复位后**跳过本段续走**，最大限度跑完路线，不升级成整条中止。

---

## 6. 后续开发在哪写代码

| 要做什么 | 改哪个文件 | 具体位置 |
| --- | --- | --- |
| **加新的执行机构**<br>接口不限 CAN：PWM / GPIO / 串口都行 | 新建 `DEVICE/xxx.c` / `xxx.h`（照 `lift_axis.c` / `grip_seq.c` 的形状：`xxx_Init()` + `xxx_Step()` + 私有状态） | ① 新模块内实现 `xxx_Init()` / `xxx_Step()`<br>② 由 `IFACE/auxiliary.c` 的 `aux_Init()` / `aux_Step()` 聚合调用<br>③ 在 `contract_OnEnter()` 补该机构的使能 / 失能调用<br>④ 仅当受上位机 **CAN** 指令控制时，才在 `aux_HandleCmd()` 加 `case` |
| **加底盘相关逻辑**<br>新运动模式、IMU 融合、更好的里程计 | `DEVICE/chassis_drive.c` | `chassis_UpdateOdom()` / `chassis_InverseKinematics()` / `chassis_DriveStep()` |
| **改状态迁移**<br>加新状态、改转移条件 | `CONTRACT/contract.c` | 只动 `s_transTable[]` 和 `contract_OnEnter()` 的分支 |
| **改协议**<br>新指令码、新地址 | `CONTRACT/contract.h` + `BSP/Emm_V5.c` | 功能码枚举在 `contract.h`，协议字节组装在 `Emm_V5.c` |
| **改默认路线**<br>动作序列、航段表 | `APP_LOG/nav_map.h` | `s_defaultMap[]`；段值由 `nav_geom.h` 的场地常量推出，启停方式与航向基准见下文。⚠ 段类型是 `nav.h` 的 `NavSegType_t`，加新类型要同时改 `nav_SegStep()` |
| **改对准 / 装载策略**<br>对准窗口与增益、重试次数、抓取轮数 | `APP_LOG/nav.h` 的 `NAV_ALIGN_*` / `NAV_LOAD_*` / `NAV_HOME_*` | 控制律在 `nav_align.c` 的 `nav_AlignCtrl()`；重试与超时框架在 `nav.c` 的 `nav_TryTimeout()`。⚠ 三个高度与夹子角度属机构，仍在 `grip_seq.h` 的 `GRIP_*` |
| **改场地几何**<br>区域位置、尺寸 | `APP_LOG/nav_geom.h` | 纯宏（场地坐标系下的几何、停靠点、车体尺寸、位号步距），无逻辑、无类型依赖；`nav*.c` 与 `nav_map.h` 都只引用 |
| **加数据源**<br>第二个相机、新传感器串口 | `input.c` + `vision.c` | `InputCh_t` 加通道 + `input_Init()` 补引脚与 DMA；解析入口放进各自的 `xxx_Step()`（视觉见 `vision.c` 的 `vision_Step()`）。⚠ `input.c` 另有「摁键」小节，新增通道时不要混进去 |
| **改串口屏协议**<br>换屏型号、加控件指令、加事件码 | `screen.c` + `screen.h` | 发送/事件宏（`SCREEN_*`）在 `screen.h`；帧长与起始码的分发在 `screen_Dispatch()` |
| **改摁键引脚 / 长按阈值**<br>换脚、换成板载键、改长按时长 | `input.h` | `KEY_PORT` 与 `KEY_CLK` 必须同步改，再改 `KEY_PIN`；有效电平改 `KEY_ACTIVE_LOW`；时序与接线见下文「摁键自启动」 |
| **接避障层**<br>反应式优先级抑制 | 新建 `avoid.c`（建议） | 排在 `nav_Step()` 之后：后写的覆盖先写的即得优先级，无需新仲裁机制 |
| **改状态屏内容** | `oled.c` | `oled_ShowStatus()` |
| **换舵机 / 标定行程** | `servo.h` | `SERVO_PULSE_MIN_US_CHx` / `SERVO_PULSE_MAX_US_CHx` / `SERVO_ANGLE_MAX_CHx`（x = 1/2/3，三路各自标定） |
| **改夹持机构的角度 / 高度 / 斜坡** | `grip_seq.h` | `GRIP_ROT_*`（三个端点角与斜坡速率）、`GRIP_JAW_*`（开合角）、`GRIP_H_*`（抓取 / 落盘 / 安全 / 卸载 / 取回 / 码垛各高度）、`GRIP_TRAY_*`（物料盘通道 / 三槽位 / 斜坡）、`GRIP_*_TIMEOUT_MS` |

### 场地地图与默认路线（`nav_geom.h` + `nav_map.h`）

`APP_LOG/nav_geom.h` 是**场地几何常量**（纯宏，无逻辑），`APP_LOG/nav_map.h` 是**默认路线表**；
两者都取自 `DOC/07_智能搬运赛项命题要求.md` 与「图 1 初赛赛场示意图」，`nav*.c` 只保留引擎逻辑。
几何单独成文件，是因为 `nav_path.c` 的走廊图也要用这些坐标，而路线表依赖 `NavSeg_t`。

- **坐标系**：原点 = 场地左下角，+X 向右，+Y 向上，单位 mm。
  它与里程计坐标系（上电点为原点、随车体）**不是一个东西**；两者的换算取决于上电摆放位姿。
- **几何**（场地 2400×2400）：十字灰色行车道宽 400（中心线 1200）；四块 450×450 淡黄区
  对称居中，夹出十字；启停区 1/2 各 300×300，位于右上（Y 2100~2400）/ 右下（Y 0~300）角；
  原料区为顶边 φ300 转盘（圆心在顶边线上，Y=2400）；暂存区 580×150 贴左边、竖向居中；
  粗加工区 580×150 贴底边、横向居中；二维码板在右边墙，A4 横放，QR 80×80。
- **车体与抓取点**：车长 300（沿机头）、宽 242（横向）；抓取点在车长中点、车体右边界外
  100 mm，故车心到抓取点 `NAV_MAP_GRIP_REACH_MM` = 121 + 100 = **221**。
- **停靠点**（`NAV_MAP_DOCK_*`）：作业时车头与区域长边平行、区域位于车体右侧，
  故 `停靠点 = 靶位中心 ∓ NAV_MAP_GRIP_REACH_MM`。三处为
  原料区 (1200,2029) 机头 −X、粗加工区 (1200,296) 机头 +X、暂存区 (296,1200) 机头 −Y；
  读码点 (2250,1200) 机头 +X，车头顶住右墙（`FIELD − 车长/2`）。
- ⚠ **现场随机项**：原料区圆心 X ∈ [1100,1300]、二维码板中心 Y ∈ [1100,1300]（命题原文
  "位置在规定范围内随机摆放，以现场为准"）。本表取中值；实车必须用视觉模块 2 的识别结果
  修正，不能只靠本表开环跑。

`nav_map.h` 末尾的 `s_defaultMap[]` 是**初赛全程路线**（56 段 = 47 段任务脚本 + 8 个 `NAV_SEG_HOP`
+ END），**段值全部写成同文件场地常量的表达式**，表里不出现裸数字。全程 = 读码 → 第一批（原料区取 →
粗加工区放 → 取回 → 暂存区放）→ 回原料区取第二批（粗加工区放 → 取回 → 暂存区码垛）→ 回抽签选定的
启停区；两批各 4 次取放动作，位置号一律由任务码给出。

路线姿态：车头与区域长边平行、区域在车右侧，换位靠沿机头前进，跨区转移全走四条外围通道
（原料区行 Y=2029、粗加工区行 Y=296、暂存区列 X=296、二维码列 X=2250），不穿黄区。转向共
**7 次**：180°×3（读码后 1 次、原料区前后各 1 次）、90°×4（下边带 2 次、上边带 2 次），
十字点 0 次。三个前提写在表上方的注释里：起点位姿（抽签启停区中心，机头朝 +X）、转向正方向
（逆时针为正，实车反向则 TURN 段取负）、随机项取中值。

两种段类型专为这套姿态而设：

- `NAV_SEG_RING_BASE`：离区前回 2 号位。位号沿机头步进，若停在 3 号位直接走下一段，那 150 mm
  会变成下一区域的横向偏差（暂存区列距墙只有 296），故四处离区点各回一次基准位。
- `NAV_SEG_HOP`：只写「去哪个节点、到那以后机头朝哪」（`NAV_HOP(节点, 到达方向)`），
  具体走哪几条走廊由 `nav_PathFind()` 运行时算；首段的目标节点随抽签起点变化。
  执行时**逐边先转向、再平移**（换向就转：前视视觉始终朝着运动方向），段末再转到到达方向；
  每条边走完把位移基准挪到当前点，故单边误差不跨边累积。**边中遇障且本边走不完时**：先反向退回
  本边起点，把该边写进堵边位图，从该节点重找；全堵则跳过本段续走。
  另：`nav` 每拍把视觉帧按**场地坐标**记成障碍点（最多 8 颗、300 mm 内去重、只用当拍新帧），
  找路前把这些点压到的边直接标堵 —— 转向/作业段看到的障碍也会留档，不必开到跟前再认一遍。

运行时由 `nav_Init()` 装载（`nav_Load()` 可换任意表）。

> 转向段显式给 `timeout = NAV_TURN_TIMEOUT_MS`：姿态环按 `sqrt(2·a·|e|)` 制动曲线限速
> （`chassis_drive.c` 的 `YAW_BRAKE_DEG_S2`，须 ≤ 实车可实现的角减速度），到位时间随该值变化，
> 超时只作兜底。平移/停留段用默认 `NAV_SEG_TIMEOUT_MS`，保持较紧的卡死检测。
> 零点确认 / 对准 / 装载 / 取放 / 横移段同样**必须显式给**（`NAV_HOME_TIMEOUT_MS` /
> `NAV_ALIGN_TIMEOUT_MS` / `NAV_LOAD_TIMEOUT_MS` / `NAV_UNLOAD_TIMEOUT_MS` /
> `NAV_RELOAD_TIMEOUT_MS` / `NAV_RING_TIMEOUT_MS`）—— 它们比默认的 20 s 长，段超时只作兜底。

### 摁键自启动（板内自举）

**本工程没有上位机**，CAN 指令层（`CMD_ENABLE` / `CMD_START`）已降级为
**调试后门 + 唯一外部急停**。把状态机推到 `RUNNING` 的正规入口就是这颗摁键 ——
它是 `nav_Start()` 之前那道闸门在板内的唯一开关。

`CFG_HOST_CAN_ENABLED` 闸**速度段**、**机构段**与系统段的**使能/启动/停止**
（`contract_DriveCmd` / `aux_HandleCmd` / `contract_SysCmd` 的 ENABLE·START·STOP），
但系统段的 **急停 `CMD_ESTOP` / 解除故障 `CMD_CLEAR_FAULT` 常开** —— 那是唯一的
外部安全通道，闸掉会让 `FAULT` / `ESTOP` 进去就出不来（只剩断电复位）。

| 项 | 取值 | 宏 |
| --- | --- | --- |
| 引脚 | `PE2`（板载 1SW2；`GPIOE` 时钟由 `input_Init()` 的 `KEY_CLK` 开启） | `KEY_PORT` / `KEY_PIN` / `KEY_CLK` |
| 有效电平 | 低电平按下（板载 10K 上拉 + 内部上拉） | `KEY_ACTIVE_LOW` / `KEY_PUPD` |
| 消抖 | 连续 4 次同电平（控制环 5 ms → 20 ms） | `KEY_DEBOUNCE_CNT` |
| 长按阈值 | 800 ms（按满即触发，不等松手） | `KEY_LONG_PRESS_MS` |
| 受理状态 | 仅 `CHS_IDLE` / `CHS_READY` | `input_StartKeyStep()` |

**接线**：板载 `1SW2`（`PE2` — `GND`，外部 10K 上拉到 3.3V），按下为低。
⚠ 板载 4 颗键是 `1SW2`~`1SW5` → `PE2`~`PE5`，换用别的键只改 `KEY_PIN`；
换端口则 `KEY_PORT` 与 `KEY_CLK` 必须同步改；换成"按下接 VDD"的键时把 `KEY_ACTIVE_LOW` 改成 `0`
（`KEY_PUPD` 会跟着变成下拉）。

**时序与语义**

1. **短按**（松手时按下时长 < `KEY_LONG_PRESS_MS`）：`IDLE` → 投 `EV_ENABLE`，进 `READY` 停住；
   `READY` → 投 `EV_START`，进 `RUNNING`。
2. **长按**（按满 `KEY_LONG_PRESS_MS` 即触发，不等松手）：`IDLE` → 连投 `EV_ENABLE` + `EV_START`，
   一步到 `RUNNING`；`READY` → 投 `EV_START`。
3. 进入 `RUNNING` 的动作里带 `nav_Start()`，于是车开始跑 `nav_map.h` 的默认路线 ——
   **摁键的实质是"开始跑那条 56 段路线"**，不是"上电就走"。
4. 其余状态（`RUNNING` / `BRAKING` / `FAULT` / `ESTOP`）忽略。

- **长按触发后锁存到松手**，一次按住只触发一次，不会因持续按住反复投事件。
- **上电时以当前电平为基准**，所以"摁键被压住时上电"不产生按下边沿 —— 避免上电即跑车。
- 摁键与 CAN 后门是两个平等的启动源，都只走到 `RUNNING` 这一步；`CMD_ESTOP` 的全局最高优先级
  （`contract_Step()` 里"查表之前单独处理"）不因摁键而改变。

> 为什么短按先停在 `READY`：`READY` 使能后四轮才开始定时上报，`chassis_DriveWatchdog()` 才能在
> 启动前判出哪台电机没回帧。这一步**不报故障**，只把结果显示在第 1 行位图上（`1101` = `0x03` 掉线）。
> 确认四台都在线后，再短按（或长按）才进 `RUNNING`，避免"车跑起来才发现掉线"。
>
> **四轮没全在线时启动会被吃掉**：`contract_Step()` 在 `READY` 下收到 `EV_START` 先查位图，
> 缺任何一台就忽略这次事件，车留在 `READY` 原地不动、可以断电重接线再试。
>
> 不摁键时一直停在 `IDLE`：失能、可自由推车，这就是摆放/推车窗口，不需要额外的等待延时。
>
> 摁键的扫描按"被调用次数/时刻"推进，因此 `input_Step()` **必须每周期被调用** ——
> 它已挂在 `contract_ControlStep()` 编排序列的第 1 步。

### 手动调参（板载按键，标定现场用）

不用上位机也能手动调升降轴与夹持机构，供标定抓取高度、夹爪开合角、旋转档位、物料盘槽位。

| 键 | 引脚 | 手动模式外 | 手动模式内 |
| --- | --- | --- | --- |
| 1SW2 | `PE2` | 短按进 `READY` / 长按直达 `RUNNING` | 失效（手动模式与启动互斥） |
| 1SW3 | `PE3` | 短按切启停区 / 长按进手动 | 短按切对象 / 长按退手动 |
| 1SW4 | `PE4` | 无 | 当前对象「减」 |
| 1SW5 | `PE5` | 无 | 当前对象「加」 |

**启停区切换**（现场抽签结果，无法写死）：`PE3` 非手动短按在启停区 1 / 2 之间翻转，
状态页第 1 行右侧显示 `D1` / `D2`。意图由 `input_DockPop()` 上报，`contract_ControlStep()`
转给 `nav_SetStart()`；它同时改写走廊图的 S 节点位置（`nav_PathSetStart()`），所以首末两个
`NAV_SEG_HOP` 的走法随抽签变化，其余段的目标与顺序不变。上电默认 `D1`，切换仅在 `IDLE` / `READY` 受理。

**对象 → 加减动作**（升降轴单步 `KEY_MANUAL_LIFT_STEP_MM` = 5 mm；旋转轴三档 45°/135°/225° 循环，
物料盘三槽 1/2/3 循环，夹爪开合二值）：

| 对象 | 减（PE4） | 加（PE5） |
| --- | --- | --- |
| 升降轴 | 降 5 mm | 升 5 mm |
| 夹爪 | 张开 | 夹紧 |
| 旋转轴 | 上一档 | 下一档 |
| 物料盘 | 上一槽 | 下一槽 |
| 陀螺仪（只读页） | 无动作 | 无动作 |

- **`GYRO` 页**（手动模式第 5 页，只读）：第 1 行 `ID <ACC> <GYR>`（正常 `030 / 015`）；
  第 2 行 `R<roll> P<pitch>`、第 3 行 `Y<yaw>`（单位度，折到 ±180）；第 4 行 `GZ` 角速度（0.1 °/s）。
  数据取控制环缓存（`imu_filter_GetGyr/GetEuler`），**不在 STATE 任务里直接读软 SPI**，避免与控制环抢总线。
  ⚠ 加速度计离线时 pitch/roll 为纯陀螺积分，会漂但转动跟手。

- **仅 `IDLE` / `READY` 受理**，运行 / 故障 / 急停下按键忽略，不与自动流程抢控制。
- 长按阈值 `KEY_LONG_PRESS_MS` = 800 ms；短按 = 切对象，长按 = 进退手动。
- 升降轴走 `lift_MoveByMM`（相对位移），不动零点。**重标零点 = PE4 + PE5 同按 2 s**（`KEY_ZERO_PRESS_MS`）：
  仅手动模式 + `IDLE`/`READY` 生效，须松开两键才能再次触发；同按瞬间产生的「减 / 加」边沿会被撤销，机构不会先动一下。
- 升降轴页 OLED 第 2 行显示零点状态：`ZERO OK`（`homed`）/ `NO ZERO`——未标零时夹持机构会拒绝执行序列。
- OLED 手动模式下切到对应对象页（升降轴/夹爪/旋转轴/物料盘/陀螺仪），退出后回状态页。

### 已接入控制环的模块

| 模块 | 接入形态 | 残留前置条件 |
| --- | --- | --- |
| `nav`（编排层） | `nav_Step()` 在 `contract_ControlStep()` 的 RUNNING 闸门**之前**调用；启动由 `contract_OnEnter(CHS_RUNNING)` 里的 `nav_Start()` 触发；姿态环给定经黑板 `chassis.yawTarget` 传递 | **里程计标定**（`chassis_drive.h` 的轮径 / 轮距 / 轮序 / 符号）与**姿态环 PID 参数**——仍是占位值 |
| `input`（摁键部分） | `input_Step()` 在编排序列第 1 步调用，内含 4 键消抖（自启动 + 手动调参）、自启动短按/长按判定与手动模式状态机；手动动作经 `aux_ManualStep()` 分派到升降轴 / 夹持机构 | 无。引脚与对象映射见「摁键自启动」「手动调参」两表 |
| `视觉模块 1`（颜色 + 对准帧解析，`vision.c`） | `vision1_Step()` 同样挂在编排序列第 1 步；`0xF5` 帧经共用组帧 / 校验后落进 `vision1Slot` | 无。消费方是**对准段**（`nav_AlignStep()`）与**装载段的挑色步**（`nav_ColorWait()`），但 `NAV_ALIGN_KP` / 窗口 / 限速 / `NAV_COLOR_HOLD_FRAMES` 全是**占位值** |
| `夹持机构`（`grip_seq.c`，经 `auxiliary.c` 聚合） | `aux_Step()` 在编排序列第 1 步调用 `grip_Step()`，其中含 `rot_Step()` / `tray_Step()`（旋转轴与物料盘两条斜坡，无条件推进）与 `grip_SeqStep()`（装载 / 卸载 / 取回动作序列）；安全姿态由 `contract_OnEnter()` 的 IDLE / FAULT / ESTOP 登记为 `grip_Safe()`（**不含物料盘**） | ⚠ 触发方是**装载段**（`nav_LoadStep()`，三轮 + 失败重试）；抓取 / 落盘 / 安全三个高度、夹子开合角、两条斜坡速率、三个槽位角全为**占位值** |
| **零点确认 / 对准 / 装载 / 取放 / 横移段**（`nav_seg.c`，经 `nav.c` 分派） | 七段类型 `NAV_SEG_ALIGN` / `NAV_SEG_LOAD` / `NAV_SEG_HOME` / `NAV_SEG_UNLOAD` / `NAV_SEG_RELOAD` / `NAV_SEG_RING` / `NAV_SEG_STACK`（外加码垛用的 `NAV_SEG_STACKED`），在 `nav_SegStep()` 里各自管住超时与重试（取放三段共用 `nav_GripStep()`，横移两段共用平移判据） | ⚠ `NAV_SEG_HOME` 只等 `lift.homed`，上电自动标零后本段秒过；`NAV_SEG_LOAD` 的挑色判据与横移段的位号都依赖视觉模块 2 的任务码（取不到即跳过续走） |
| **避障层**（`avoid.c`） | `avoid_Step()` 在编排序列里排在 `nav_Step()` **之前**（导航的障碍记忆要用当拍新帧换算世界坐标），只做两件事：取视觉2 的 `0xF3` 帧、刷新"有障碍 + 纵向距离"；**不再产生任何底盘速度** | ⚠ `AVOID_HOLD_MS` 为**占位值**；视觉侧须按 `0xF3` 定稿格式发帧（障碍存在期间持续发，MCU 靠帧超时判消失） |

> **`nav_Step()` 必须放在 RUNNING 闸门之前，而不是之后。** 它自带"离开 RUNNING 即中止并交还
> 控制权"的归位逻辑（停车 / 故障 / 急停后不再拿着失效的段基准接着往下跑），该逻辑只有
> "每周期都被调用"才成立；放到闸门之后就变成死代码。
> 保护并未因此削弱 —— `nav_Step()` 只写黑板 `chassis.vx/vy/w` 与 `chassis.yawTarget`，不碰车轮，
> 真正的下发仍被闸门挡在 RUNNING 之内。

> **`avoid_Step()` 只更新"障碍存在 + 位置"，不再改速度。** 让行与换路由编排层的遇障接管负责：
> 判据是把障碍位置**投影到当前边的方向**（向前取纵向、向左取横向、向后/向右取负），
> 与「剩余里程 + `NAV_AVOID_MARGIN_MM`」比较；走不完就退回本边起点、标堵、重找。

> 另一个配套约定：**航向误差一律在连续域上算**。`chassisDrive.odomYawCont` 单调累加、
> 跨 ±180 不跳变，导航到位判据与姿态环 PID 都读它；`odomYaw` 只是它的归一化副本，
> 供内部的泰勒展开近似使用。若拿归一化值相减，179° → -180° 会算出几百度的假误差。

### 各模块的接入形态（**已全部接入**）

各模块均按"**硬件就绪、逻辑自洽、只差一行调用**"的形态交付，当前**已无未接入模块**：

| 模块 | 接入动作 | 前置条件 |
| --- | --- | --- |
| `input`（三条串口 + 摁键） | `input_Init()` 只配硬件与字节管道；`input_Step()` **已接入**（编排序列第 1 步） | 无。串口接收走 DMA + IDLE 中断，**不开新任务**。三条通道的字节均有消费方（`screen_Step()` 已接） |
| `vision`（两个视觉模块） | **两个都已接入**（编排序列第 1 步）：`vision1_Step()` 解析 `0xF5`（颜色 + 对准距离）、`vision_Step()` 解析 `0xF3`（障碍横向偏移）/ `0xF4`（任务码）；`vision_Init()` 在 `ALL_Init()` 归零槽位 | 无。帧解析靠 `input_Read()` 拉字节，须在**任务上下文**调用 |
| `avoid`（避障层） | **已接入**：`avoid_Step()` 排在编排序列 `nav_Step()` **之前**（障碍记忆要用当拍新帧）；只把 `0xF3` 帧折成 `avoid_Obst()` / `avoid_RemainMM()` / `avoid_OffsetMM()`，不产生速度 | 无。⚠ `AVOID_HOLD_MS` 为**占位值**，待实测 |
| `screen`（串口屏协议） | **已接入**：`screen_Step()` 收屏上报（编排序列第 1 步）；上屏（任务码 / 任务统计）走 `screen_ShowTask()` / `screen_ShowGet()` / `screen_ShowPut()` / `screen_ShowErr()`，**调用点在 STATE 任务**（`contract_UiStep()`）—— 屏指令是阻塞发送（115200 下最长约 6 ms），**不能放进 5 ms 控制环**；且**每个 200 ms 超时周期最多发一条**，把连发阻塞摊到多个周期。⚠ 控件名宏 `SCREEN_OBJ_*` 是**占位值**，按 TJC 工程实际控件名改 | 屏上报的字节经 `input_Read(INPUT_SCREEN)` 拉取，须在**任务上下文**调用 |
| `oled` | **已接入**：`oled_Step()` 在 STATE 任务里紧跟 `contract_UiStep()`（内部已按 `OLED_REFRESH_MS` 限速） | 无。注意刷新是阻塞式软件 I2C，**不能放进 5 ms 控制环**；放在 STATE 是为了让阻塞与屏发送**在同一任务内串行**，不与控制环叠加 |
| `servo` | **三路都已由 `grip_seq.c` 的夹持机构接管**（CH1 旋转轴 / CH2 夹子 / CH3 车载物料盘），无需额外接入；标定行程走 `CMD_GRIP_*`（`0x33`~`0x37`）或直接调 `servo_SetPulse()` | 无。⚠ **不要绕过夹持机构直接改这三路的角度** —— 会与旋转轴 / 物料盘斜坡和装载序列打架 |

> 新模块的周期处理挂进 `contract_ControlStep()` 的编排序列里；**插入位置由该模块自身的
> 归位需求决定** —— 需要"每周期都被调用才能自保"的（如 `nav_Step()`）放在闸门之前，
> 纯执行类、不需要自保的放在闸门之后。

### 视觉模块 1（`vision.c`）：物块颜色 + 对准帧已定稿并接入

**只用一个功能码 `0xF5`，DATA 固定 5 字节**，帧壳与校验和视觉模块 2 完全相同：

| 帧头 | 功能码 | 数据长度 | 数据内容 | 和校验 | 附加校验 |
| --- | --- | --- | --- | --- | --- |
| `0xAA` | `0xF5` | `5` | `color`(u8) + `front`(int16 小端) + `left`(int16 小端) | `SC` | `AC` |

- `color` = **物块颜色数字代号**，取值与赛题一致：**1 红 / 2 黄 / 3 蓝 / 4 绿 / 5 黑 / 6 浅蓝**，`0` = 未识别（`VISION1_COLOR_*`）。
- `front` = **前后相对距离(mm)，正 = 车需前进**；`left` = **左右相对距离(mm)，正 = 车需左移**。
- 语义是"以**物料中心为原点**，视觉中心相对物料中心的矢量"，**相对量、带符号**。
- 落到控制量上：`vy = +Kp·front`、`vx = −Kp·left`（`chassis.vx` 右移为正，所以左移取负）。
- 校验不过 / 功能码不是 `0xF5` / 长度不是 5，都只累加 `vision1Slot.errCnt`，**不更新 color / front / left**
  （三者始终来自同一帧，不会新旧混用）。
- `online = 0` 时 `color` / `front` / `left` **都不可信**（与避障同一条 fail-safe 铁律），对准逻辑不得据此动作。

> **颜色与距离同帧同码**：车对准的同时就把颜色读到了，不需要额外请求；代价是二者无法单独刷新
> （视觉模块若某一项没识别出来，整帧照发、该项填 0，接收侧不做额外校验）。
>
> 消费方是编排层的**对准段**（`NAV_SEG_ALIGN`）与**装载段的挑色步**（`NAV_SEG_LOAD` 每轮先比 `color` 与任务码目标色），见下节。

### 原料区动作：零点确认 / 对准 / 装载三个航段（`nav_seg.c` + `nav_align.c`）

原料区那两段（默认路线 06·07·08 与 37·38·39，两批各一次）由**三个新段类型**承载，
都是"车停原地、只动机构或只微调底盘"：

| 段类型 | 做什么 | 判完成 | 段超时 |
| --- | --- | --- | --- |
| `NAV_SEG_HOME` | 车停原地不动，只等零点建立 | `lift.homed != 0` | `NAV_HOME_TIMEOUT_MS` |
| `NAV_SEG_ALIGN` | 读 `vision1_GetSlot()`，`vy = Kp·front`、`vx = −Kp·left`，两轴同时进窗口后停住保持 | 两轴 \|误差\| ≤ `NAV_ALIGN_TOL_MM` 且持续 `NAV_ALIGN_HOLD_MS` | `NAV_ALIGN_TIMEOUT_MS` |
| `NAV_SEG_LOAD` | 段入口按段值定的**颜色组**（第 1 组 / 第 3 组）取任务码并清装载计数；每轮**先等本轮目标色**（`nav_ColorWait()`：原地泊住，同色连续 `NAV_COLOR_HOLD_FRAMES` 帧算停稳）→ 再对准 → **抓取前复查颜色**（`nav_ColorMatched()`，不符退回等色步重来）→ 再 `grip_LoadOnce()` —— 落盘时物料盘同步转到本轮槽位；机构忙就等 | `grip_AllLoaded()` **且机构空闲**（等物料盘归位的收尾动作） | `NAV_LOAD_TIMEOUT_MS` |

- **重试框架**：`nav_TryTimeout()` 管单次尝试的时限与重试计数。`ALIGN` 用
  `NAV_ALIGN_TRY_TIMEOUT_MS` × `NAV_ALIGN_RETRY`；`LOAD` 里对准与抓取**共用** `s_nav.retry`。
  重试用尽由 `nav_SkipSeg()` 清速度、复位机构后**跳过本段续走**。
- **fail-safe**：`vision1Slot.online = 0` 时对准段**不动作**（速度清零，等恢复或超时），
  与避障同一条铁律 —— 距离不可信就不许据它动底盘。
- ⚠ `NAV_SEG_LOAD` 的前置条件是 `lift.homed = 1`，故默认路线把 `NAV_SEG_HOME` 排在它前面；
  `grip_LoadOnce()` 返回 false（状态不符 / 未标零）**不重试，直接跳过续走**。
- **装载计数每段清零**（`grip_ResetLoad()`）：不清则跑完一批再启动导航时 `grip_AllLoaded()` 恒真，
  本段会**秒过**。清零在段入口做，不在 `aux_Init()` —— 后者一次上电只执行一次。
- **物料盘与夹持轴并行**：进入落盘旋转阶段时两轴同时起斜坡（各自按 `GRIP_*_SLEW_DEG`），
  下降到放料高度前要求**两轴都到位**。第 k 轮的目标槽位 = 已装轮数 + 1（顺序 1 → 位置一 = 0°）。
- **挑色抓取（颜色策略 B1）**：转盘会停但**停位随机**，不能保证首次停的就是任务码要的第一个颜色 ——
  故每轮**先等目标色**（`task[loadGroup][loadCount]`，`loadGroup` = 本段段值定的颜色组）转到取料点、
  连续若干帧同色确认停稳，再对准抓取。
  等色期间车原地泊住（`vx/vy = 0`），颜色不可信（`online = 0` 或 `color = 0`）时同样不动作。
  **槽位仍由轮次决定**（`loadCount + 1`），**不是**按颜色查表。无任务码（`taskGot = 0`）时跳过本段续走。
- **抓取前复查颜色**（`nav_ColorMatched()`）：等色判据是"对准之前"的快照，而对准本身要耗时，
  期间转盘可能又转过一颗 —— 那时对准收敛到的已不是目标色物料。故在 `grip_LoadOnce()` 之前
  按当前帧再比一次颜色，不符就复位 `loadColored` / `loadAligned` / `retry` 与 `tryTick`，退回等色步重来。
  复查只取**当前帧**，判据同样是"在线且颜色等于目标色"；长期对不上由 `NAV_COLOR_TIMEOUT_MS` 与段超时兜底。
- ⚠ **段超时字段是 `uint32_t`**：一轮装载按当前的 `LIFT_VEL_DEFAULT`（300 RPM = 10 mm/s）估算
  约 40 s，三轮"等色 + 对准 + 动作"已远超 `uint16_t` 的 65.5 s 上限（现给 240 s）。抬高升降速度后可以调小这些常量。

### 目标区动作：位号步进 + 卸料 / 取回 / 码垛（`nav_seg.c`）

车外目标区（粗加工区 / 暂存区）的动作分两类：**位号步进**（底盘）与**取放**（机构），
各自占一个段类型，同名段可重复出现（**每件一个段**）：

| 段类型 | 做什么 | 判完成 | 段超时 |
| --- | --- | --- | --- |
| `NAV_SEG_RING` | `value` = 组号×10 + 件序号；取 `task[组][件]` 得位号，沿机头步进到该位 | 位移投影到位 | `NAV_RING_TIMEOUT_MS` |
| `NAV_SEG_STACK` | `value` = 第二批件序号；取**第一批同色物料**所在位，步进到该位 | 同上 | `NAV_RING_TIMEOUT_MS` |
| `NAV_SEG_RING_BASE` | 离区前退回 `NAV_MAP_RING_DOCK_NUM` 号位，`value` 忽略 | 同上 | `NAV_RING_TIMEOUT_MS` |
| `NAV_SEG_UNLOAD` | `value` = 物料盘槽位；调 `grip_UnloadOnce(slot)`，机构动作期间车原地泊住 | 机构空闲且 `grip.fault = 0` | `NAV_UNLOAD_TIMEOUT_MS` |
| `NAV_SEG_RELOAD` | `value` = 物料盘槽位；调 `grip_ReloadOnce(slot)`，其余同上 | 同上 | `NAV_RELOAD_TIMEOUT_MS` |
| `NAV_SEG_STACKED` | `value` = 物料盘槽位；调 `grip_StackOnce(slot)`，放置高度抬一个料高 | 同上 | `NAV_UNLOAD_TIMEOUT_MS` |

- 位号步进段与前进段共用到位判据（都走 `chassis.vy`），只是位移由**位号差**折算：
  `(目标位号 − 当前位号) × NAV_MAP_RING_STEP_MM`。
  **当前位号在"取放族"段之间保持**（区域内逐件步进不必每次回到入口基准），
  一旦遇到非取放族段（平移 / 横移 / 转向 / 停留 / 对准 / 装载 / 零点确认）就复位到 `NAV_MAP_RING_DOCK_NUM`。
- 三个取放段共用一个实现 `nav_GripStep(slot, mode)`，只靠模式参数区分
  （`NAV_GRIP_UNLOAD` / `NAV_GRIP_RELOAD` / `NAV_GRIP_STACK`）。
- 前置条件是**车已由上游平移段停在目标区前**；不满足（状态不符 / 升降轴未标零 / 槽位越界）
  **不重试，直接跳过续走**，与 `NAV_SEG_LOAD` 同一条口径。
- ⚠ **位号越界即跳过续走**：任务码的位置组不做范围校验，取值落在 1~3 之外、
  或第二批某色在第一批里找不到同色物料，横移段入口就 `nav_SkipSeg()`，不猜。
- 位号与靶位几何由代码给定，不是可调量：两区各 3 个靶位沿 580 长边等距 150，区域中心即 2 号靶位
  （`NAV_MAP_RING_DOCK_NUM`）；环号沿条带 3-2-1（图 1/图 3：粗加工区 1 在东、暂存区 1 在南），
  故位号 +1 = 车体后退 150（`NAV_MAP_RING_STEP_MM = 150`）。

### 视觉模块 2（`vision.c`）：任务码 + 避障帧均已定稿并接入

**通信帧格式 = 匿名（ANO）通信协议 V7 的精简帧 —— 去掉了目标地址 `D_ADDR`**，
其余字段与校验算法原样保留：

| 帧头 | 功能码 | 数据长度 | 数据内容 | 和校验 | 附加校验 |
| --- | --- | --- | --- | --- | --- |
| `0xAA`（固定） | `ID` | `LEN` | `DATA[LEN]`（小端） | `SC` | `AC` |

- 总长 `LEN + 5`；`SC` 在下标 `LEN+3`、`AC` 在下标 `LEN+4`。
- `SC` = 从帧头起逐字节累加取低 8 位，**累加范围是帧头到 DATA 结束共 `LEN+3` 字节**；
  `AC` = 每累加一字节就把当时的 `SC` 再累加一次，取低 8 位。
- 帧由 `vision_FeedByte()` 逐字节拼装，收满即校验；**校验不过只计 `errCnt`，不进槽位**。
- 功能码：`0xF3` 避障信息、`0xF4` 任务码（二维码）。`0xF4` 的数据内容是**十进制数字串原文** ——
  如任务码 `156+123+516+231` 则 DATA 发 `156123516231`（12 字节 ASCII，**不带 `+`**）；
  槽位按原文存进 `VisionTask_t.code[16]` + `len`，**分组解析留给消费方** ——
  编排层 `nav_ParseTask()` 抽出全部数字、**按固定位序每 3 位切一组**（`'+'` 等分隔符一律跳过，
  故带分隔符的原文也能解析），一次填满 `s_nav.task[4][3]`：

| 组 | `NAV_TASK_G_*` | 含义 | 取值范围 |
| --- | --- | --- | --- |
| 1 | `NAV_TASK_G_ORDER1` | 第一批三个物料的颜色与搬运顺序 | 1~6（颜色编号） |
| 2 | `NAV_TASK_G_POS1` | 第一批物料在粗加工区 / 暂存区的放置位号 | 位号 1~3，**不校验范围** |
| 3 | `NAV_TASK_G_ORDER2` | 第二批三个物料的颜色与搬运顺序 | 1~6 |
| 4 | `NAV_TASK_G_POS2` | 第二批物料在粗加工区的放置位号 | 位号 1~3，**不校验范围** |

  位数不足 12 位、或颜色组出现越界值 → **整码作废**（保留上次结果，不置 `taskGot`），
  避免视觉短暂丢帧把任务清空。颜色编号 1 红 / 2 黄 / 3 蓝 / 4 绿 / 5 黑 / 6 浅蓝。
- **位置组的消费方（已确认，2026-10-06）**：
  - 第 2 组 = **第一批**物料在**粗加工区 + 暂存区**的放置位号，**两区同号** ——
    第一批第 k 个 → 粗加工区 = 暂存区 = `task[NAV_TASK_G_POS1][k]`。
    粗加工区放完就地按**同一组位号**取回，运至暂存区再按同一组位号放下。
  - 第 4 组 = **第二批**物料在**粗加工区**的放置位号 → `task[NAV_TASK_G_POS2][k]`，取回同号。
  - 第二批在**暂存区**不读位置码：它是把第二批**码垛**在第一批物料之上，位号由**同色反查**得到 ——
    `nav_StackRing(k)` 拿 `task[ORDER2][k]` 的颜色去 `task[ORDER1][*]` 里找同色件，
    取其 `task[POS1][*]`（命题原文：暂存区码垛、颜色一致）。
  - 位号换算成底盘步进：`(目标位号 − 当前位号) × NAV_MAP_RING_STEP_MM`（含间距与方向，正值 = 前进）；

**避障帧（`0xF3`，2026-11-16 扩帧定稿）**：DATA 固定 **4 字节**，全部小端、单位 **cm** ——

| 偏移 | 字段 | 类型 | 含义 |
| --- | --- | --- | --- |
| `[0:1]` | `x` | `int16` 小端 | 障碍**横向偏移(cm)**：**正 = 障碍在车前方偏左**，负 = 偏右 |
| `[2:3]` | `y` | `uint16` 小端 | **纵向距离(cm)**：车头到障碍；`0` = 未知（不可据此放行） |

- 横向偏移给让行用，纵向距离给「这条走廊还走不走得完」用（遇障换路的判据，见 `DOC/10` §3.5）。
- **障碍消失靠帧超时**（`AVOID_HOLD_MS`）—— 障碍在场期间视觉须持续发帧。
- 单帧单条，落进 `visionSlot.obst[0]` + `count = 1` + `obstFresh = 1`；
  `vision_TakeFrame()` 取走后清 `obstFresh`。
- 障碍物实体是 **φ50×100 mm 黑色圆柱**（模拟障碍），帧里不带尺寸。
- ⚠ 发置信度、发多条、发障碍尺寸都**不在协议里**，不要自行加字段。

**视距已实测**：`VISION_RANGE_MM = 500`（50 cm）。车速上限由它反推 ——
`净空 = 车速×总延迟 + 车速²/(2×减速度) + 车体半径 + 障碍半径`。
取延迟 100 ms、减速度 800 mm/s²、车体+障碍 200 mm：300 mm/s → 约 286 mm（余量充足）；
600 mm/s → 约 485 mm（**已逼近 500 mm 边界**）；900 mm/s → 约 796 mm（**超出视距，不可用**）。
**即 50 cm 视距把车速上限压在约 600 mm/s 附近 —— 这是物理限制，不是算法限制。**

> ⚠ `vision_GetRangeMM()` 返回 0 时的语义是"**不可信**"，避障层不得据此放行任何速度。
> 这与"视觉无数据 ≠ 无障碍"是同一条 fail-safe 铁律。

### 三条串口的分工

| | 视觉模块 1 | 视觉模块 2 | 串口屏 |
| --- | --- | --- | --- |
| 通道 | `INPUT_VISION1` | `INPUT_VISION2` | `INPUT_SCREEN` |
| 串口 | USART1（PA9/PA10，DMA2 Stream5） | USART3（PB10/PB11，DMA1 Stream3） | USART2（PA2/PA3，DMA1 Stream5） |
| 承载内容 | 物块颜色 + 对准相对距离（前后 / 左右） | 障碍物（`0xF3`）+ 任务码（二维码，`0xF4`），视距 50 cm | 控件指令下发 + 触摸 / 变量事件上报 |
| 协议实现 | `vision.c`（**匿名协议精简帧**，与视觉 2 共用组帧 / 校验） | `vision.c`（**匿名协议精简帧**） | `screen.c`（TJC 协议） |
| 状态 | 协议已落地**并接入控制环**（`0xF5`，DATA 5 字节）；消费方为对准段 | 协议已落地**并接入控制环**：`0xF4`（任务码）由装载段消费，`0xF3`（横向偏移 + 纵向距离，DATA 4 字节，cm）由避障层 `avoid_Step()` 消费 | 协议已落地**并接入控制环**（收：`screen_Step()`；发：STATE 任务里的 `contract_UiStep()`） |

### UART4 无线调试通道（`BSP/dbg_uart.c`，默认关闭）

现场调试用的一条旁路：遥测帧 + `#` 开头命令，走无线模块。
**不参与比赛逻辑，默认编译关闭**；关闭时 `dbg_uart.c` 编译为空文件，零 GPIO、零中断、零体积。

输出有两种帧，运行时用 `#A` / `#V` 切换（上电默认 VOFA 文本）：

| 模式 | 用途 | 帧 |
| --- | --- | --- |
| VOFA 文本（`#V`） | 时间轴波形 | `$T,seq,t_ms,state,seg,type,x,y,yaw10,blocked,obst,yawFix*cs\n` |
| 匿名 V8（`#A`） | XY 路径 / 状态（匿名上位机） | 0xF1 路径帧 + 0xF2 状态帧（只用灵活格式帧） |

| 项 | 取值 |
| --- | --- |
| 引脚 | `PC10 = UART4_TX`、`PC11 = UART4_RX`，AF8 |
| 参数 | 115200 8N1，接收走 RXNE 中断 + 环形缓冲 |
| 开关 | `-DDBG_UART=1`；测试表另需 `-DNAV_TEST_PLAN=1` |
| 运行位置 | 收发都在 STATE 任务（`contract_UiStep()` 开头），**不进 5 ms 控制环** |

**VOFA 文本帧**（默认 10 Hz，全整数：mm / 0.1°）：

```text
$T,seq,t_ms,state,seg,type,x,y,yaw10,blocked,obst,yawFix*cs\n
```

`x/y` 为车心场地坐标，`yaw10` 为车头相对场地的航向，`blocked` 为堵边位图，
`obst` 为障碍记忆点数，`cs` 为 `$` 之后到 `*` 之前的字节异或。

**匿名 V8 帧**：`0xAB + 源地址(0x21) + 目标地址(0xFE) + 功能码 + LEN(2,小端) + DATA + SC + AC`，
SC = 从帧头到 DATA 末逐字节求和，AC = 每步 SC 再累加（均取低 8 位）。每次遥测发两帧，**只用灵活格式帧**：

| 功能码 | DATA（全部 S16，小端） | 上位机配置 |
| --- | --- | --- |
| `0xF1` | `X, Y`（mm） | 2 个 int16，可直接当 XY 路径图的两轴 |
| `0xF2` | `YAW(0.1°), STATE, SEG, TYPE, BLOCKED, OBST` | 6 个 int16，状态/段号/堵边/障碍数 |

⚠ 匿名上位机里的设备 ID 要与 `DBG_ANO_SADDR`（默认 `0x21`）一致；要改地址只改 `dbg_uart.c` 顶部宏。

| 命令 | 作用 |
| --- | --- |
| `#M0` / `#M1` / `#M9` | 换表：底盘动作表 / 找路表 / 正式路线（仅 IDLE / READY 生效） |
| `#P` | 立即发一帧遥测（按当前模式） |
| `#Q` / `#Q1` | 停 / 开周期上报（上电默认停；`#P` 仍可手动取一帧） |
| `#B` | 清障碍记忆与堵边位图 |
| `#X` | 减速停车（`EV_STOP`，不是急停） |
| `#R5` / `#R10` / `#R20` / `#R50` | 改遥测频率；STATE 任务的等待周期随之变化 |
| `#A` / `#V` | 切匿名 V8 帧 / 切回 VOFA 文本帧 |
| `#E` | 切 VOFA+ **JustFloat** 欧拉角：3 个 float（roll / pitch / yaw，单位度）+ 帧尾 `00 00 80 7F`；协议选 JustFloat，cube 控件用欧拉角模式绑 I0/I1/I2 |
| `#H` | 切 VOFA+ **JustFloat** 航向调试：3 个 float（实际航向 ° / 姿态环输出 °/s / 纵向速度 mm/s）；波形直接看航向是否被修正 |
| `#W<轮号1-4><0\|1>` / `#W0` | 单轮点动（**单发一次**）：轮号 1~4 → `0x01`~`0x04`，`dir` 为驱动器原始方向（不经轮子符号）；`#W0` 停全部四轮（仅 IDLE / READY 生效） |

⚠ `#W` 的 `dir` 是**原始方向**，不经过 `chassis_drive.h` 的 `CHASSIS_WHEEL_SIGN_*`；逐个轮子确认后把装反的那个填 `-1`，下发与反馈会同时取反，里程计不必另改。核对口径：前进时四轮同向、横移时对角同向、转向时左右两侧反向（期望转向表见 `chassis_drive.c` 逆解注释）。

⚠ 单轮点动只给该轮开使能与上报。若在 `READY` 下点动，其余三轮会显示为离线、启动请求被
拦下（车不会走，也不会进 `FAULT`），发 `EV_DISABLE` 退回 `IDLE` 再重进 `READY` 即可恢复四轮上报。

⚠ `#R` 只改变 STATE 任务的唤醒周期，5 ms 控制环不受影响；STATE 任务仍是优先级最低的后台任务。

### 新机构接入系统要做三件事

**只有第 ③ 项和 CAN 有关** —— 走 PWM 的机构直接跳过第 ③ 步即可。

1. **动作登记** → `contract_OnEnter()` 里补 IDLE 失能 / FAULT-ESTOP 安全停（**与接口无关**）
2. **周期处理** → 挂进 `aux_Step()`（**与接口无关**）
3. **指令分发** → `aux_HandleCmd()` 加 `case`（**仅当它受上位机 CAN 指令控制时**）

### 两条红线

1. **`contract_ControlStep()` 不许塞算法。** 它是骨架编排，只负责按顺序调用别人：
   `chassis_DriveWatchdog()` → `aux_Step()` → `input_Step()` → `vision1_Step()` → `vision_Step()` →
   `screen_Step()` → `chassis_CheckBraking()` → `nav_Step()` → `RUNNING ? chassis_DriveStep() : BRAKING ? chassis_BrakeWheels()`。
   新模块的周期处理挂进 `vision_Step()` 之前那一组，不要改动这个顺序。
2. **加新机构时别碰 `contract.c` 的状态机逻辑。** 只需在 `contract_OnEnter()` 里加一行调用。
   状态机永远只认"系统级"的事，机构细节全留在各自的机构层文件（`lift_axis.c` / `grip_seq.c`）。

---

## 7. 安全设计要点（务必保留）

- **升降轴急停用"断使能"，不是 `Stop_Now`。** 两者区别：断使能（`0xF3/0xAB`）撤掉保持电流、
  立即停转并断电；`Stop_Now`（`0xFE/0x98`）是**保持使能**的减速停止。选断使能是为了彻底断电，
  负载则靠 **T8 梯形丝杆自锁**停住。**换成不自锁的丝杆（如滚珠丝杆）时不能照搬**——
  断使能会让负载下滑，须改成"保持使能 + `Stop_Now`"并加抱闸。
- **`lift.pos` / `lift.target` 用 `int32_t`**：驱动器位置是有符号的，无符号跨零点比较会出错。
- **升降轴不进 `chassis_CheckBraking()` 的停稳判据**：丝杆动作与底盘停车无关，算进来会让
  底盘永远到不了 READY。
- **`homed` 不参与移动放行**：高度基准靠上电自动标零建立，现场可用 `CMD_LIFT_SETZERO`
  或按键重标；放行只看状态机状态，不看 `homed`。

---

## 8. `PID_Mod` 模块行为要点（2026-10-01 逐条核对源码）

> 本节只记这个模块自身的实现行为 —— 它在什么情况下不会按直觉工作。

- **`Improve = NONE`（0）并非"什么都不做"**：`f_Output_Limit` / `f_Proportion_Limit`
  在非死区分支里是**无条件调用**的，输出限幅关不掉；`Fallback_Diff` 必须显式开启才生效。
- **误差恰好等于死区时走"保持"分支**（判断是 `ABS(Err) > DeadBand`，不是 `>=`）。
- **未开 `Fallback_Diff` 时，死区内 `Output` 保持上一周期值**——位置环里意味着"命令保持"，
  接 Emm_V5 位置模式（驱动器自带闭环）没问题；若改成直接驱动 PWM 会因此"抖不起来/卸力"。
- **开了 `Fallback_Diff` 则死区内会清零 `Iout`/`Pout`**，输出只剩微分项，测量值一停就趋于 0；
  同时该分支的微分用回"误差微分"（`Kd*(Err-Last_Err)`）而非测量值微分，
  **在死区边界上会重新引入设定值突变的微分冲击**。
- **`ErrorHandle`（`0x80`）慎用**：① `(ABS(Target-Measure) / Target)` 在 `Target == 0` 时除零；
  ② 判定用的是**上一周期的 `Output`**，且 `Output < MaxOut*0.01f` 这个"保护门"对负向大输出无效；
  ③ 一旦置为 `Motor_Blocked` 就**永久锁死**，唯一解除办法是重新 `PID_Init()`。建议自己重写这段。
- **无控制周期无关性**：Kp/Ki/Kd 未按采样时间归一化，结构体里的 `ControlPeriod` / `thistime` /
  `dtime` / `MaxErr` / `LastNoneZeroTarget` 全是预留未用字段。**改控制周期会静默改变等效积分增益，
  必须重新整定。**
- **`ABS` 宏会重复求值**（`((x) > 0 ? (x) : -(x))`），只可传无副作用的表达式。
- 参数名 `intergral_limit`（及枚举 `Trapezoid_Intergral`）是 `integral` 的**拼写错误**，
  属既成事实，改名会破坏调用方，暂按原样。
- **结构体无任何互斥保护**，同一实例只能由单个任务访问。

---

## 附：架构图

见 `DOC/`（全部为宽幅矢量 `.svg`，1600×1000，可直接缩放）：

- `DOC/01_代码架构全景与开发落点.svg` —— 一页看全：启动链 → 三任务 → CAN 上/下行 → L2 路由表 → 黑板 → 文件分层；下侧为「要加功能改哪里」速查
- `DOC/02_状态机迁移图.svg` —— 六态迁移 13 条 + 进入动作 + 自动事件与摁键来源
- `DOC/05_工程进度全景_已建与未建.svg` —— 已接入 / 已建未接入 / 未开始 三列盘点
- `DOC/06_引脚分配对应图.svg` —— 引脚与外设分配
- `DOC/07_智能搬运赛项命题要求.md` —— 赛项比赛流程与运行要求（`nav_map.h` 地图数据的依据，非图）
