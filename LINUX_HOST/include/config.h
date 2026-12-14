/* config.h —— 设备节点集中收口（真板调试只改这一处）
 * 三路串口设备名收进本文件，避免散落在 DEVICE/input.cpp 一处以外的地方。
 * ⚠ 各值待上板实测：USB 枚举顺序不固定，建议用 udev 规则按端口/ID 建固定别名。 */
#ifndef __CONFIG_H
#define __CONFIG_H

/*---- 三路串口（视觉 1 / 视觉 2 / 板间链路）----*/
#define CFG_SERIAL_VISION1  "/dev/ttyUSB0"  //视觉模块 1（物块颜色 + 对准相对距离）
#define CFG_SERIAL_VISION2  "/dev/ttyUSB1"  //视觉模块 2（障碍物 + 任务码）
#define CFG_SERIAL_LINK     "/dev/ttyUSB2"  //板间链路（接 F4 的 USART1）
#define CFG_SERIAL_BAUD     (115200u)       //视觉通道波特率 ⚠ 与模块固件一致，待实测
#define CFG_SERIAL_BAUD_LINK (460800u)      //板间链路波特率，须与 F4 侧 INPUT_BAUD_LINK 一致

#endif /* __CONFIG_H */
