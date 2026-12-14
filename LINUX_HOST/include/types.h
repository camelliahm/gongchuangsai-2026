/* types.h —— 基础类型头
 * 只保留业务层真正用到的访问限定宏与少量枚举占位；
 * 硬件寄存器访问与 GPIO/RCC 宏已随 STM32 底座一并移除。 */
#ifndef __TYPES_H
#define __TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/*---- 访问限定宏（原 CMSIS 风格，业务头文件沿用）------------------*/
#define __I     volatile const   /* 只读 */
#define __O     volatile         /* 只写 */
#define __IO    volatile         /* 读写 */
#define __WEAK  __attribute__((weak))

/*---- 枚举 / 标志类型（原 ST 标准外设库风格，仅占位）------------*/
typedef enum { RESET = 0, SET = !RESET } FlagStatus, ITStatus;
typedef enum { DISABLE = 0, ENABLE = !DISABLE } FunctionalState;
typedef enum { ERROR = 0, SUCCESS = !ERROR } ErrorStatus;

#endif /* __TYPES_H */
