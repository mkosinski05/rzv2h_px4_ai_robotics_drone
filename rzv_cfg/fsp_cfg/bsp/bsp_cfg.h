/* generated configuration header file - do not edit */
#ifndef BSP_CFG_H_
#define BSP_CFG_H_
#include "bsp_clock_cfg.h"
#include "bsp_mcu_family_cfg.h"
#include "board_cfg.h"
#define FSP_NOT_DEFINED 0
#define BSP_CFG_CACHE_ENABLE ((1))
#ifndef BSP_CFG_RTOS
#if (FSP_NOT_DEFINED) != (1)
#define BSP_CFG_RTOS (2)
#elif (FSP_NOT_DEFINED) != (1)
              #define BSP_CFG_RTOS (1)
             #else
              #define BSP_CFG_RTOS (0)
             #endif
#endif
#undef FSP_NOT_DEFINED
#define BSP_CFG_MCU_VCC_MV (3300)
#define BSP_CFG_STACK_FIQ_BYTES (0x1000)
#define BSP_CFG_STACK_IRQ_BYTES (0x1000)
#define BSP_CFG_STACK_ABT_BYTES (0x1000)
#define BSP_CFG_STACK_UND_BYTES (0x1000)
#define BSP_CFG_STACK_SYS_BYTES (0x1000)
#define BSP_CFG_STACK_SVC_BYTES (0x1000)
#define BSP_CFG_HEAP_BYTES (0x8000)
#define BSP_CFG_PARAM_CHECKING_ENABLE (0)
#define BSP_CFG_ASSERT (0)
#define BSP_CFG_ERROR_LOG (0)

#define BSP_CFG_PFS_PROTECT ((1))

#define BSP_CFG_C_RUNTIME_INIT ((1))
#endif /* BSP_CFG_H_ */
