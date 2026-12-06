/* generated HAL header file - do not edit */
#ifndef HAL_DATA_H_
#define HAL_DATA_H_
#include <stdint.h>
#include "bsp_api.h"
#include "common_data.h"
#include "r_sci_b_uart.h"
#include "r_uart_api.h"
#include "r_gtm.h"
#include "r_sci_b_i2c.h"
#include "r_i2c_master_api.h"
#include "r_dmac_b.h"
#include "r_transfer_api.h"
#include "r_gpt.h"
#include "r_timer_api.h"
#include "r_spi_b.h"
#include "r_mhu_b_ns.h"
#include "FreeRTOS.h"
#include "r_timer_api.h"
FSP_HEADER
/** UART on SCI Instance. */
extern const uart_instance_t g_uart_debug_tx;

/** Access the UART instance using these structures when calling API functions directly (::p_api is not used). */
extern sci_b_uart_instance_ctrl_t g_uart_debug_tx_ctrl;
extern const uart_cfg_t g_uart_debug_tx_cfg;
extern const sci_b_uart_extended_cfg_t g_uart_debug_tx_cfg_extend;

#ifndef rzv_uart_debug_callback
void rzv_uart_debug_callback(uart_callback_args_t *p_args);
#endif
/** GTM Timer Instance */
extern const timer_instance_t gtm3;

/** Access the GTM instance using these structures when calling API functions directly (::p_api is not used). */
extern gtm_instance_ctrl_t gtm3_ctrl;
extern const timer_cfg_t gtm3_cfg;

#ifndef NULL
void NULL(timer_callback_args_t *p_args);
#endif
extern const i2c_master_cfg_t g_i2c_baro_cfg;
/* I2C on SCI Instance. */
extern const i2c_master_instance_t g_i2c_baro;
#ifndef rzv_sci_b_i2c_baro_callback
void rzv_sci_b_i2c_baro_callback(i2c_master_callback_args_t *p_args);
#endif

extern const sci_b_i2c_extended_cfg_t g_i2c_baro_cfg_extend;
extern sci_b_i2c_instance_ctrl_t g_i2c_baro_ctrl;
/* Transfer on DMAC Instance. */
extern const transfer_instance_t g_transfer9;

/** Access the DMAC instance using these structures when calling API functions directly (::p_api is not used). */
extern dmac_b_instance_ctrl_t g_transfer9_ctrl;
extern const transfer_cfg_t g_transfer9_cfg;

#ifndef g_uart_gps_rx_transfer_callback
void g_uart_gps_rx_transfer_callback(transfer_callback_args_t *p_args);
#endif
/* Transfer on DMAC Instance. */
extern const transfer_instance_t g_transfer8;

/** Access the DMAC instance using these structures when calling API functions directly (::p_api is not used). */
extern dmac_b_instance_ctrl_t g_transfer8_ctrl;
extern const transfer_cfg_t g_transfer8_cfg;

#ifndef g_uart_gps_tx_transfer_callback
void g_uart_gps_tx_transfer_callback(transfer_callback_args_t *p_args);
#endif
/** UART on SCI Instance. */
extern const uart_instance_t g_uart_gps;

/** Access the UART instance using these structures when calling API functions directly (::p_api is not used). */
extern sci_b_uart_instance_ctrl_t g_uart_gps_ctrl;
extern const uart_cfg_t g_uart_gps_cfg;
extern const sci_b_uart_extended_cfg_t g_uart_gps_cfg_extend;

#ifndef rzv_uart_gps_callback
void rzv_uart_gps_callback(uart_callback_args_t *p_args);
#endif
/* Transfer on DMAC Instance. */
extern const transfer_instance_t g_transfer7;

/** Access the DMAC instance using these structures when calling API functions directly (::p_api is not used). */
extern dmac_b_instance_ctrl_t g_transfer7_ctrl;
extern const transfer_cfg_t g_transfer7_cfg;

#ifndef g_uart_lidar_rx_transfer_callback
void g_uart_lidar_rx_transfer_callback(transfer_callback_args_t *p_args);
#endif
/* Transfer on DMAC Instance. */
extern const transfer_instance_t g_transfer6;

/** Access the DMAC instance using these structures when calling API functions directly (::p_api is not used). */
extern dmac_b_instance_ctrl_t g_transfer6_ctrl;
extern const transfer_cfg_t g_transfer6_cfg;

#ifndef g_uart_lidar_tx_transfer_callback
void g_uart_lidar_tx_transfer_callback(transfer_callback_args_t *p_args);
#endif
/** UART on SCI Instance. */
extern const uart_instance_t g_uart_lidar;

/** Access the UART instance using these structures when calling API functions directly (::p_api is not used). */
extern sci_b_uart_instance_ctrl_t g_uart_lidar_ctrl;
extern const uart_cfg_t g_uart_lidar_cfg;
extern const sci_b_uart_extended_cfg_t g_uart_lidar_cfg_extend;

#ifndef rzv_uart_lidar_callback
void rzv_uart_lidar_callback(uart_callback_args_t *p_args);
#endif
/* Transfer on DMAC Instance. */
extern const transfer_instance_t g_transfer5;

/** Access the DMAC instance using these structures when calling API functions directly (::p_api is not used). */
extern dmac_b_instance_ctrl_t g_transfer5_ctrl;
extern const transfer_cfg_t g_transfer5_cfg;

#ifndef g_uart_mav_rx_transfer_callback
void g_uart_mav_rx_transfer_callback(transfer_callback_args_t *p_args);
#endif
/* Transfer on DMAC Instance. */
extern const transfer_instance_t g_transfer4;

/** Access the DMAC instance using these structures when calling API functions directly (::p_api is not used). */
extern dmac_b_instance_ctrl_t g_transfer4_ctrl;
extern const transfer_cfg_t g_transfer4_cfg;

#ifndef g_uart_mav_tx_transfer_callback
void g_uart_mav_tx_transfer_callback(transfer_callback_args_t *p_args);
#endif
/** UART on SCI Instance. */
extern const uart_instance_t g_uart_mav;

/** Access the UART instance using these structures when calling API functions directly (::p_api is not used). */
extern sci_b_uart_instance_ctrl_t g_uart_mav_ctrl;
extern const uart_cfg_t g_uart_mav_cfg;
extern const sci_b_uart_extended_cfg_t g_uart_mav_cfg_extend;

#ifndef rzv_uart_mav_callback
void rzv_uart_mav_callback(uart_callback_args_t *p_args);
#endif
/** GTM Timer Instance */
extern const timer_instance_t gtm0;

/** Access the GTM instance using these structures when calling API functions directly (::p_api is not used). */
extern gtm_instance_ctrl_t gtm0_ctrl;
extern const timer_cfg_t gtm0_cfg;

#ifndef NULL
void NULL(timer_callback_args_t *p_args);
#endif
/** Timer on GPT Instance. */
extern const timer_instance_t g_timer4;

/** Access the GPT instance using these structures when calling API functions directly (::p_api is not used). */
extern gpt_instance_ctrl_t g_timer4_ctrl;
extern const timer_cfg_t g_timer4_cfg;

#ifndef NULL
void NULL(timer_callback_args_t *p_args);
#endif
/** Timer on GPT Instance. */
extern const timer_instance_t g_timer3;

/** Access the GPT instance using these structures when calling API functions directly (::p_api is not used). */
extern gpt_instance_ctrl_t g_timer3_ctrl;
extern const timer_cfg_t g_timer3_cfg;

#ifndef NULL
void NULL(timer_callback_args_t *p_args);
#endif
/** Timer on GPT Instance. */
extern const timer_instance_t g_timer2;

/** Access the GPT instance using these structures when calling API functions directly (::p_api is not used). */
extern gpt_instance_ctrl_t g_timer2_ctrl;
extern const timer_cfg_t g_timer2_cfg;

#ifndef NULL
void NULL(timer_callback_args_t *p_args);
#endif
/** Timer on GPT Instance. */
extern const timer_instance_t g_timer1;

/** Access the GPT instance using these structures when calling API functions directly (::p_api is not used). */
extern gpt_instance_ctrl_t g_timer1_ctrl;
extern const timer_cfg_t g_timer1_cfg;

#ifndef NULL
void NULL(timer_callback_args_t *p_args);
#endif
/** UART on SCI Instance. */
extern const uart_instance_t g_uart_rc;

/** Access the UART instance using these structures when calling API functions directly (::p_api is not used). */
extern sci_b_uart_instance_ctrl_t g_uart_rc_ctrl;
extern const uart_cfg_t g_uart_rc_cfg;
extern const sci_b_uart_extended_cfg_t g_uart_rc_cfg_extend;

#ifndef rzv_uart_rc_callback
void rzv_uart_rc_callback(uart_callback_args_t *p_args);
#endif
/** SPI on SPI Instance. */
extern const spi_instance_t g_spi_imu;

/** Access the SPI instance using these structures when calling API functions directly (::p_api is not used). */
extern spi_b_instance_ctrl_t g_spi_imu_ctrl;
extern const spi_cfg_t g_spi_imu_cfg;

/** Callback used by SPI Instance. */
#ifndef rzv_spi_imu_callback
void rzv_spi_imu_callback(spi_callback_args_t *p_args);
#endif

#define FSP_NOT_DEFINED (1)
#if (FSP_NOT_DEFINED == FSP_NOT_DEFINED)
#define g_spi_imu_P_TRANSFER_TX (NULL)
#else
    #define g_spi_imu_P_TRANSFER_TX (&FSP_NOT_DEFINED)
#endif
#if (FSP_NOT_DEFINED == FSP_NOT_DEFINED)
#define g_spi_imu_P_TRANSFER_RX (NULL)
#else
    #define g_spi_imu_P_TRANSFER_RX (&FSP_NOT_DEFINED)
#endif
#undef FSP_NOT_DEFINED
/** MHU Instance */
extern const mhu_instance_t g_mhu_b_ns0;

/** Access the MHU instance using these structures when calling API functions directly (::p_api is not used). */
extern mhu_b_ns_instance_ctrl_t g_mhu_b_ns0_ctrl;
extern const mhu_cfg_t g_mhu_b_ns0_cfg;

#ifndef NULL
void NULL(mhu_callback_args_t *p_args);
#endif
/** GTM Timer Instance */
extern const timer_instance_t gtm1;

/** Access the GTM instance using these structures when calling API functions directly (::p_api is not used). */
extern gtm_instance_ctrl_t gtm1_ctrl;
extern const timer_cfg_t gtm1_cfg;

#ifndef NULL
void NULL(timer_callback_args_t *p_args);
#endif
/** GTM Timer Instance */
extern const timer_instance_t gtm4;

/** Access the GTM instance using these structures when calling API functions directly (::p_api is not used). */
extern gtm_instance_ctrl_t gtm4_ctrl;
extern const timer_cfg_t gtm4_cfg;

#ifndef NULL
void NULL(timer_callback_args_t *p_args);
#endif
extern void vPortSetupTimerInterrupt(void); /* PRIVILEGED_FUNCTION */
#define portLOWEST_INTERRUPT_PRIORITY (14)
#define portGENERATED_GET_WAKEUP_IRQ
__STATIC_INLINE IRQn_Type vPortGetWakeUpIrq(void) {
	return GTM4_OSTM4INT_IRQn;
}
void hal_entry(void);
void g_hal_init(void);
FSP_FOOTER
#endif /* HAL_DATA_H_ */
