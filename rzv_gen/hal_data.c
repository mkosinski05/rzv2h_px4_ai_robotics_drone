/* generated HAL source file - do not edit */
#include "hal_data.h"

#define FSP_NOT_DEFINED (1)
#if (FSP_NOT_DEFINED) != (FSP_NOT_DEFINED)

/* If the transfer module is DMAC, define a DMAC transfer callback. */
#include "r_dmac_b.h"
extern void sci_b_uart_tx_dmac_callback(sci_b_uart_instance_ctrl_t * p_ctrl);
void g_uart_debug_tx_tx_transfer_callback (dmac_b_callback_args_t * p_args)
{
    if (TRANSFER_EVENT_TRANSFER_END == p_args->event)
    {
        sci_b_uart_tx_dmac_callback(&g_uart_debug_tx_ctrl);
    }
}
#endif

#if (FSP_NOT_DEFINED) != (FSP_NOT_DEFINED)

/* If the transfer module is DMAC, define a DMAC transfer callback. */
#include "r_dmac_b.h"
extern void sci_b_uart_rx_dmac_callback(sci_b_uart_instance_ctrl_t * p_ctrl);
void g_uart_debug_tx_rx_transfer_callback (dmac_b_callback_args_t * p_args)
{
    if (TRANSFER_EVENT_TRANSFER_END == p_args->event)
    {
        sci_b_uart_rx_dmac_callback(&g_uart_debug_tx_ctrl);
    }
}
#endif
#undef FSP_NOT_DEFINED

sci_b_uart_instance_ctrl_t g_uart_debug_tx_ctrl;

sci_b_baud_setting_t g_uart_debug_tx_baud_setting = {
/* Baud rate calculated with 0.469% error. */.baudrate_bits_b.abcse = 0,
		.baudrate_bits_b.abcs = 0, .baudrate_bits_b.bgdm = 1,
		.baudrate_bits_b.cks = 0, .baudrate_bits_b.brr = 53,
		.baudrate_bits_b.mddr = (uint8_t) 256, .baudrate_bits_b.brme = false };

/** UART extended configuration for UARTonSCI HAL driver */
const sci_b_uart_extended_cfg_t g_uart_debug_tx_cfg_extend = { .clock =
		SCI_B_UART_CLOCK_INT,
		.rx_edge_start = SCI_B_UART_START_BIT_FALLING_EDGE, .noise_cancel =
				SCI_B_UART_NOISE_CANCELLATION_DISABLE, .rx_fifo_trigger =
				SCI_B_UART_RX_FIFO_TRIGGER_MAX, .p_baud_setting =
				&g_uart_debug_tx_baud_setting, .flow_control =
				SCI_B_UART_FLOW_CONTROL_RTS,
#if 0xFF != 0xFF
                .flow_control_pin       = BSP_IO_PORT_FF_PIN_0xFF,
                #else
		.flow_control_pin = (bsp_io_port_pin_t) UINT16_MAX,
#endif
		.rs485_setting = { .enable = SCI_B_UART_RS485_DISABLE, .polarity =
				SCI_B_UART_RS485_DE_POLARITY_HIGH, .assertion_time = 1,
				.negation_time = 1, }, .half_data_setting = { .enable =
				SCI_B_UART_HALF_DATA_DISABLE }, };

/** UART interface configuration */
const uart_cfg_t g_uart_debug_tx_cfg = { .channel = 1, .data_bits =
		UART_DATA_BITS_8, .parity = UART_PARITY_OFF, .stop_bits =
		UART_STOP_BITS_1, .p_callback = rzv_uart_debug_callback, .p_context =
		NULL, .p_extend = &g_uart_debug_tx_cfg_extend,
#define FSP_NOT_DEFINED (1)
#if (FSP_NOT_DEFINED == FSP_NOT_DEFINED)
		.p_transfer_tx = NULL,
#else
    .p_transfer_tx       = &FSP_NOT_DEFINED,
#endif
#if (FSP_NOT_DEFINED == FSP_NOT_DEFINED)
		.p_transfer_rx = NULL,
#else
    .p_transfer_rx       = &FSP_NOT_DEFINED,
#endif
#undef FSP_NOT_DEFINED
		.rxi_ipl = 14, .txi_ipl = 14, .tei_ipl = 14, .eri_ipl = 14, .rxi_irq =
				SCI1_RXI_IRQn, .txi_irq = SCI1_TXI_IRQn, .tei_irq =
				SCI1_TEI_IRQn, .eri_irq = SCI1_ERI_IRQn, };

/* Instance structure to use this module. */
const uart_instance_t g_uart_debug_tx = { .p_ctrl = &g_uart_debug_tx_ctrl,
		.p_cfg = &g_uart_debug_tx_cfg, .p_api = &g_uart_on_sci_b };
gtm_instance_ctrl_t gtm3_ctrl;
const gtm_extended_cfg_t gtm3_extend = { .generate_interrupt_when_starts =
		GTM_GIWS_TYPE_DISABLED, .gtm_mode = GTM_TIMER_MODE_INTERVAL, };
const timer_cfg_t gtm3_cfg = { .mode = TIMER_MODE_PERIODIC, .period_counts =
		(uint32_t) 0x1869f /* Actual period: 0.001 seconds. */, .channel = 3,
		.p_callback = NULL, .p_context = NULL, .cycle_end_ipl = 14, .p_extend =
				&gtm3_extend,
#if defined(VECTOR_NUMBER_GTM3_COUNTER_OVERFLOW)
    .cycle_end_irq       = VECTOR_NUMBER_GTM3_COUNTER_OVERFLOW,
#else
		.cycle_end_irq = GTM3_OSTM3INT_IRQn,
#endif
		};
/* Instance structure to use this module. */
const timer_instance_t gtm3 = { .p_ctrl = &gtm3_ctrl, .p_cfg = &gtm3_cfg,
		.p_api = &g_timer_on_gtm };
#include "r_sci_b_i2c_cfg.h"
sci_b_i2c_instance_ctrl_t g_i2c_baro_ctrl;
const sci_b_i2c_extended_cfg_t g_i2c_baro_cfg_extend =
		{
				/* Actual calculated bitrate: 99981. Actual SDA delay: 300.00 ns. */.clock_settings.clk_divisor_value =
						0, .clock_settings.brr_value = 20,
				.clock_settings.mddr_value = 172,
				.clock_settings.bitrate_modulation = true,
				.clock_settings.cycles_value = 30, .clock_settings.snfr_value =
						(1), .clock_settings.clock_source = 0, };

const i2c_master_cfg_t g_i2c_baro_cfg = { .channel = 7, .rate =
		I2C_MASTER_RATE_STANDARD, .slave = 0x76, .addr_mode =
		I2C_MASTER_ADDR_MODE_7BIT,
#define FSP_NOT_DEFINED (1)
#if (FSP_NOT_DEFINED == FSP_NOT_DEFINED)
		.p_transfer_tx = NULL,
#else
    .p_transfer_tx       = &FSP_NOT_DEFINED,
#endif
#if (FSP_NOT_DEFINED == FSP_NOT_DEFINED)
		.p_transfer_rx = NULL,
#else
    .p_transfer_rx       = &FSP_NOT_DEFINED,
#endif
#undef FSP_NOT_DEFINED
		.p_callback = rzv_sci_b_i2c_baro_callback, .p_context = NULL,
#if SCI_I2C_CFG_DMAC_ENABLE
  .rxi_irq = SCI7_RXI_IRQn,
#else
		.rxi_irq = FSP_INVALID_VECTOR,
#endif
		.txi_irq = SCI7_TXI_IRQn, .tei_irq = SCI7_TEI_IRQn, .ipl = 14,
		.p_extend = &g_i2c_baro_cfg_extend, };
/* Instance structure to use this module. */
const i2c_master_instance_t g_i2c_baro = { .p_ctrl = &g_i2c_baro_ctrl, .p_cfg =
		&g_i2c_baro_cfg, .p_api = &g_i2c_master_on_sci_b };
dmac_b_instance_ctrl_t g_transfer9_ctrl;
dmac_b_register_set_setting_t g_transfer9_next1_register_setting = { .p_dest =
		NULL, .p_src = NULL, .length = 1 };
transfer_info_t g_transfer9_info = { .dest_addr_mode =
		TRANSFER_ADDR_MODE_INCREMENTED, .src_addr_mode =
		TRANSFER_ADDR_MODE_FIXED, .mode = TRANSFER_MODE_NORMAL, .p_dest =
		(void*) NULL, .p_src = (void const*) NULL, .length = 0, .src_size =
		TRANSFER_SIZE_1_BYTE, .dest_size = TRANSFER_SIZE_1_BYTE, .p_next1_src =
		NULL, .p_next1_dest = NULL, .next1_length = 1 };
const dmac_b_extended_cfg_t g_transfer9_extend = { .unit = 0, .channel = 9,
#if 1 != BSP_IRQ_DISABLED
		.dmac_int_irq = DMAC_B0_DMAINT9_IRQn,
#else
    .dmac_int_irq           = FSP_INVALID_VECTOR,
#endif
		.dmac_int_ipl = 14,

		.activation_source = DMAC_TRIGGER_EVENT_SCI9_RXI, .ack_mode =
				DMAC_B_ACK_MODE_MASK_DACK_OUTPUT, .dreq_input_pin = 0x7F,
		.ack_output_pin = 0x7F, .tend_output_pin = 0x7F,
		.external_detection_mode = DMAC_B_EXTERNAL_DETECTION_LOW_LEVEL,
		.internal_detection_mode = DMAC_B_INTERNAL_DETECTION_NO_DETECTION,
		.activation_request_source_select =
				DMAC_B_REQUEST_DIRECTION_SOURCE_MODULE,

		.dmac_mode = DMAC_B_MODE_SELECT_REGISTER, .continuous_setting =
				DMAC_B_CONTINUOUS_SETTING_TRANSFER_ONCE, .transfer_interval = 0,
		.channel_scheduling = DMAC_B_CHANNEL_SCHEDULING_FIXED,

		.p_callback = g_uart_gps_rx_transfer_callback, .p_context = NULL };
const transfer_cfg_t g_transfer9_cfg = { .p_info = &g_transfer9_info,
		.p_extend = &g_transfer9_extend, };
/* Instance structure to use this module. */
const transfer_instance_t g_transfer9 = { .p_ctrl = &g_transfer9_ctrl, .p_cfg =
		&g_transfer9_cfg, .p_api = &g_transfer_on_dmac_b };
dmac_b_instance_ctrl_t g_transfer8_ctrl;
dmac_b_register_set_setting_t g_transfer8_next1_register_setting = { .p_dest =
		NULL, .p_src = NULL, .length = 1 };
transfer_info_t g_transfer8_info = { .dest_addr_mode = TRANSFER_ADDR_MODE_FIXED,
		.src_addr_mode = TRANSFER_ADDR_MODE_INCREMENTED, .mode =
				TRANSFER_MODE_NORMAL, .p_dest = (void*) NULL, .p_src =
				(void const*) NULL, .length = 0, .src_size =
				TRANSFER_SIZE_1_BYTE, .dest_size = TRANSFER_SIZE_1_BYTE,
		.p_next1_src = NULL, .p_next1_dest = NULL, .next1_length = 1 };
const dmac_b_extended_cfg_t g_transfer8_extend = { .unit = 0, .channel = 8,
#if 1 != BSP_IRQ_DISABLED
		.dmac_int_irq = DMAC_B0_DMAINT8_IRQn,
#else
    .dmac_int_irq           = FSP_INVALID_VECTOR,
#endif
		.dmac_int_ipl = 14,

		.activation_source = DMAC_TRIGGER_EVENT_SCI9_TXI, .ack_mode =
				DMAC_B_ACK_MODE_MASK_DACK_OUTPUT, .dreq_input_pin = 0x7F,
		.ack_output_pin = 0x7F, .tend_output_pin = 0x7F,
		.external_detection_mode = DMAC_B_EXTERNAL_DETECTION_LOW_LEVEL,
		.internal_detection_mode = DMAC_B_INTERNAL_DETECTION_NO_DETECTION,
		.activation_request_source_select =
				DMAC_B_REQUEST_DIRECTION_SOURCE_MODULE,

		.dmac_mode = DMAC_B_MODE_SELECT_REGISTER, .continuous_setting =
				DMAC_B_CONTINUOUS_SETTING_TRANSFER_ONCE, .transfer_interval = 0,
		.channel_scheduling = DMAC_B_CHANNEL_SCHEDULING_FIXED,

		.p_callback = g_uart_gps_tx_transfer_callback, .p_context = NULL };
const transfer_cfg_t g_transfer8_cfg = { .p_info = &g_transfer8_info,
		.p_extend = &g_transfer8_extend, };
/* Instance structure to use this module. */
const transfer_instance_t g_transfer8 = { .p_ctrl = &g_transfer8_ctrl, .p_cfg =
		&g_transfer8_cfg, .p_api = &g_transfer_on_dmac_b };
#define FSP_NOT_DEFINED (1)
#if (FSP_NOT_DEFINED) != (g_transfer8)

/* If the transfer module is DMAC, define a DMAC transfer callback. */
#include "r_dmac_b.h"
extern void sci_b_uart_tx_dmac_callback(sci_b_uart_instance_ctrl_t *p_ctrl);
void g_uart_gps_tx_transfer_callback(dmac_b_callback_args_t *p_args) {
	if (TRANSFER_EVENT_TRANSFER_END == p_args->event) {
		sci_b_uart_tx_dmac_callback(&g_uart_gps_ctrl);
	}
}
#endif

#if (FSP_NOT_DEFINED) != (g_transfer9)

/* If the transfer module is DMAC, define a DMAC transfer callback. */
#include "r_dmac_b.h"
extern void sci_b_uart_rx_dmac_callback(sci_b_uart_instance_ctrl_t *p_ctrl);
void g_uart_gps_rx_transfer_callback(dmac_b_callback_args_t *p_args) {
	if (TRANSFER_EVENT_TRANSFER_END == p_args->event) {
		sci_b_uart_rx_dmac_callback(&g_uart_gps_ctrl);
	}
}
#endif
#undef FSP_NOT_DEFINED

sci_b_uart_instance_ctrl_t g_uart_gps_ctrl;

sci_b_baud_setting_t g_uart_gps_baud_setting = {
/* Baud rate calculated with 0.469% error. */.baudrate_bits_b.abcse = 0,
		.baudrate_bits_b.abcs = 0, .baudrate_bits_b.bgdm = 1,
		.baudrate_bits_b.cks = 0, .baudrate_bits_b.brr = 53,
		.baudrate_bits_b.mddr = (uint8_t) 256, .baudrate_bits_b.brme = false };

/** UART extended configuration for UARTonSCI HAL driver */
const sci_b_uart_extended_cfg_t g_uart_gps_cfg_extend = { .clock =
		SCI_B_UART_CLOCK_INT,
		.rx_edge_start = SCI_B_UART_START_BIT_FALLING_EDGE, .noise_cancel =
				SCI_B_UART_NOISE_CANCELLATION_DISABLE, .rx_fifo_trigger =
				SCI_B_UART_RX_FIFO_TRIGGER_8, .p_baud_setting =
				&g_uart_gps_baud_setting, .flow_control =
				SCI_B_UART_FLOW_CONTROL_RTS,
#if 0xFF != 0xFF
                .flow_control_pin       = BSP_IO_PORT_FF_PIN_0xFF,
                #else
		.flow_control_pin = (bsp_io_port_pin_t) UINT16_MAX,
#endif
		.rs485_setting = { .enable = SCI_B_UART_RS485_DISABLE, .polarity =
				SCI_B_UART_RS485_DE_POLARITY_HIGH, .assertion_time = 1,
				.negation_time = 1, }, .half_data_setting = { .enable =
				SCI_B_UART_HALF_DATA_DISABLE }, };

/** UART interface configuration */
const uart_cfg_t g_uart_gps_cfg = { .channel = 9, .data_bits = UART_DATA_BITS_8,
		.parity = UART_PARITY_OFF, .stop_bits = UART_STOP_BITS_1, .p_callback =
				rzv_uart_gps_callback, .p_context = NULL, .p_extend =
				&g_uart_gps_cfg_extend,
#define FSP_NOT_DEFINED (1)
#if (FSP_NOT_DEFINED == g_transfer8)
    .p_transfer_tx       = NULL,
#else
		.p_transfer_tx = &g_transfer8,
#endif
#if (FSP_NOT_DEFINED == g_transfer9)
    .p_transfer_rx       = NULL,
#else
		.p_transfer_rx = &g_transfer9,
#endif
#undef FSP_NOT_DEFINED
		.rxi_ipl = 14, .txi_ipl = 14, .tei_ipl = 14, .eri_ipl = 14, .rxi_irq =
				SCI9_RXI_IRQn, .txi_irq = SCI9_TXI_IRQn, .tei_irq =
				SCI9_TEI_IRQn, .eri_irq = SCI9_ERI_IRQn, };

/* Instance structure to use this module. */
const uart_instance_t g_uart_gps = { .p_ctrl = &g_uart_gps_ctrl, .p_cfg =
		&g_uart_gps_cfg, .p_api = &g_uart_on_sci_b };
dmac_b_instance_ctrl_t g_transfer7_ctrl;
dmac_b_register_set_setting_t g_transfer7_next1_register_setting = { .p_dest =
		NULL, .p_src = NULL, .length = 1 };
transfer_info_t g_transfer7_info = { .dest_addr_mode =
		TRANSFER_ADDR_MODE_INCREMENTED, .src_addr_mode =
		TRANSFER_ADDR_MODE_FIXED, .mode = TRANSFER_MODE_NORMAL, .p_dest =
		(void*) NULL, .p_src = (void const*) NULL, .length = 0, .src_size =
		TRANSFER_SIZE_1_BYTE, .dest_size = TRANSFER_SIZE_1_BYTE, .p_next1_src =
		NULL, .p_next1_dest = NULL, .next1_length = 1 };
const dmac_b_extended_cfg_t g_transfer7_extend = { .unit = 0, .channel = 7,
#if 1 != BSP_IRQ_DISABLED
		.dmac_int_irq = DMAC_B0_DMAINT7_IRQn,
#else
    .dmac_int_irq           = FSP_INVALID_VECTOR,
#endif
		.dmac_int_ipl = 14,

		.activation_source = DMAC_TRIGGER_EVENT_SCI4_RXI, .ack_mode =
				DMAC_B_ACK_MODE_MASK_DACK_OUTPUT, .dreq_input_pin = 0x7F,
		.ack_output_pin = 0x7F, .tend_output_pin = 0x7F,
		.external_detection_mode = DMAC_B_EXTERNAL_DETECTION_LOW_LEVEL,
		.internal_detection_mode = DMAC_B_INTERNAL_DETECTION_NO_DETECTION,
		.activation_request_source_select =
				DMAC_B_REQUEST_DIRECTION_SOURCE_MODULE,

		.dmac_mode = DMAC_B_MODE_SELECT_REGISTER, .continuous_setting =
				DMAC_B_CONTINUOUS_SETTING_TRANSFER_ONCE, .transfer_interval = 0,
		.channel_scheduling = DMAC_B_CHANNEL_SCHEDULING_FIXED,

		.p_callback = g_uart_lidar_rx_transfer_callback, .p_context = NULL };
const transfer_cfg_t g_transfer7_cfg = { .p_info = &g_transfer7_info,
		.p_extend = &g_transfer7_extend, };
/* Instance structure to use this module. */
const transfer_instance_t g_transfer7 = { .p_ctrl = &g_transfer7_ctrl, .p_cfg =
		&g_transfer7_cfg, .p_api = &g_transfer_on_dmac_b };
dmac_b_instance_ctrl_t g_transfer6_ctrl;
dmac_b_register_set_setting_t g_transfer6_next1_register_setting = { .p_dest =
		NULL, .p_src = NULL, .length = 1 };
transfer_info_t g_transfer6_info = { .dest_addr_mode = TRANSFER_ADDR_MODE_FIXED,
		.src_addr_mode = TRANSFER_ADDR_MODE_INCREMENTED, .mode =
				TRANSFER_MODE_NORMAL, .p_dest = (void*) NULL, .p_src =
				(void const*) NULL, .length = 0, .src_size =
				TRANSFER_SIZE_1_BYTE, .dest_size = TRANSFER_SIZE_1_BYTE,
		.p_next1_src = NULL, .p_next1_dest = NULL, .next1_length = 1 };
const dmac_b_extended_cfg_t g_transfer6_extend = { .unit = 0, .channel = 6,
#if 1 != BSP_IRQ_DISABLED
		.dmac_int_irq = DMAC_B0_DMAINT6_IRQn,
#else
    .dmac_int_irq           = FSP_INVALID_VECTOR,
#endif
		.dmac_int_ipl = 14,

		.activation_source = DMAC_TRIGGER_EVENT_SCI4_TXI, .ack_mode =
				DMAC_B_ACK_MODE_MASK_DACK_OUTPUT, .dreq_input_pin = 0x7F,
		.ack_output_pin = 0x7F, .tend_output_pin = 0x7F,
		.external_detection_mode = DMAC_B_EXTERNAL_DETECTION_LOW_LEVEL,
		.internal_detection_mode = DMAC_B_INTERNAL_DETECTION_NO_DETECTION,
		.activation_request_source_select =
				DMAC_B_REQUEST_DIRECTION_SOURCE_MODULE,

		.dmac_mode = DMAC_B_MODE_SELECT_REGISTER, .continuous_setting =
				DMAC_B_CONTINUOUS_SETTING_TRANSFER_ONCE, .transfer_interval = 0,
		.channel_scheduling = DMAC_B_CHANNEL_SCHEDULING_FIXED,

		.p_callback = g_uart_lidar_tx_transfer_callback, .p_context = NULL };
const transfer_cfg_t g_transfer6_cfg = { .p_info = &g_transfer6_info,
		.p_extend = &g_transfer6_extend, };
/* Instance structure to use this module. */
const transfer_instance_t g_transfer6 = { .p_ctrl = &g_transfer6_ctrl, .p_cfg =
		&g_transfer6_cfg, .p_api = &g_transfer_on_dmac_b };
#define FSP_NOT_DEFINED (1)
#if (FSP_NOT_DEFINED) != (g_transfer6)

/* If the transfer module is DMAC, define a DMAC transfer callback. */
#include "r_dmac_b.h"
extern void sci_b_uart_tx_dmac_callback(sci_b_uart_instance_ctrl_t *p_ctrl);
void g_uart_lidar_tx_transfer_callback(dmac_b_callback_args_t *p_args) {
	if (TRANSFER_EVENT_TRANSFER_END == p_args->event) {
		sci_b_uart_tx_dmac_callback(&g_uart_lidar_ctrl);
	}
}
#endif

#if (FSP_NOT_DEFINED) != (g_transfer7)

/* If the transfer module is DMAC, define a DMAC transfer callback. */
#include "r_dmac_b.h"
extern void sci_b_uart_rx_dmac_callback(sci_b_uart_instance_ctrl_t *p_ctrl);
void g_uart_lidar_rx_transfer_callback(dmac_b_callback_args_t *p_args) {
	if (TRANSFER_EVENT_TRANSFER_END == p_args->event) {
		sci_b_uart_rx_dmac_callback(&g_uart_lidar_ctrl);
	}
}
#endif
#undef FSP_NOT_DEFINED

sci_b_uart_instance_ctrl_t g_uart_lidar_ctrl;

sci_b_baud_setting_t g_uart_lidar_baud_setting = {
/* Baud rate calculated with 0.469% error. */.baudrate_bits_b.abcse = 0,
		.baudrate_bits_b.abcs = 0, .baudrate_bits_b.bgdm = 1,
		.baudrate_bits_b.cks = 0, .baudrate_bits_b.brr = 53,
		.baudrate_bits_b.mddr = (uint8_t) 256, .baudrate_bits_b.brme = false };

/** UART extended configuration for UARTonSCI HAL driver */
const sci_b_uart_extended_cfg_t g_uart_lidar_cfg_extend = { .clock =
		SCI_B_UART_CLOCK_INT,
		.rx_edge_start = SCI_B_UART_START_BIT_FALLING_EDGE, .noise_cancel =
				SCI_B_UART_NOISE_CANCELLATION_DISABLE, .rx_fifo_trigger =
				SCI_B_UART_RX_FIFO_TRIGGER_4, .p_baud_setting =
				&g_uart_lidar_baud_setting, .flow_control =
				SCI_B_UART_FLOW_CONTROL_RTS,
#if 0xFF != 0xFF
                .flow_control_pin       = BSP_IO_PORT_FF_PIN_0xFF,
                #else
		.flow_control_pin = (bsp_io_port_pin_t) UINT16_MAX,
#endif
		.rs485_setting = { .enable = SCI_B_UART_RS485_DISABLE, .polarity =
				SCI_B_UART_RS485_DE_POLARITY_HIGH, .assertion_time = 1,
				.negation_time = 1, }, .half_data_setting = { .enable =
				SCI_B_UART_HALF_DATA_DISABLE }, };

/** UART interface configuration */
const uart_cfg_t g_uart_lidar_cfg = { .channel = 4, .data_bits =
		UART_DATA_BITS_8, .parity = UART_PARITY_OFF, .stop_bits =
		UART_STOP_BITS_1, .p_callback = rzv_uart_lidar_callback, .p_context =
		NULL, .p_extend = &g_uart_lidar_cfg_extend,
#define FSP_NOT_DEFINED (1)
#if (FSP_NOT_DEFINED == g_transfer6)
    .p_transfer_tx       = NULL,
#else
		.p_transfer_tx = &g_transfer6,
#endif
#if (FSP_NOT_DEFINED == g_transfer7)
    .p_transfer_rx       = NULL,
#else
		.p_transfer_rx = &g_transfer7,
#endif
#undef FSP_NOT_DEFINED
		.rxi_ipl = 14, .txi_ipl = 14, .tei_ipl = 14, .eri_ipl = 14, .rxi_irq =
				SCI4_RXI_IRQn, .txi_irq = SCI4_TXI_IRQn, .tei_irq =
				SCI4_TEI_IRQn, .eri_irq = SCI4_ERI_IRQn, };

/* Instance structure to use this module. */
const uart_instance_t g_uart_lidar = { .p_ctrl = &g_uart_lidar_ctrl, .p_cfg =
		&g_uart_lidar_cfg, .p_api = &g_uart_on_sci_b };
dmac_b_instance_ctrl_t g_transfer5_ctrl;
dmac_b_register_set_setting_t g_transfer5_next1_register_setting = { .p_dest =
		NULL, .p_src = NULL, .length = 1 };
transfer_info_t g_transfer5_info = { .dest_addr_mode =
		TRANSFER_ADDR_MODE_INCREMENTED, .src_addr_mode =
		TRANSFER_ADDR_MODE_FIXED, .mode = TRANSFER_MODE_NORMAL, .p_dest =
		(void*) NULL, .p_src = (void const*) NULL, .length = 0, .src_size =
		TRANSFER_SIZE_1_BYTE, .dest_size = TRANSFER_SIZE_1_BYTE, .p_next1_src =
		NULL, .p_next1_dest = NULL, .next1_length = 1 };
const dmac_b_extended_cfg_t g_transfer5_extend = { .unit = 0, .channel = 5,
#if 1 != BSP_IRQ_DISABLED
		.dmac_int_irq = DMAC_B0_DMAINT5_IRQn,
#else
    .dmac_int_irq           = FSP_INVALID_VECTOR,
#endif
		.dmac_int_ipl = 14,

		.activation_source = DMAC_TRIGGER_EVENT_SCI5_RXI, .ack_mode =
				DMAC_B_ACK_MODE_MASK_DACK_OUTPUT, .dreq_input_pin = 0x7F,
		.ack_output_pin = 0x7F, .tend_output_pin = 0x7F,
		.external_detection_mode = DMAC_B_EXTERNAL_DETECTION_LOW_LEVEL,
		.internal_detection_mode = DMAC_B_INTERNAL_DETECTION_NO_DETECTION,
		.activation_request_source_select =
				DMAC_B_REQUEST_DIRECTION_SOURCE_MODULE,

		.dmac_mode = DMAC_B_MODE_SELECT_REGISTER, .continuous_setting =
				DMAC_B_CONTINUOUS_SETTING_TRANSFER_ONCE, .transfer_interval = 0,
		.channel_scheduling = DMAC_B_CHANNEL_SCHEDULING_FIXED,

		.p_callback = g_uart_mav_rx_transfer_callback, .p_context = NULL };
const transfer_cfg_t g_transfer5_cfg = { .p_info = &g_transfer5_info,
		.p_extend = &g_transfer5_extend, };
/* Instance structure to use this module. */
const transfer_instance_t g_transfer5 = { .p_ctrl = &g_transfer5_ctrl, .p_cfg =
		&g_transfer5_cfg, .p_api = &g_transfer_on_dmac_b };
dmac_b_instance_ctrl_t g_transfer4_ctrl;
dmac_b_register_set_setting_t g_transfer4_next1_register_setting = { .p_dest =
		NULL, .p_src = NULL, .length = 1 };
transfer_info_t g_transfer4_info = { .dest_addr_mode = TRANSFER_ADDR_MODE_FIXED,
		.src_addr_mode = TRANSFER_ADDR_MODE_INCREMENTED, .mode =
				TRANSFER_MODE_NORMAL, .p_dest = (void*) NULL, .p_src =
				(void const*) NULL, .length = 0, .src_size =
				TRANSFER_SIZE_1_BYTE, .dest_size = TRANSFER_SIZE_1_BYTE,
		.p_next1_src = NULL, .p_next1_dest = NULL, .next1_length = 1 };
const dmac_b_extended_cfg_t g_transfer4_extend = { .unit = 0, .channel = 4,
#if 1 != BSP_IRQ_DISABLED
		.dmac_int_irq = DMAC_B0_DMAINT4_IRQn,
#else
    .dmac_int_irq           = FSP_INVALID_VECTOR,
#endif
		.dmac_int_ipl = 14,

		.activation_source = DMAC_TRIGGER_EVENT_SCI5_TXI, .ack_mode =
				DMAC_B_ACK_MODE_MASK_DACK_OUTPUT, .dreq_input_pin = 0x7F,
		.ack_output_pin = 0x7F, .tend_output_pin = 0x7F,
		.external_detection_mode = DMAC_B_EXTERNAL_DETECTION_LOW_LEVEL,
		.internal_detection_mode = DMAC_B_INTERNAL_DETECTION_NO_DETECTION,
		.activation_request_source_select =
				DMAC_B_REQUEST_DIRECTION_SOURCE_MODULE,

		.dmac_mode = DMAC_B_MODE_SELECT_REGISTER, .continuous_setting =
				DMAC_B_CONTINUOUS_SETTING_TRANSFER_ONCE, .transfer_interval = 0,
		.channel_scheduling = DMAC_B_CHANNEL_SCHEDULING_FIXED,

		.p_callback = g_uart_mav_tx_transfer_callback, .p_context = NULL };
const transfer_cfg_t g_transfer4_cfg = { .p_info = &g_transfer4_info,
		.p_extend = &g_transfer4_extend, };
/* Instance structure to use this module. */
const transfer_instance_t g_transfer4 = { .p_ctrl = &g_transfer4_ctrl, .p_cfg =
		&g_transfer4_cfg, .p_api = &g_transfer_on_dmac_b };
#define FSP_NOT_DEFINED (1)
#if (FSP_NOT_DEFINED) != (g_transfer4)

/* If the transfer module is DMAC, define a DMAC transfer callback. */
#include "r_dmac_b.h"
extern void sci_b_uart_tx_dmac_callback(sci_b_uart_instance_ctrl_t *p_ctrl);
void g_uart_mav_tx_transfer_callback(dmac_b_callback_args_t *p_args) {
	if (TRANSFER_EVENT_TRANSFER_END == p_args->event) {
		sci_b_uart_tx_dmac_callback(&g_uart_mav_ctrl);
	}
}
#endif

#if (FSP_NOT_DEFINED) != (g_transfer5)

/* If the transfer module is DMAC, define a DMAC transfer callback. */
#include "r_dmac_b.h"
extern void sci_b_uart_rx_dmac_callback(sci_b_uart_instance_ctrl_t *p_ctrl);
void g_uart_mav_rx_transfer_callback(dmac_b_callback_args_t *p_args) {
	if (TRANSFER_EVENT_TRANSFER_END == p_args->event) {
		sci_b_uart_rx_dmac_callback(&g_uart_mav_ctrl);
	}
}
#endif
#undef FSP_NOT_DEFINED

sci_b_uart_instance_ctrl_t g_uart_mav_ctrl;

sci_b_baud_setting_t g_uart_mav_baud_setting = {
/* Baud rate calculated with 0.469% error. */.baudrate_bits_b.abcse = 0,
		.baudrate_bits_b.abcs = 0, .baudrate_bits_b.bgdm = 1,
		.baudrate_bits_b.cks = 0, .baudrate_bits_b.brr = 107,
		.baudrate_bits_b.mddr = (uint8_t) 256, .baudrate_bits_b.brme = false };

/** UART extended configuration for UARTonSCI HAL driver */
const sci_b_uart_extended_cfg_t g_uart_mav_cfg_extend = { .clock =
		SCI_B_UART_CLOCK_INT,
		.rx_edge_start = SCI_B_UART_START_BIT_FALLING_EDGE, .noise_cancel =
				SCI_B_UART_NOISE_CANCELLATION_ENABLE, .rx_fifo_trigger =
				SCI_B_UART_RX_FIFO_TRIGGER_8, .p_baud_setting =
				&g_uart_mav_baud_setting, .flow_control =
				SCI_B_UART_FLOW_CONTROL_RTS,
#if 0xFF != 0xFF
                .flow_control_pin       = BSP_IO_PORT_FF_PIN_0xFF,
                #else
		.flow_control_pin = (bsp_io_port_pin_t) UINT16_MAX,
#endif
		.rs485_setting = { .enable = SCI_B_UART_RS485_DISABLE, .polarity =
				SCI_B_UART_RS485_DE_POLARITY_HIGH, .assertion_time = 1,
				.negation_time = 1, }, .half_data_setting = { .enable =
				SCI_B_UART_HALF_DATA_DISABLE }, };

/** UART interface configuration */
const uart_cfg_t g_uart_mav_cfg = { .channel = 5, .data_bits = UART_DATA_BITS_8,
		.parity = UART_PARITY_OFF, .stop_bits = UART_STOP_BITS_1, .p_callback =
				rzv_uart_mav_callback, .p_context = NULL, .p_extend =
				&g_uart_mav_cfg_extend,
#define FSP_NOT_DEFINED (1)
#if (FSP_NOT_DEFINED == g_transfer4)
    .p_transfer_tx       = NULL,
#else
		.p_transfer_tx = &g_transfer4,
#endif
#if (FSP_NOT_DEFINED == g_transfer5)
    .p_transfer_rx       = NULL,
#else
		.p_transfer_rx = &g_transfer5,
#endif
#undef FSP_NOT_DEFINED
		.rxi_ipl = 14, .txi_ipl = 14, .tei_ipl = 14, .eri_ipl = 14, .rxi_irq =
				SCI5_RXI_IRQn, .txi_irq = SCI5_TXI_IRQn, .tei_irq =
				SCI5_TEI_IRQn, .eri_irq = SCI5_ERI_IRQn, };

/* Instance structure to use this module. */
const uart_instance_t g_uart_mav = { .p_ctrl = &g_uart_mav_ctrl, .p_cfg =
		&g_uart_mav_cfg, .p_api = &g_uart_on_sci_b };
gtm_instance_ctrl_t gtm0_ctrl;
const gtm_extended_cfg_t gtm0_extend = { .generate_interrupt_when_starts =
		GTM_GIWS_TYPE_DISABLED, .gtm_mode = GTM_TIMER_MODE_INTERVAL, };
const timer_cfg_t gtm0_cfg = { .mode = TIMER_MODE_PERIODIC, .period_counts =
		(uint32_t) 0x1869f /* Actual period: 0.001 seconds. */, .channel = 0,
		.p_callback = NULL, .p_context = NULL, .cycle_end_ipl = 14, .p_extend =
				&gtm0_extend,
#if defined(VECTOR_NUMBER_GTM0_COUNTER_OVERFLOW)
    .cycle_end_irq       = VECTOR_NUMBER_GTM0_COUNTER_OVERFLOW,
#else
		.cycle_end_irq = GTM0_OSTM0INT_IRQn,
#endif
		};
/* Instance structure to use this module. */
const timer_instance_t gtm0 = { .p_ctrl = &gtm0_ctrl, .p_cfg = &gtm0_cfg,
		.p_api = &g_timer_on_gtm };
gpt_instance_ctrl_t g_timer4_ctrl;
#if 0
const gpt_extended_pwm_cfg_t g_timer4_pwm_extend =
{
#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .trough_irq          = GPT10_UNF_IRQn,
#else
    .trough_irq       = FSP_INVALID_VECTOR,
#endif
    .trough_ipl          = 4,

    .poeg_link           = GPT_POEG_LINK_POEG0,
    .output_disable      = (gpt_output_disable_t) ( GPT_OUTPUT_DISABLE_NONE),
    .adc_trigger         = (gpt_adc_trigger_t) ( GPT_ADC_TRIGGER_NONE),
    .dead_time_count_up  = 0,
    .dead_time_count_down = 0,
    .adc_a_compare_match = 0,
    .adc_b_compare_match = 0,
    .interrupt_skip_source = GPT_INTERRUPT_SKIP_SOURCE_NONE,
    .interrupt_skip_count  = GPT_INTERRUPT_SKIP_COUNT_0,
    .interrupt_skip_adc    = GPT_INTERRUPT_SKIP_ADC_NONE,
    .gtioca_disable_setting = GPT_GTIOC_DISABLE_PROHIBITED,
    .gtiocb_disable_setting = GPT_GTIOC_DISABLE_PROHIBITED,
};
#endif
const gpt_extended_cfg_t g_timer4_extend =
		{
				.gtioca = { .output_enabled = false, .stop_level =
						GPT_PIN_LEVEL_LOW }, .gtiocb = { .output_enabled = true,
						.stop_level = GPT_PIN_LEVEL_LOW }, .start_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .stop_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .clear_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .count_up_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .count_down_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .capture_a_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .capture_b_source =
						(gpt_source_t)(GPT_SOURCE_NONE),

#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .capture_a_irq       = GPT10_CCMPA_IRQn,
#else
				.capture_a_irq = FSP_INVALID_VECTOR,
#endif
				.capture_a_ipl = 4,

#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .capture_b_irq       = GPT10_CCMPB_IRQn,
#else
				.capture_b_irq = FSP_INVALID_VECTOR,
#endif
				.capture_b_ipl = 4,

#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .dead_time_irq       = GPT10_GTDEI_IRQn,
#else
				.dead_time_irq = FSP_INVALID_VECTOR,
#endif
				.dead_time_ipl = 4,

				.compare_match_value = { /* CMP_A */0x0, /* CMP_B */0x0 },
				.compare_match_status = (0U << 1U) | 0U,

				.capture_filter_gtioca = GPT_CAPTURE_FILTER_NONE,
				.capture_filter_gtiocb = GPT_CAPTURE_FILTER_NONE,
#if 0
    .p_pwm_cfg                   = &g_timer4_pwm_extend,
#else
				.p_pwm_cfg = NULL,
#endif
#if 0
    .gtior_setting.gtior_b.gtioa  = (0U << 4U) | (0U << 2U) | (0U << 0U),
    .gtior_setting.gtior_b.oadflt = (uint32_t) GPT_PIN_LEVEL_LOW,
    .gtior_setting.gtior_b.oahld  = 0U,
    .gtior_setting.gtior_b.oae    = (uint32_t) false,
    .gtior_setting.gtior_b.oadf   = (uint32_t) GPT_GTIOC_DISABLE_PROHIBITED,
    .gtior_setting.gtior_b.nfaen  = ((uint32_t) GPT_CAPTURE_FILTER_NONE & 1U),
    .gtior_setting.gtior_b.nfcsa  = ((uint32_t) GPT_CAPTURE_FILTER_NONE >> 1U),
    .gtior_setting.gtior_b.gtiob  = (0U << 4U) | (0U << 2U) | (0U << 0U),
    .gtior_setting.gtior_b.obdflt = (uint32_t) GPT_PIN_LEVEL_LOW,
    .gtior_setting.gtior_b.obhld  = 0U,
    .gtior_setting.gtior_b.obe    = (uint32_t) true,
    .gtior_setting.gtior_b.obdf   = (uint32_t) GPT_GTIOC_DISABLE_PROHIBITED,
    .gtior_setting.gtior_b.nfben  = ((uint32_t) GPT_CAPTURE_FILTER_NONE & 1U),
    .gtior_setting.gtior_b.nfcsb  = ((uint32_t) GPT_CAPTURE_FILTER_NONE >> 1U),
#else
				.gtior_setting.gtior = 0U,
#endif
		};
const timer_cfg_t g_timer4_cfg = { .mode = TIMER_MODE_PWM,
/* Actual period: 0.02 seconds. Actual duty: 5%. */.period_counts =
		(uint32_t) 0x3d0900, .duty_cycle_counts = 0x30d40, .source_div =
		(timer_source_div_t) 0, .channel = 10, .p_callback = NULL,
/** If NULL then do not add & */
#if defined(NULL)
    .p_context           = NULL,
#else
		.p_context = &NULL,
#endif
		.p_extend = &g_timer4_extend,
#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .cycle_end_irq       = GPT10_OVF_IRQn,
#else
		.cycle_end_irq = FSP_INVALID_VECTOR,
#endif
		.cycle_end_ipl = 4, };
/* Instance structure to use this module. */
const timer_instance_t g_timer4 = { .p_ctrl = &g_timer4_ctrl, .p_cfg =
		&g_timer4_cfg, .p_api = &g_timer_on_gpt };
gpt_instance_ctrl_t g_timer3_ctrl;
#if 0
const gpt_extended_pwm_cfg_t g_timer3_pwm_extend =
{
#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .trough_irq          = GPT9_UNF_IRQn,
#else
    .trough_irq       = FSP_INVALID_VECTOR,
#endif
    .trough_ipl          = 4,

    .poeg_link           = GPT_POEG_LINK_POEG0,
    .output_disable      = (gpt_output_disable_t) ( GPT_OUTPUT_DISABLE_NONE),
    .adc_trigger         = (gpt_adc_trigger_t) ( GPT_ADC_TRIGGER_NONE),
    .dead_time_count_up  = 0,
    .dead_time_count_down = 0,
    .adc_a_compare_match = 0,
    .adc_b_compare_match = 0,
    .interrupt_skip_source = GPT_INTERRUPT_SKIP_SOURCE_NONE,
    .interrupt_skip_count  = GPT_INTERRUPT_SKIP_COUNT_0,
    .interrupt_skip_adc    = GPT_INTERRUPT_SKIP_ADC_NONE,
    .gtioca_disable_setting = GPT_GTIOC_DISABLE_PROHIBITED,
    .gtiocb_disable_setting = GPT_GTIOC_DISABLE_PROHIBITED,
};
#endif
const gpt_extended_cfg_t g_timer3_extend =
		{ .gtioca = { .output_enabled = true, .stop_level = GPT_PIN_LEVEL_LOW },
				.gtiocb = { .output_enabled = false, .stop_level =
						GPT_PIN_LEVEL_LOW }, .start_source = (gpt_source_t)(
						GPT_SOURCE_NONE), .stop_source = (gpt_source_t)(
						GPT_SOURCE_NONE), .clear_source = (gpt_source_t)(
						GPT_SOURCE_NONE), .count_up_source = (gpt_source_t)(
						GPT_SOURCE_NONE), .count_down_source = (gpt_source_t)(
						GPT_SOURCE_NONE), .capture_a_source = (gpt_source_t)(
						GPT_SOURCE_NONE), .capture_b_source = (gpt_source_t)(
						GPT_SOURCE_NONE),

#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .capture_a_irq       = GPT9_CCMPA_IRQn,
#else
				.capture_a_irq = FSP_INVALID_VECTOR,
#endif
				.capture_a_ipl = 4,

#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .capture_b_irq       = GPT9_CCMPB_IRQn,
#else
				.capture_b_irq = FSP_INVALID_VECTOR,
#endif
				.capture_b_ipl = 4,

#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .dead_time_irq       = GPT9_GTDEI_IRQn,
#else
				.dead_time_irq = FSP_INVALID_VECTOR,
#endif
				.dead_time_ipl = 4,

				.compare_match_value = { /* CMP_A */0x0, /* CMP_B */0x0 },
				.compare_match_status = (0U << 1U) | 0U,

				.capture_filter_gtioca = GPT_CAPTURE_FILTER_NONE,
				.capture_filter_gtiocb = GPT_CAPTURE_FILTER_NONE,
#if 0
    .p_pwm_cfg                   = &g_timer3_pwm_extend,
#else
				.p_pwm_cfg = NULL,
#endif
#if 0
    .gtior_setting.gtior_b.gtioa  = (0U << 4U) | (0U << 2U) | (0U << 0U),
    .gtior_setting.gtior_b.oadflt = (uint32_t) GPT_PIN_LEVEL_LOW,
    .gtior_setting.gtior_b.oahld  = 0U,
    .gtior_setting.gtior_b.oae    = (uint32_t) true,
    .gtior_setting.gtior_b.oadf   = (uint32_t) GPT_GTIOC_DISABLE_PROHIBITED,
    .gtior_setting.gtior_b.nfaen  = ((uint32_t) GPT_CAPTURE_FILTER_NONE & 1U),
    .gtior_setting.gtior_b.nfcsa  = ((uint32_t) GPT_CAPTURE_FILTER_NONE >> 1U),
    .gtior_setting.gtior_b.gtiob  = (0U << 4U) | (0U << 2U) | (0U << 0U),
    .gtior_setting.gtior_b.obdflt = (uint32_t) GPT_PIN_LEVEL_LOW,
    .gtior_setting.gtior_b.obhld  = 0U,
    .gtior_setting.gtior_b.obe    = (uint32_t) false,
    .gtior_setting.gtior_b.obdf   = (uint32_t) GPT_GTIOC_DISABLE_PROHIBITED,
    .gtior_setting.gtior_b.nfben  = ((uint32_t) GPT_CAPTURE_FILTER_NONE & 1U),
    .gtior_setting.gtior_b.nfcsb  = ((uint32_t) GPT_CAPTURE_FILTER_NONE >> 1U),
#else
				.gtior_setting.gtior = 0U,
#endif
		};
const timer_cfg_t g_timer3_cfg = { .mode = TIMER_MODE_PWM,
/* Actual period: 0.02 seconds. Actual duty: 5%. */.period_counts =
		(uint32_t) 0x3d0900, .duty_cycle_counts = 0x30d40, .source_div =
		(timer_source_div_t) 0, .channel = 9, .p_callback = NULL,
/** If NULL then do not add & */
#if defined(NULL)
    .p_context           = NULL,
#else
		.p_context = &NULL,
#endif
		.p_extend = &g_timer3_extend,
#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .cycle_end_irq       = GPT9_OVF_IRQn,
#else
		.cycle_end_irq = FSP_INVALID_VECTOR,
#endif
		.cycle_end_ipl = 4, };
/* Instance structure to use this module. */
const timer_instance_t g_timer3 = { .p_ctrl = &g_timer3_ctrl, .p_cfg =
		&g_timer3_cfg, .p_api = &g_timer_on_gpt };
gpt_instance_ctrl_t g_timer2_ctrl;
#if 0
const gpt_extended_pwm_cfg_t g_timer2_pwm_extend =
{
#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .trough_irq          = GPT7_UNF_IRQn,
#else
    .trough_irq       = FSP_INVALID_VECTOR,
#endif
    .trough_ipl          = 4,

    .poeg_link           = GPT_POEG_LINK_POEG0,
    .output_disable      = (gpt_output_disable_t) ( GPT_OUTPUT_DISABLE_NONE),
    .adc_trigger         = (gpt_adc_trigger_t) ( GPT_ADC_TRIGGER_NONE),
    .dead_time_count_up  = 0,
    .dead_time_count_down = 0,
    .adc_a_compare_match = 0,
    .adc_b_compare_match = 0,
    .interrupt_skip_source = GPT_INTERRUPT_SKIP_SOURCE_NONE,
    .interrupt_skip_count  = GPT_INTERRUPT_SKIP_COUNT_0,
    .interrupt_skip_adc    = GPT_INTERRUPT_SKIP_ADC_NONE,
    .gtioca_disable_setting = GPT_GTIOC_DISABLE_PROHIBITED,
    .gtiocb_disable_setting = GPT_GTIOC_DISABLE_PROHIBITED,
};
#endif
const gpt_extended_cfg_t g_timer2_extend =
		{
				.gtioca = { .output_enabled = false, .stop_level =
						GPT_PIN_LEVEL_LOW }, .gtiocb = { .output_enabled = true,
						.stop_level = GPT_PIN_LEVEL_LOW }, .start_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .stop_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .clear_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .count_up_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .count_down_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .capture_a_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .capture_b_source =
						(gpt_source_t)(GPT_SOURCE_NONE),

#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .capture_a_irq       = GPT7_CCMPA_IRQn,
#else
				.capture_a_irq = FSP_INVALID_VECTOR,
#endif
				.capture_a_ipl = 4,

#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .capture_b_irq       = GPT7_CCMPB_IRQn,
#else
				.capture_b_irq = FSP_INVALID_VECTOR,
#endif
				.capture_b_ipl = 4,

#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .dead_time_irq       = GPT7_GTDEI_IRQn,
#else
				.dead_time_irq = FSP_INVALID_VECTOR,
#endif
				.dead_time_ipl = 4,

				.compare_match_value = { /* CMP_A */0x0, /* CMP_B */0x0 },
				.compare_match_status = (0U << 1U) | 0U,

				.capture_filter_gtioca = GPT_CAPTURE_FILTER_NONE,
				.capture_filter_gtiocb = GPT_CAPTURE_FILTER_NONE,
#if 0
    .p_pwm_cfg                   = &g_timer2_pwm_extend,
#else
				.p_pwm_cfg = NULL,
#endif
#if 0
    .gtior_setting.gtior_b.gtioa  = (0U << 4U) | (0U << 2U) | (0U << 0U),
    .gtior_setting.gtior_b.oadflt = (uint32_t) GPT_PIN_LEVEL_LOW,
    .gtior_setting.gtior_b.oahld  = 0U,
    .gtior_setting.gtior_b.oae    = (uint32_t) false,
    .gtior_setting.gtior_b.oadf   = (uint32_t) GPT_GTIOC_DISABLE_PROHIBITED,
    .gtior_setting.gtior_b.nfaen  = ((uint32_t) GPT_CAPTURE_FILTER_NONE & 1U),
    .gtior_setting.gtior_b.nfcsa  = ((uint32_t) GPT_CAPTURE_FILTER_NONE >> 1U),
    .gtior_setting.gtior_b.gtiob  = (0U << 4U) | (0U << 2U) | (0U << 0U),
    .gtior_setting.gtior_b.obdflt = (uint32_t) GPT_PIN_LEVEL_LOW,
    .gtior_setting.gtior_b.obhld  = 0U,
    .gtior_setting.gtior_b.obe    = (uint32_t) true,
    .gtior_setting.gtior_b.obdf   = (uint32_t) GPT_GTIOC_DISABLE_PROHIBITED,
    .gtior_setting.gtior_b.nfben  = ((uint32_t) GPT_CAPTURE_FILTER_NONE & 1U),
    .gtior_setting.gtior_b.nfcsb  = ((uint32_t) GPT_CAPTURE_FILTER_NONE >> 1U),
#else
				.gtior_setting.gtior = 0U,
#endif
		};
const timer_cfg_t g_timer2_cfg = { .mode = TIMER_MODE_PWM,
/* Actual period: 0.02 seconds. Actual duty: 5%. */.period_counts =
		(uint32_t) 0x3d0900, .duty_cycle_counts = 0x30d40, .source_div =
		(timer_source_div_t) 0, .channel = 7, .p_callback = NULL,
/** If NULL then do not add & */
#if defined(NULL)
    .p_context           = NULL,
#else
		.p_context = &NULL,
#endif
		.p_extend = &g_timer2_extend,
#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .cycle_end_irq       = GPT7_OVF_IRQn,
#else
		.cycle_end_irq = FSP_INVALID_VECTOR,
#endif
		.cycle_end_ipl = 4, };
/* Instance structure to use this module. */
const timer_instance_t g_timer2 = { .p_ctrl = &g_timer2_ctrl, .p_cfg =
		&g_timer2_cfg, .p_api = &g_timer_on_gpt };
gpt_instance_ctrl_t g_timer1_ctrl;
#if 0
const gpt_extended_pwm_cfg_t g_timer1_pwm_extend =
{
#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .trough_irq          = GPT6_UNF_IRQn,
#else
    .trough_irq       = FSP_INVALID_VECTOR,
#endif
    .trough_ipl          = 4,

    .poeg_link           = GPT_POEG_LINK_POEG0,
    .output_disable      = (gpt_output_disable_t) ( GPT_OUTPUT_DISABLE_NONE),
    .adc_trigger         = (gpt_adc_trigger_t) ( GPT_ADC_TRIGGER_NONE),
    .dead_time_count_up  = 0,
    .dead_time_count_down = 0,
    .adc_a_compare_match = 0,
    .adc_b_compare_match = 0,
    .interrupt_skip_source = GPT_INTERRUPT_SKIP_SOURCE_NONE,
    .interrupt_skip_count  = GPT_INTERRUPT_SKIP_COUNT_0,
    .interrupt_skip_adc    = GPT_INTERRUPT_SKIP_ADC_NONE,
    .gtioca_disable_setting = GPT_GTIOC_DISABLE_PROHIBITED,
    .gtiocb_disable_setting = GPT_GTIOC_DISABLE_PROHIBITED,
};
#endif
const gpt_extended_cfg_t g_timer1_extend =
		{ .gtioca = { .output_enabled = true, .stop_level = GPT_PIN_LEVEL_LOW },
				.gtiocb = { .output_enabled = false, .stop_level =
						GPT_PIN_LEVEL_LOW }, .start_source = (gpt_source_t)(
						GPT_SOURCE_NONE), .stop_source = (gpt_source_t)(
						GPT_SOURCE_NONE), .clear_source = (gpt_source_t)(
						GPT_SOURCE_NONE), .count_up_source = (gpt_source_t)(
						GPT_SOURCE_NONE), .count_down_source = (gpt_source_t)(
						GPT_SOURCE_NONE), .capture_a_source = (gpt_source_t)(
						GPT_SOURCE_NONE), .capture_b_source = (gpt_source_t)(
						GPT_SOURCE_NONE),

#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .capture_a_irq       = GPT6_CCMPA_IRQn,
#else
				.capture_a_irq = FSP_INVALID_VECTOR,
#endif
				.capture_a_ipl = 4,

#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .capture_b_irq       = GPT6_CCMPB_IRQn,
#else
				.capture_b_irq = FSP_INVALID_VECTOR,
#endif
				.capture_b_ipl = 4,

#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .dead_time_irq       = GPT6_GTDEI_IRQn,
#else
				.dead_time_irq = FSP_INVALID_VECTOR,
#endif
				.dead_time_ipl = 4,

				.compare_match_value = { /* CMP_A */0x0, /* CMP_B */0x0 },
				.compare_match_status = (0U << 1U) | 0U,

				.capture_filter_gtioca = GPT_CAPTURE_FILTER_NONE,
				.capture_filter_gtiocb = GPT_CAPTURE_FILTER_NONE,
#if 0
    .p_pwm_cfg                   = &g_timer1_pwm_extend,
#else
				.p_pwm_cfg = NULL,
#endif
#if 0
    .gtior_setting.gtior_b.gtioa  = (0U << 4U) | (0U << 2U) | (0U << 0U),
    .gtior_setting.gtior_b.oadflt = (uint32_t) GPT_PIN_LEVEL_LOW,
    .gtior_setting.gtior_b.oahld  = 0U,
    .gtior_setting.gtior_b.oae    = (uint32_t) true,
    .gtior_setting.gtior_b.oadf   = (uint32_t) GPT_GTIOC_DISABLE_PROHIBITED,
    .gtior_setting.gtior_b.nfaen  = ((uint32_t) GPT_CAPTURE_FILTER_NONE & 1U),
    .gtior_setting.gtior_b.nfcsa  = ((uint32_t) GPT_CAPTURE_FILTER_NONE >> 1U),
    .gtior_setting.gtior_b.gtiob  = (0U << 4U) | (0U << 2U) | (0U << 0U),
    .gtior_setting.gtior_b.obdflt = (uint32_t) GPT_PIN_LEVEL_LOW,
    .gtior_setting.gtior_b.obhld  = 0U,
    .gtior_setting.gtior_b.obe    = (uint32_t) false,
    .gtior_setting.gtior_b.obdf   = (uint32_t) GPT_GTIOC_DISABLE_PROHIBITED,
    .gtior_setting.gtior_b.nfben  = ((uint32_t) GPT_CAPTURE_FILTER_NONE & 1U),
    .gtior_setting.gtior_b.nfcsb  = ((uint32_t) GPT_CAPTURE_FILTER_NONE >> 1U),
#else
				.gtior_setting.gtior = 0U,
#endif
		};
const timer_cfg_t g_timer1_cfg = { .mode = TIMER_MODE_PWM,
/* Actual period: 0.02 seconds. Actual duty: 5%. */.period_counts =
		(uint32_t) 0x3d0900, .duty_cycle_counts = 0x30d40, .source_div =
		(timer_source_div_t) 0, .channel = 6, .p_callback = NULL,
/** If NULL then do not add & */
#if defined(NULL)
    .p_context           = NULL,
#else
		.p_context = &NULL,
#endif
		.p_extend = &g_timer1_extend,
#if (BSP_IRQ_DISABLED) != (BSP_IRQ_DISABLED)
    .cycle_end_irq       = GPT6_OVF_IRQn,
#else
		.cycle_end_irq = FSP_INVALID_VECTOR,
#endif
		.cycle_end_ipl = 4, };
/* Instance structure to use this module. */
const timer_instance_t g_timer1 = { .p_ctrl = &g_timer1_ctrl, .p_cfg =
		&g_timer1_cfg, .p_api = &g_timer_on_gpt };
#define FSP_NOT_DEFINED (1)
#if (FSP_NOT_DEFINED) != (FSP_NOT_DEFINED)

/* If the transfer module is DMAC, define a DMAC transfer callback. */
#include "r_dmac_b.h"
extern void sci_b_uart_tx_dmac_callback(sci_b_uart_instance_ctrl_t * p_ctrl);
void g_uart_rc_tx_transfer_callback (dmac_b_callback_args_t * p_args)
{
    if (TRANSFER_EVENT_TRANSFER_END == p_args->event)
    {
        sci_b_uart_tx_dmac_callback(&g_uart_rc_ctrl);
    }
}
#endif

#if (FSP_NOT_DEFINED) != (FSP_NOT_DEFINED)

/* If the transfer module is DMAC, define a DMAC transfer callback. */
#include "r_dmac_b.h"
extern void sci_b_uart_rx_dmac_callback(sci_b_uart_instance_ctrl_t * p_ctrl);
void g_uart_rc_rx_transfer_callback (dmac_b_callback_args_t * p_args)
{
    if (TRANSFER_EVENT_TRANSFER_END == p_args->event)
    {
        sci_b_uart_rx_dmac_callback(&g_uart_rc_ctrl);
    }
}
#endif
#undef FSP_NOT_DEFINED

sci_b_uart_instance_ctrl_t g_uart_rc_ctrl;

sci_b_baud_setting_t g_uart_rc_baud_setting = {
/* Baud rate calculated with 0.806% error. */.baudrate_bits_b.abcse = 0,
		.baudrate_bits_b.abcs = 0, .baudrate_bits_b.bgdm = 1,
		.baudrate_bits_b.cks = 0, .baudrate_bits_b.brr = 61,
		.baudrate_bits_b.mddr = (uint8_t) 256, .baudrate_bits_b.brme = false };

/** UART extended configuration for UARTonSCI HAL driver */
const sci_b_uart_extended_cfg_t g_uart_rc_cfg_extend = { .clock =
		SCI_B_UART_CLOCK_INT,
		.rx_edge_start = SCI_B_UART_START_BIT_FALLING_EDGE, .noise_cancel =
				SCI_B_UART_NOISE_CANCELLATION_ENABLE, .rx_fifo_trigger =
				SCI_B_UART_RX_FIFO_TRIGGER_1, .p_baud_setting =
				&g_uart_rc_baud_setting, .flow_control =
				SCI_B_UART_FLOW_CONTROL_RTS,
#if 0xFF != 0xFF
                .flow_control_pin       = BSP_IO_PORT_FF_PIN_0xFF,
                #else
		.flow_control_pin = (bsp_io_port_pin_t) UINT16_MAX,
#endif
		.rs485_setting = { .enable = SCI_B_UART_RS485_DISABLE, .polarity =
				SCI_B_UART_RS485_DE_POLARITY_HIGH, .assertion_time = 1,
				.negation_time = 1, }, .half_data_setting = { .enable =
				SCI_B_UART_HALF_DATA_DISABLE }, };

/** UART interface configuration */
const uart_cfg_t g_uart_rc_cfg = { .channel = 6, .data_bits = UART_DATA_BITS_8,
		.parity = UART_PARITY_EVEN, .stop_bits = UART_STOP_BITS_2, .p_callback =
				rzv_uart_rc_callback, .p_context = NULL, .p_extend =
				&g_uart_rc_cfg_extend,
#define FSP_NOT_DEFINED (1)
#if (FSP_NOT_DEFINED == FSP_NOT_DEFINED)
		.p_transfer_tx = NULL,
#else
    .p_transfer_tx       = &FSP_NOT_DEFINED,
#endif
#if (FSP_NOT_DEFINED == FSP_NOT_DEFINED)
		.p_transfer_rx = NULL,
#else
    .p_transfer_rx       = &FSP_NOT_DEFINED,
#endif
#undef FSP_NOT_DEFINED
		.rxi_ipl = 14, .txi_ipl = 14, .tei_ipl = 14, .eri_ipl = 14, .rxi_irq =
				SCI6_RXI_IRQn, .txi_irq = SCI6_TXI_IRQn, .tei_irq =
				SCI6_TEI_IRQn, .eri_irq = SCI6_ERI_IRQn, };

/* Instance structure to use this module. */
const uart_instance_t g_uart_rc = { .p_ctrl = &g_uart_rc_ctrl, .p_cfg =
		&g_uart_rc_cfg, .p_api = &g_uart_on_sci_b };
#define FSP_NOT_DEFINED (UINT32_MAX)
#if (FSP_NOT_DEFINED) != (FSP_NOT_DEFINED)

/* If the transfer module is DMAC, define a DMAC transfer callback. */
#include "r_dmac_b.h"
extern void spi_b_tx_dmac_callback(spi_b_instance_ctrl_t * p_ctrl);

void g_spi_imu_tx_transfer_callback (dmac_b_callback_args_t * p_args)
{
    FSP_PARAMETER_NOT_USED(p_args);
    spi_b_tx_dmac_callback(&g_spi_imu_ctrl);
}
#endif

#if (FSP_NOT_DEFINED) != (FSP_NOT_DEFINED)

/* If the transfer module is DMAC, define a DMAC transfer callback. */
#include "r_dmac_b.h"
extern void spi_b_rx_dmac_callback(spi_b_instance_ctrl_t * p_ctrl);

void g_spi_imu_rx_transfer_callback (dmac_b_callback_args_t * p_args)
{
    FSP_PARAMETER_NOT_USED(p_args);
    spi_b_rx_dmac_callback(&g_spi_imu_ctrl);
}
#endif
#undef FSP_NOT_DEFINED

spi_b_instance_ctrl_t g_spi_imu_ctrl;

/** SPI extended configuration for SPI HAL driver */
const spi_b_extended_cfg_t g_spi_imu_ext_cfg = { .spi_clksyn =
		SPI_B_SSL_MODE_SPI, .spi_comm = SPI_B_COMMUNICATION_FULL_DUPLEX,
		.ssl_polarity = SPI_B_SSLP_LOW, .ssl_select = SPI_B_SSL_SELECT_SSL0,
		.mosi_idle = SPI_B_MOSI_IDLE_VALUE_FIXING_DISABLE, .parity =
				SPI_B_PARITY_MODE_DISABLE, .byte_swap = SPI_B_BYTE_SWAP_DISABLE,
		.clock_source = SPI_B_CLOCK_SOURCE_PCLK, .spck_div = {
		/* Actual calculated bitrate: 1000000. */.spbr = 99, .brdv = 0 },
		.spck_delay = SPI_B_DELAY_COUNT_4, .ssl_negation_delay =
				SPI_B_DELAY_COUNT_4, .next_access_delay = SPI_B_DELAY_COUNT_4,
		.ssl_level_keep = SPI_B_SSL_LEVEL_KEEP_ENABLE,
		.transmit_fifo_threshold = 0, .receive_fifo_threshold = 0,
		.receive_data_ready_detect_adjustment = 0 };

/** SPI configuration for SPI HAL driver */
const spi_cfg_t g_spi_imu_cfg = { .channel = 0,

.rxi_irq = SPI0_RXI_IRQn, .txi_irq = SPI0_TXI_IRQn, .tei_irq = SPI0_CE_IRQn,
		.eri_irq = SPI0_ERI_IRQn,

		.rxi_ipl = 14, .txi_ipl = 14, .tei_ipl = 14, .eri_ipl = 14,

		.operating_mode = SPI_MODE_MASTER,

		.clk_phase = SPI_CLK_PHASE_EDGE_ODD, .clk_polarity =
				SPI_CLK_POLARITY_LOW,

		.mode_fault = SPI_MODE_FAULT_ERROR_DISABLE, .bit_order =
				SPI_BIT_ORDER_MSB_FIRST, .p_transfer_tx =
				g_spi_imu_P_TRANSFER_TX, .p_transfer_rx =
				g_spi_imu_P_TRANSFER_RX, .p_callback = rzv_spi_imu_callback,

		.p_context = NULL, .p_extend = (void*) &g_spi_imu_ext_cfg, };

/* Instance structure to use this module. */
const spi_instance_t g_spi_imu = { .p_ctrl = &g_spi_imu_ctrl, .p_cfg =
		&g_spi_imu_cfg, .p_api = &g_spi_on_spi_b };
mhu_b_ns_instance_ctrl_t g_mhu_b_ns0_ctrl;
const mhu_cfg_t g_mhu_b_ns0_cfg = { .channel = 3, .rx_ipl = 14, .rx_irq =
		MHU_MSG3_NS_IRQn, .p_callback = NULL, .p_shared_memory = 0, .p_context =
		NULL, };
/* Instance structure to use this module. */
const mhu_instance_t g_mhu_b_ns0 = { .p_ctrl = &g_mhu_b_ns0_ctrl, .p_cfg =
		&g_mhu_b_ns0_cfg, .p_api = &g_mhu_b_ns_on_mhu_b_ns };
gtm_instance_ctrl_t gtm1_ctrl;
const gtm_extended_cfg_t gtm1_extend = { .generate_interrupt_when_starts =
		GTM_GIWS_TYPE_DISABLED, .gtm_mode = GTM_TIMER_MODE_INTERVAL, };
const timer_cfg_t gtm1_cfg = { .mode = TIMER_MODE_PERIODIC, .period_counts =
		(uint32_t) 0x1869f /* Actual period: 0.001 seconds. */, .channel = 1,
		.p_callback = NULL, .p_context = NULL, .cycle_end_ipl = 14, .p_extend =
				&gtm1_extend,
#if defined(VECTOR_NUMBER_GTM1_COUNTER_OVERFLOW)
    .cycle_end_irq       = VECTOR_NUMBER_GTM1_COUNTER_OVERFLOW,
#else
		.cycle_end_irq = GTM1_OSTM1INT_IRQn,
#endif
		};
/* Instance structure to use this module. */
const timer_instance_t gtm1 = { .p_ctrl = &gtm1_ctrl, .p_cfg = &gtm1_cfg,
		.p_api = &g_timer_on_gtm };
gtm_instance_ctrl_t gtm4_ctrl;
const gtm_extended_cfg_t gtm4_extend = { .generate_interrupt_when_starts =
		GTM_GIWS_TYPE_DISABLED, .gtm_mode = GTM_TIMER_MODE_INTERVAL, };
const timer_cfg_t gtm4_cfg = { .mode = TIMER_MODE_PERIODIC, .period_counts =
		(uint32_t) 0x1869f /* Actual period: 0.001 seconds. */, .channel = 4,
		.p_callback = NULL, .p_context = NULL, .cycle_end_ipl = 14, .p_extend =
				&gtm4_extend,
#if defined(VECTOR_NUMBER_GTM4_COUNTER_OVERFLOW)
    .cycle_end_irq       = VECTOR_NUMBER_GTM4_COUNTER_OVERFLOW,
#else
		.cycle_end_irq = GTM4_OSTM4INT_IRQn,
#endif
		};
/* Instance structure to use this module. */
const timer_instance_t gtm4 = { .p_ctrl = &gtm4_ctrl, .p_cfg = &gtm4_cfg,
		.p_api = &g_timer_on_gtm };
extern void SysTick_Handler(timer_callback_args_t *p_args);
void vPortSetupTimerInterrupt(void) /* PRIVILEGED_FUNCTION */
{
	/* Stop and reset the SysTick. */
	gtm4.p_api->open(gtm4.p_ctrl, gtm4.p_cfg);
	/* Configure SysTick to interrupt at the requested rate. */
	gtm4.p_api->callbackSet(gtm4.p_ctrl, SysTick_Handler, NULL, NULL);
	/* Start the SysTick. */
	gtm4.p_api->start(gtm4.p_ctrl);
#if (configUSE_TICKLESS_IDLE == 1)
 #error Set configUSE_TICKLESS_IDLE = 0. Tickless Idle is not supported
#endif                                 /* configUSE_TICKLESS_IDLE */

}
void vPortConfigureTimerForRunTimeStatus(void) {
#if configGENERATE_RUN_TIME_STATS
    /* Stop and reset the Status Timer. */
    gtm1.p_api->open(gtm1.p_ctrl, gtm1.p_cfg);
    /* Start the Status Timer. */
    gtm1.p_api->start(gtm1.p_ctrl);
#endif
}

/* Count clock = 100MHz
 10-bits-right-shift makes 10.24us counting interval */
#define runtimeCLOCK_SCALE_SHIFT    ( 10 )

/* GTM overflows 32bit */
#define runtimeOVERFLOW_SHIFT       ( 32 - runtimeCLOCK_SCALE_SHIFT )
unsigned long ulGetRunTimeCounterValue(void) {
#if configGENERATE_RUN_TIME_STATS
    static unsigned long ulLastCounterValue = 0UL, ulOverflows = 0;
    unsigned long ulValueNow = 0;
    timer_status_t timer_status;

    /* Get count value */
    if (FSP_SUCCESS == gtm1.p_api->statusGet(gtm1.p_ctrl, &timer_status))
    {
        ulValueNow = timer_status.counter;

        /* Has the value overflowed since it was last read. */
        if( ulValueNow < ulLastCounterValue )
        {
            ulOverflows++;
        }
        ulLastCounterValue = ulValueNow;

        /* move the count value to  */
        ulValueNow >>= runtimeCLOCK_SCALE_SHIFT;
        ulValueNow += ulOverflows << runtimeOVERFLOW_SHIFT;
    }

    return ulValueNow;
#else
	return 0;
#endif
}
void g_hal_init(void) {
	g_common_init();
}
