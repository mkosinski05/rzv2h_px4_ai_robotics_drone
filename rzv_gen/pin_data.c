/* generated pin source file - do not edit */
#include "bsp_api.h"
#include "r_ioport.h"

extern const ioport_extend_cfg_t g_ioport_cfg_extend;

const ioport_pin_cfg_t g_bsp_pin_cfg_data[] = { { .pin = BSP_IO_PORT_05_PIN_02,
		.pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B01
				| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
				| (uint32_t) IOPORT_CFG_SLEW_RATE_FAST
				| (uint32_t) IOPORT_PERIPHERAL_MODE1) }, { .pin =
		BSP_IO_PORT_05_PIN_03, .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B01
		| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
		| (uint32_t) IOPORT_CFG_SLEW_RATE_SLOW
		| (uint32_t) IOPORT_PERIPHERAL_MODE11) }, {
		.pin = BSP_IO_PORT_07_PIN_00, .pin_cfg =
				((uint32_t) IOPORT_CFG_DRIVE_B01
						| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
						| (uint32_t) IOPORT_CFG_SLEW_RATE_FAST
						| (uint32_t) IOPORT_PERIPHERAL_MODE1) }, { .pin =
		BSP_IO_PORT_07_PIN_01, .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B01
		| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
		| (uint32_t) IOPORT_CFG_SLEW_RATE_FAST
		| (uint32_t) IOPORT_PERIPHERAL_MODE1) }, { .pin = BSP_IO_PORT_07_PIN_02,
		.pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B01
				| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
				| (uint32_t) IOPORT_CFG_SLEW_RATE_FAST
				| (uint32_t) IOPORT_PERIPHERAL_MODE1) }, { .pin =
		BSP_IO_PORT_07_PIN_03, .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B01
		| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
		| (uint32_t) IOPORT_CFG_SLEW_RATE_FAST
		| (uint32_t) IOPORT_PERIPHERAL_MODE1) }, { .pin = BSP_IO_PORT_07_PIN_05,
		.pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B01
				| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
				| (uint32_t) IOPORT_CFG_SLEW_RATE_FAST
				| (uint32_t) IOPORT_PERIPHERAL_MODE1) }, { .pin =
		BSP_IO_PORT_07_PIN_06, .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B01
		| (uint32_t) IOPORT_CFG_NOISE_FILTER_ON
		| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
		| (uint32_t) IOPORT_CFG_SLEW_RATE_FAST
		| (uint32_t) IOPORT_PERIPHERAL_MODE1) }, { .pin = BSP_IO_PORT_07_PIN_07,
		.pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B01
				| (uint32_t) IOPORT_CFG_NOISE_FILTER_ON
				| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
				| (uint32_t) IOPORT_CFG_SLEW_RATE_FAST
				| (uint32_t) IOPORT_PERIPHERAL_MODE1) }, { .pin =
		BSP_IO_PORT_08_PIN_02, .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B01
		| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
		| (uint32_t) IOPORT_CFG_SLEW_RATE_FAST
		| (uint32_t) IOPORT_PERIPHERAL_MODE6) }, { .pin = BSP_IO_PORT_08_PIN_03,
		.pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B01
				| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
				| (uint32_t) IOPORT_CFG_SLEW_RATE_FAST
				| (uint32_t) IOPORT_PERIPHERAL_MODE6) }, { .pin =
		BSP_IO_PORT_09_PIN_00, .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B11
		| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
		| (uint32_t) IOPORT_CFG_SLEW_RATE_SLOW
		| (uint32_t) IOPORT_PERIPHERAL_MODE1) }, { .pin = BSP_IO_PORT_09_PIN_01,
		.pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B11
				| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
				| (uint32_t) IOPORT_CFG_SLEW_RATE_SLOW
				| (uint32_t) IOPORT_PERIPHERAL_MODE1) }, { .pin =
		BSP_IO_PORT_09_PIN_02, .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B11
		| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
		| (uint32_t) IOPORT_CFG_SLEW_RATE_SLOW
		| (uint32_t) IOPORT_PERIPHERAL_MODE1) }, { .pin = BSP_IO_PORT_09_PIN_03,
		.pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B11
				| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
				| (uint32_t) IOPORT_CFG_SLEW_RATE_SLOW
				| (uint32_t) IOPORT_PERIPHERAL_MODE1) }, { .pin =
		BSP_IO_PORT_09_PIN_04, .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B11
		| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
		| (uint32_t) IOPORT_CFG_SLEW_RATE_SLOW
		| (uint32_t) IOPORT_PERIPHERAL_MODE1) }, { .pin = BSP_IO_PORT_09_PIN_05,
		.pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B11
				| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
				| (uint32_t) IOPORT_CFG_SLEW_RATE_SLOW
				| (uint32_t) IOPORT_PERIPHERAL_MODE1) }, { .pin =
		BSP_IO_PORT_09_PIN_06, .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B01
		| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
		| (uint32_t) IOPORT_CFG_SLEW_RATE_SLOW
		| (uint32_t) IOPORT_PERIPHERAL_MODE9) }, { .pin = BSP_IO_PORT_09_PIN_07,
		.pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B01
				| (uint32_t) IOPORT_CFG_PORT_DIRECTION_OUTPUT_INPUT
				| (uint32_t) IOPORT_CFG_PORT_OUTPUT_LOW
				| (uint32_t) IOPORT_CFG_SLEW_RATE_SLOW) }, { .pin =
		BSP_IO_PORT_10_PIN_04, .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B01
		| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
		| (uint32_t) IOPORT_CFG_SLEW_RATE_SLOW
		| (uint32_t) IOPORT_PERIPHERAL_MODE11) }, {
		.pin = BSP_IO_PORT_10_PIN_06, .pin_cfg =
				((uint32_t) IOPORT_CFG_DRIVE_B01
						| (uint32_t) IOPORT_CFG_PORT_DIRECTION_OUTPUT_INPUT
						| (uint32_t) IOPORT_CFG_PORT_OUTPUT_LOW
						| (uint32_t) IOPORT_CFG_SLEW_RATE_SLOW) }, { .pin =
		BSP_IO_PORT_10_PIN_07, .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_B01
		| (uint32_t) IOPORT_CFG_PERIPHERAL_PIN
		| (uint32_t) IOPORT_CFG_SLEW_RATE_SLOW
		| (uint32_t) IOPORT_PERIPHERAL_MODE11) }, };

const ioport_cfg_t g_bsp_pin_cfg = { .number_of_pins =
		sizeof(g_bsp_pin_cfg_data) / sizeof(ioport_pin_cfg_t), .p_pin_cfg_data =
		&g_bsp_pin_cfg_data[0], .p_extend = &g_ioport_cfg_extend };
