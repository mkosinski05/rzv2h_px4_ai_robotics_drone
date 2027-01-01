/* Phase B0: WEAK disabled default — a DDS product build MUST override this with a
 * strong cr8_dds_product_config() (gate: tools/check-dds-config-binding.sh). */
#include "cr8_dds_product_config.h"

__attribute__((weak)) const cr8_dds_product_config_t *cr8_dds_product_config(void)
{
    return (const cr8_dds_product_config_t *)0;
}
