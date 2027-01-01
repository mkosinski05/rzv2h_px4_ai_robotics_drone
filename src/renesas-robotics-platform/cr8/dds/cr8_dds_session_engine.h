#pragma once

// CR8 generic Micro-XRCE-DDS session engine — platform-owned (Phase B2 design
// rev2). Consumes ONLY cr8_dds_product_config() v2: session identity, reliable
// streams (product-owned buffers), the entity table (created in array order,
// parent chain by handle, raw XRCE object ids preserved), per-DATAREADER
// request_data/delivery control, and the on_topic_data adapter callback.
//
// Exported names keep the historical product spelling (rename = B3 if ever)
// so product callsites are zero-churn:
//   - cr8_dds_session_init()  : register the transport callbacks (one-time)
//   - dds_client_task_fn(void*): the DDS client task body — establish session +
//     entities, run the session loop, tear down + re-establish on link loss.
//     The engine validates the config at entry (cr8_dds_config_validate) and
//     FAIL-CLOSES (prints + exits the task) on an invalid config.
//
// Threading contract (G1, retained): uxr_run_session_timeout() is called ONLY
// inside dds_client_task_fn; on_topic_data fires inside that call — task
// context, single-threaded.

#ifdef __cplusplus
extern "C" {
#endif

void cr8_dds_session_init(void);
void dds_client_task_fn(void *pvParameters);

#ifdef __cplusplus
}
#endif
