/*
 * cr8_dds_config_validate.h — fail-closed validation of cr8_dds_product_config
 * (Phase B2 design rev2).
 *
 * Pure C, NO FreeRTOS/OpenAMP/uxr dependencies — compiles on the HOST so the
 * negative matrix runs in tools/check-dds-config-validate.sh. The session
 * engine calls cr8_dds_config_validate() at init and refuses to run (task
 * exit) on any nonzero result.
 */
#ifndef RZV2H_CR8_DDS_CONFIG_VALIDATE_H_
#define RZV2H_CR8_DDS_CONFIG_VALIDATE_H_

#include "cr8_dds_product_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum cr8_dds_cfg_err {
    CR8_DDS_CFG_OK = 0,
    CR8_DDS_CFG_ERR_NULL,             /* config pointer NULL (weak default)      */
    CR8_DDS_CFG_ERR_VERSION,          /* version != CR8_DDS_PRODUCT_CONFIG_VERSION */
    CR8_DDS_CFG_ERR_PROVIDER,         /* get_rpmsg_device missing                */
    CR8_DDS_CFG_ERR_ENDPOINT,         /* endpoint_name missing/empty             */
    CR8_DDS_CFG_ERR_BUFFERS,          /* reliable buffers NULL or zero-length    */
    CR8_DDS_CFG_ERR_HISTORY,          /* reliable_history == 0                   */
    CR8_DDS_CFG_ERR_ENTITY_COUNT,     /* 0 or > CR8_DDS_MAX_ENTITIES (or table NULL) */
    CR8_DDS_CFG_ERR_TOPIC_CB,         /* DATAREADER present but on_topic_data NULL */
    CR8_DDS_CFG_ERR_ENTITY_HANDLE,    /* handle 0 or duplicate                   */
    CR8_DDS_CFG_ERR_ENTITY_PARENT,    /* parent missing / not an EARLIER row /
                                         participant with parent / non-participant
                                         without parent                          */
    CR8_DDS_CFG_ERR_ENTITY_KIND,      /* kind outside cr8_dds_entity_kind_t      */
    CR8_DDS_CFG_ERR_ENTITY_XML,       /* xml pointer NULL (empty "" is allowed)  */
    CR8_DDS_CFG_ERR_ENTITY_PARENT_KIND, /* parent row has the WRONG kind for this
                                           child (matrix: TOPIC/SUBSCRIBER/
                                           PUBLISHER->PARTICIPANT,
                                           DATAREADER->SUBSCRIBER,
                                           DATAWRITER->PUBLISHER)               */
    CR8_DDS_CFG_ERR_ENTITY_OBJECT_ID, /* object_id 0 or duplicate (kind,object_id) */
    CR8_DDS_CFG_ERR_ENTITY_REQUEST,   /* request_data set on a non-DATAREADER row */
    CR8_DDS_CFG_ERR_ENTITY_DC,        /* request_data row with dc_max_samples == 0 */
} cr8_dds_cfg_err_t;

/* Returns CR8_DDS_CFG_OK or the FIRST failure found. */
cr8_dds_cfg_err_t cr8_dds_config_validate(const cr8_dds_product_config_t *cfg);

/* Static string for logging the result. */
const char *cr8_dds_cfg_err_str(cr8_dds_cfg_err_t err);

#ifdef __cplusplus
}
#endif
#endif /* RZV2H_CR8_DDS_CONFIG_VALIDATE_H_ */
