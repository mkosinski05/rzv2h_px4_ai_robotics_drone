/*
 * cr8_dds_config_validate.c — fail-closed config validation (Phase B2 rev2).
 * Pure C, host-compilable; see header.
 */
#include "cr8_dds_config_validate.h"

static int kind_valid(uint8_t k)
{
    return k >= CR8_DDS_ENTITY_PARTICIPANT && k <= CR8_DDS_ENTITY_DATAWRITER;
}

/* Parent-kind matrix: each child kind has exactly ONE
 * legal parent kind — fail-closed here instead of a late agent-side error in
 * the engine's create/retry loop. */
static uint8_t required_parent_kind(uint8_t k)
{
    switch (k) {
    case CR8_DDS_ENTITY_TOPIC:      return CR8_DDS_ENTITY_PARTICIPANT;
    case CR8_DDS_ENTITY_SUBSCRIBER: return CR8_DDS_ENTITY_PARTICIPANT;
    case CR8_DDS_ENTITY_PUBLISHER:  return CR8_DDS_ENTITY_PARTICIPANT;
    case CR8_DDS_ENTITY_DATAREADER: return CR8_DDS_ENTITY_SUBSCRIBER;
    case CR8_DDS_ENTITY_DATAWRITER: return CR8_DDS_ENTITY_PUBLISHER;
    default:                        return 0; /* PARTICIPANT: no parent */
    }
}

cr8_dds_cfg_err_t cr8_dds_config_validate(const cr8_dds_product_config_t *cfg)
{
    if (!cfg) {
        return CR8_DDS_CFG_ERR_NULL;
    }
    if (cfg->version != CR8_DDS_PRODUCT_CONFIG_VERSION) {
        return CR8_DDS_CFG_ERR_VERSION;
    }
    if (!cfg->get_rpmsg_device) {
        return CR8_DDS_CFG_ERR_PROVIDER;
    }
    if (!cfg->endpoint_name || cfg->endpoint_name[0] == '\0') {
        return CR8_DDS_CFG_ERR_ENDPOINT;
    }
    if (!cfg->out_reliable_buf || cfg->out_reliable_len == 0u ||
        !cfg->in_reliable_buf  || cfg->in_reliable_len == 0u) {
        return CR8_DDS_CFG_ERR_BUFFERS;
    }
    if (cfg->reliable_history == 0u) {
        return CR8_DDS_CFG_ERR_HISTORY;
    }
    if (!cfg->entities || cfg->entity_count == 0u ||
        cfg->entity_count > CR8_DDS_MAX_ENTITIES) {
        return CR8_DDS_CFG_ERR_ENTITY_COUNT;
    }

    int have_reader = 0;
    for (size_t i = 0; i < cfg->entity_count; ++i) {
        const cr8_dds_entity_t *e = &cfg->entities[i];

        if (!kind_valid(e->kind)) {
            return CR8_DDS_CFG_ERR_ENTITY_KIND;
        }
        if (!e->xml) {
            return CR8_DDS_CFG_ERR_ENTITY_XML;
        }
        if (e->handle == 0u) {
            return CR8_DDS_CFG_ERR_ENTITY_HANDLE;
        }
        for (size_t j = 0; j < i; ++j) {           /* duplicate handle */
            if (cfg->entities[j].handle == e->handle) {
                return CR8_DDS_CFG_ERR_ENTITY_HANDLE;
            }
        }

        if (e->kind == CR8_DDS_ENTITY_PARTICIPANT) {
            if (e->parent_handle != 0u) {
                return CR8_DDS_CFG_ERR_ENTITY_PARENT;
            }
        } else {
            /* parent must be an EARLIER row (covers parent-after-child)... */
            const cr8_dds_entity_t *parent = NULL;
            for (size_t j = 0; j < i; ++j) {
                if (cfg->entities[j].handle == e->parent_handle) {
                    parent = &cfg->entities[j];
                    break;
                }
            }
            if (e->parent_handle == 0u || !parent) {
                return CR8_DDS_CFG_ERR_ENTITY_PARENT;
            }
            /* ...and of the REQUIRED kind for this child (matrix). */
            if (parent->kind != required_parent_kind(e->kind)) {
                return CR8_DDS_CFG_ERR_ENTITY_PARENT_KIND;
            }
        }

        /* Raw XRCE object id: nonzero + unique per (kind, object_id) — the
         * engine demuxes delivery back to a row by exactly this pair. */
        if (e->object_id == 0u) {
            return CR8_DDS_CFG_ERR_ENTITY_OBJECT_ID;
        }
        for (size_t j = 0; j < i; ++j) {
            if (cfg->entities[j].kind == e->kind &&
                cfg->entities[j].object_id == e->object_id) {
                return CR8_DDS_CFG_ERR_ENTITY_OBJECT_ID;
            }
        }

        /* request_data is DATAREADER-only policy; a row that requests delivery
         * must allow at least one sample (0 = silent no-delivery nonsense). */
        if (e->request_data && e->kind != CR8_DDS_ENTITY_DATAREADER) {
            return CR8_DDS_CFG_ERR_ENTITY_REQUEST;
        }
        if (e->request_data && e->dc_max_samples == 0u) {
            return CR8_DDS_CFG_ERR_ENTITY_DC;
        }

        if (e->kind == CR8_DDS_ENTITY_DATAREADER) {
            have_reader = 1;
        }
    }

    if (have_reader && !cfg->on_topic_data) {
        return CR8_DDS_CFG_ERR_TOPIC_CB;
    }

    return CR8_DDS_CFG_OK;
}

const char *cr8_dds_cfg_err_str(cr8_dds_cfg_err_t err)
{
    switch (err) {
    case CR8_DDS_CFG_OK:                return "ok";
    case CR8_DDS_CFG_ERR_NULL:          return "config NULL (weak default)";
    case CR8_DDS_CFG_ERR_VERSION:       return "version mismatch";
    case CR8_DDS_CFG_ERR_PROVIDER:      return "get_rpmsg_device missing";
    case CR8_DDS_CFG_ERR_ENDPOINT:      return "endpoint_name missing";
    case CR8_DDS_CFG_ERR_BUFFERS:       return "reliable buffers missing";
    case CR8_DDS_CFG_ERR_HISTORY:       return "reliable_history zero";
    case CR8_DDS_CFG_ERR_ENTITY_COUNT:  return "entity table empty/oversized";
    case CR8_DDS_CFG_ERR_TOPIC_CB:      return "DATAREADER without on_topic_data";
    case CR8_DDS_CFG_ERR_ENTITY_HANDLE: return "entity handle zero/duplicate";
    case CR8_DDS_CFG_ERR_ENTITY_PARENT: return "entity parent missing/order";
    case CR8_DDS_CFG_ERR_ENTITY_KIND:   return "entity kind invalid";
    case CR8_DDS_CFG_ERR_ENTITY_XML:    return "entity xml NULL";
    case CR8_DDS_CFG_ERR_ENTITY_PARENT_KIND: return "entity parent has wrong kind";
    case CR8_DDS_CFG_ERR_ENTITY_OBJECT_ID:   return "entity object_id zero/duplicate per kind";
    case CR8_DDS_CFG_ERR_ENTITY_REQUEST:     return "request_data on non-DATAREADER";
    case CR8_DDS_CFG_ERR_ENTITY_DC:          return "request_data row with zero dc_max_samples";
    }
    return "unknown";
}
