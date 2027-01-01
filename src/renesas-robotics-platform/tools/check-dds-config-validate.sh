#!/usr/bin/env bash
# Phase B2 gate: host-compiled negative matrix for cr8_dds_config_validate()
# (fail-closed config validation must be PROVEN, not assumed).
# Pure-C TU compiles on the host; every negative must return its exact error.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$(dirname "$HERE")"
CC="${CC:-cc}"
TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT

cat > "$TMP/harness.c" <<'EOF'
#include "cr8_dds_config_validate.h"
#include <stdio.h>
#include <string.h>

static uint8_t ob[16], ib[16];
static void cb(uint16_t o, struct ucdrBuffer *u, uint16_t l){(void)o;(void)u;(void)l;}
static struct rpmsg_device *prov(void){ return (struct rpmsg_device*)1; }

static cr8_dds_entity_t base_tab[4];
static cr8_dds_product_config_t base;

static void reset(void)
{
    memset(&base, 0, sizeof base);
    base.version = CR8_DDS_PRODUCT_CONFIG_VERSION;
    base.get_rpmsg_device = prov;
    base.endpoint_name = "rpmsg-service-1";
    base.out_reliable_buf = ob; base.out_reliable_len = sizeof ob;
    base.in_reliable_buf  = ib; base.in_reliable_len  = sizeof ib;
    base.reliable_history = 4;
    base.on_topic_data = cb;
    memset(base_tab, 0, sizeof base_tab);
    base_tab[0] = (cr8_dds_entity_t){ .handle=1, .parent_handle=0, .object_id=1,
                                      .kind=CR8_DDS_ENTITY_PARTICIPANT, .xml="<p/>" };
    base_tab[1] = (cr8_dds_entity_t){ .handle=2, .parent_handle=1, .object_id=1,
                                      .kind=CR8_DDS_ENTITY_TOPIC, .xml="<t/>" };
    base_tab[2] = (cr8_dds_entity_t){ .handle=3, .parent_handle=1, .object_id=1,
                                      .kind=CR8_DDS_ENTITY_SUBSCRIBER, .xml="" };
    base_tab[3] = (cr8_dds_entity_t){ .handle=4, .parent_handle=3, .object_id=1,
                                      .kind=CR8_DDS_ENTITY_DATAREADER, .xml="<dr/>",
                                      .request_data=1, .dc_max_samples=0xFFFF };
    base.entities = base_tab; base.entity_count = 4;
}

static int fails = 0;
static void expect(const char *name, cr8_dds_cfg_err_t want)
{
    cr8_dds_cfg_err_t got = cr8_dds_config_validate(&base);
    if (got != want) { printf("FAIL %s: got %d (%s) want %d\n", name, got,
                              cr8_dds_cfg_err_str(got), want); fails++; }
    else printf("ok   %s -> %s\n", name, cr8_dds_cfg_err_str(got));
}

int main(void)
{
    /* positive */
    reset(); expect("valid-config", CR8_DDS_CFG_OK);

    if (cr8_dds_config_validate(NULL) != CR8_DDS_CFG_ERR_NULL)
        { printf("FAIL null-config\n"); fails++; } else printf("ok   null-config\n");

    reset(); base.version = 1;                      expect("version-1(v1-stale)", CR8_DDS_CFG_ERR_VERSION);
    reset(); base.get_rpmsg_device = NULL;          expect("provider-missing",    CR8_DDS_CFG_ERR_PROVIDER);
    reset(); base.endpoint_name = "";               expect("endpoint-empty",      CR8_DDS_CFG_ERR_ENDPOINT);
    reset(); base.out_reliable_buf = NULL;          expect("out-buf-null",        CR8_DDS_CFG_ERR_BUFFERS);
    reset(); base.in_reliable_len = 0;              expect("in-len-zero",         CR8_DDS_CFG_ERR_BUFFERS);
    reset(); base.reliable_history = 0;             expect("history-zero",        CR8_DDS_CFG_ERR_HISTORY);
    reset(); base.entity_count = 0;                 expect("entities-zero",       CR8_DDS_CFG_ERR_ENTITY_COUNT);
    reset(); base.entity_count = CR8_DDS_MAX_ENTITIES + 1;
                                                    expect("entities-oversize",   CR8_DDS_CFG_ERR_ENTITY_COUNT);
    reset(); base.on_topic_data = NULL;             expect("reader-no-callback",  CR8_DDS_CFG_ERR_TOPIC_CB);
    reset(); base_tab[2].handle = 2;                expect("dup-handle",          CR8_DDS_CFG_ERR_ENTITY_HANDLE);
    reset(); base_tab[1].handle = 0;                expect("zero-handle",         CR8_DDS_CFG_ERR_ENTITY_HANDLE);
    reset(); base_tab[3].parent_handle = 99;        expect("parent-missing",      CR8_DDS_CFG_ERR_ENTITY_PARENT);
    reset(); base_tab[1].parent_handle = 3;         expect("parent-after-child",  CR8_DDS_CFG_ERR_ENTITY_PARENT);
    reset(); base_tab[0].parent_handle = 1;         expect("participant-with-parent", CR8_DDS_CFG_ERR_ENTITY_PARENT);
    reset(); base_tab[2].parent_handle = 0;         expect("nonroot-no-parent",   CR8_DDS_CFG_ERR_ENTITY_PARENT);
    reset(); base_tab[1].kind = 0;                  expect("kind-invalid",        CR8_DDS_CFG_ERR_ENTITY_KIND);
    reset(); base_tab[1].xml = NULL;                expect("xml-null",            CR8_DDS_CFG_ERR_ENTITY_XML);

    /* parent-kind matrix */
    reset(); base_tab[2].kind = CR8_DDS_ENTITY_TOPIC; base_tab[2].object_id = 2;
             base_tab[2].parent_handle = 2;         expect("topic-parent-topic",  CR8_DDS_CFG_ERR_ENTITY_PARENT_KIND);
    reset(); base_tab[2].parent_handle = 2;         expect("subscriber-parent-topic", CR8_DDS_CFG_ERR_ENTITY_PARENT_KIND);
    reset(); base_tab[3].parent_handle = 2;         expect("datareader-parent-topic", CR8_DDS_CFG_ERR_ENTITY_PARENT_KIND);
    reset(); base_tab[2].kind = CR8_DDS_ENTITY_PUBLISHER; base_tab[2].object_id = 2;
             base_tab[2].parent_handle = 2;         expect("publisher-parent-topic", CR8_DDS_CFG_ERR_ENTITY_PARENT_KIND);
    /* legal writer chain: PART -> PUBLISHER -> DATAWRITER (no reader: cb optional) */
    reset(); base_tab[1] = (cr8_dds_entity_t){ .handle=2, .parent_handle=1, .object_id=1,
                                               .kind=CR8_DDS_ENTITY_PUBLISHER, .xml="" };
             base_tab[2] = (cr8_dds_entity_t){ .handle=3, .parent_handle=2, .object_id=1,
                                               .kind=CR8_DDS_ENTITY_DATAWRITER, .xml="<dw/>" };
             base.entity_count = 3;                 expect("writer-chain-valid",  CR8_DDS_CFG_OK);
    reset(); base_tab[1] = (cr8_dds_entity_t){ .handle=2, .parent_handle=1, .object_id=1,
                                               .kind=CR8_DDS_ENTITY_DATAWRITER, .xml="<dw/>" };
             base.entity_count = 2;                 expect("datawriter-parent-participant", CR8_DDS_CFG_ERR_ENTITY_PARENT_KIND);

    /* raw object-id rules */
    reset(); base_tab[1].object_id = 0;             expect("object-id-zero",      CR8_DDS_CFG_ERR_ENTITY_OBJECT_ID);
    reset(); base_tab[2].kind = CR8_DDS_ENTITY_TOPIC;
             base_tab[2].parent_handle = 1;         expect("dup-kind-object-id",  CR8_DDS_CFG_ERR_ENTITY_OBJECT_ID);

    /* request_data/DC policy rules */
    reset(); base_tab[1].request_data = 1;
             base_tab[1].dc_max_samples = 0xFFFF;   expect("request-on-topic",    CR8_DDS_CFG_ERR_ENTITY_REQUEST);
    reset(); base_tab[3].dc_max_samples = 0;        expect("request-dc-zero-samples", CR8_DDS_CFG_ERR_ENTITY_DC);

    if (fails) { printf("RESULT: FAIL=%d\n", fails); return 1; }
    printf("RESULT: ALL PASS\n");
    return 0;
}
EOF

"$CC" -std=c11 -Wall -Wextra -Werror -I"$ROOT/cr8/dds" \
    "$TMP/harness.c" "$ROOT/cr8/dds/cr8_dds_config_validate.c" -o "$TMP/t"
"$TMP/t"
echo "PASS(dds-config-validate): negative matrix complete"
