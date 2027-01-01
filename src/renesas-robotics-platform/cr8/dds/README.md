# cr8/dds — platform CR8 Micro-XRCE-DDS client (transport + session engine)

Platform-owned generic DDS client for CR8 firmwares, over the shared OpenAMP vdev 0.
Moved out of the WL repo in Phases B0–B2 (docs/cr8-dds-client-move-plan.md).
Products bind through ONE versioned seam.

## What this package owns (and what it does NOT)

| Owned here (`cr8/dds/`) | Product-local (NOT here) |
|---|---|
| `cr8_openamp_transport.{cpp,h}` — UXRCE endpoint on the shared vdev, RX ring, uxrCustomTransport hooks, teardown contract (B1) | the vdev OWNER + OpenAMP bring-up (WL: HilBridge + rpmsg_demo providers) |
| `cr8_dds_session_engine.{cpp,h}` — XRCE session lifecycle, reliable streams, entity-table creation (parent chain, raw XRCE ids), per-reader delivery, reconnect loop, weak `clock_gettime` (B2) | data-plane adapter: CDR deserialize + sink + first-sample/jump semantics (WL: `cr8_dds_wl_adapter.cpp`, PERMANENTLY product-local) |
| `cr8_dds_product_config.h` — the ONE weak/strong config seam, **v2** (providers, endpoint policy incl. `endpoint_dest_addr`, session identity, product-owned stream buffers, entity table `{handle, parent_handle, object_id, kind, xml, request_data, dc_*}`, `on_topic_data(entity_handle, ucdrBuffer*, len)`, reset hooks, task shape) | the STRONG `cr8_dds_product_config()` TU (WL: `cr8_dds_product_config_wl.cpp` — contract pins live there) |
| `cr8_dds_config_validate.{h,c}` — pure-C fail-closed validation (host-testable) | entity XML / QoS / topic names (contract-pinned product policy) |
| `cr8_dds_product_config_default.c` — weak NULL default (DDS disabled) | task creation (product runtime calls `cr8_dds_session_init()` + spawns `dds_client_task_fn`) |
| `micro_xrce_client.cmake` + `third_party/Micro-XRCE-DDS-Client` vendor pin | |

## Engine policies

- Config NULL/invalid ⇒ **fail-closed**: the fw nm gate (`tools/check-dds-config-binding.sh`)
  fails a weak-default build; the engine validates at task entry and refuses to run
  (negative matrix: `tools/check-dds-config-validate.sh`, host cc, 29 cases).
- Entity rows are created in ARRAY ORDER with a parent-kind matrix enforced at validation;
  raw XRCE object ids come from the table (product parity across the move).
- Delivery is demuxed to the LOGICAL `entity_handle`; unmatched deliveries are DROPPED
  (counted + rate-limited log) — the adapter never sees handle 0.
- Entity status budget: `CR8_DDS_ENTITY_STATUS_TIMEOUT_MS` (default 3000, build-time
  override; becomes a config v3 field when a 2nd consumer needs runtime values).
- Publish API: NONE yet — see docs/adr/004-firmwarecaps-publish-api.md (deferred until a
  real publisher exists).
- Teardown order is the vdev owner's obligation (explicit export
  `cr8_dds_transport_on_vdev_teardown()`); WL gates it statically
  (`tools/check-dds-teardown-order.py`).

## Bench gotcha (contract-recorded)

The WL reader is RELIABLE + TRANSIENT_LOCAL; `ros2 topic pub` DEFAULTS to VOLATILE and
silently no-ops against it. Manual benches MUST pass
`--qos-reliability reliable --qos-durability transient_local`
(`shared/contracts/wl_xrce_contract.json` → `entities.topics[0].bench_publisher_qos`,
asserted by `tools/check-wl-xrce-contract.py`).
