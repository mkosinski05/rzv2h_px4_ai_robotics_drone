# ADR-004 — FirmwareCaps publisher: DEFER until the message + a consumer exist

**Status:** Accepted (DDS Phase B3, 2026-06-12 — codex B2 round-3 asked for this decision).

## Context

The WL Phase-3 plan included a CR8→CA55 `FirmwareCaps` 1 Hz heartbeat publisher
(caps bitmask, boot id, uptime). It has been **gated 0 since Phase 3** because
`rzv2h_chassis_msgs/FirmwareCaps.msg` does not exist on the platform — creating the
DDS entity would fail against the agent's type set. The draft body survived in the WL
session file until B2; it now sits parked (compiled out) in WL
`cr8_dds_wl_adapter.cpp` with a pointer to the retired file in git history.

Since B2 the XRCE session statics (session, output stream, entity ids) live inside the
platform engine (`cr8/dds/cr8_dds_session_engine.cpp`), so a product can no longer
serialize-and-flush directly: re-enabling ANY publisher requires an **engine publish
API** (roughly: `cr8_dds_engine_publish(entity_handle, const uint8_t *cdr, size_t len)`
— prepare output stream on the DATAWRITER's row, memcpy, flush).

## Decision

**DEFER the publish API.** It is added in the same PR that introduces the FIRST real
publisher, which requires ALL of:
1. `rzv2h_chassis_msgs/FirmwareCaps.msg` (or another product message) exists on the
   platform AND the CA55 agent build consumes it;
2. a product entity table actually declares a PUBLISHER/DATAWRITER pair (the v2 table
   + parent-kind matrix already model them — validated, engine creates them);
3. a consumer on the CA55 side (the caps-state FSM in cmd_bridge, per the WL plan).

Until then the engine ships read-side only. Designing the publish API now would be
speculative-for-zero-callers — the same trap codex round-1 flagged for the original
Phase-B hook set.

## Consequences

- WL keeps the parked, compiled-out block as the historical record; it must NOT be
  re-enabled without the engine API (its draft body references pre-B2 session statics).
- The B2 entity table needs NO layout change for this (PUBLISHER/DATAWRITER kinds are
  already first-class); the publish API will key off `entity_handle` like delivery does.
- Revisit trigger: FirmwareCaps lands in `shared/` messages, or arm/hand needs a CR8→CA55
  publisher.
