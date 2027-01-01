# Architecture Decision Records — rzv2h-platform

Formal ADRs for platform-level design decisions that bind ABI, transport,
or cross-product contracts.

## Index

| ADR | Status | Title | File |
|---|---|---|---|
| ADR-001 | (prose, not formal yet) | `rzv2h_chassis_msgs` naming + scope | See [interfaces.md](../interfaces.md) and [wl_chassis_interfaces.md](../wl_chassis_interfaces.md) |
| ADR-002 | (prose, not formal yet) | Command interface arbitration (CR8 single subscriber + CA55 fan-in bridge) | See [wl_chassis_interfaces.md §Architecture summary](../wl_chassis_interfaces.md#architecture-summary) |
| ADR-003 | **Accepted** | `rzv2h_chassis_msgs/CmdBody` ABI evolution policy | [003-cmdbody-abi-evolution.md](003-cmdbody-abi-evolution.md) |

ADR-001 and ADR-002 are currently normative prose in
[interfaces.md](../interfaces.md) and
[wl_chassis_interfaces.md](../wl_chassis_interfaces.md), not formal ADR
files yet. They can be split out into `adr/001-*.md` / `adr/002-*.md`
files if a future PR review wants the formal trail; the prose in those
two docs is the source of truth until that happens.

## Format

Each formal ADR file follows the layout of
[`../wl_transport_decision.md`](../wl_transport_decision.md):

- Status (Proposed / Accepted / Superseded)
- Authors
- Last updated date
- Related docs (cross-refs at the top)
- Context — why this decision is needed
- Decision — the rules / choice itself (numbered if multiple rules)
- Practical consequence — what changes in the codebase + release flow
- Rejected alternatives — with one-line rationale per option
- Open items — explicit deferrals

## How to keep this index honest

When you add `docs/adr/<NNN>-*.md`, add a row above. The platform
verification greps check that every `docs/adr/*.md` appears here.
