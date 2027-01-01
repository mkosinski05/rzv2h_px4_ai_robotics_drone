# ADR-003 — `rzv2h_chassis_msgs/CmdBody` ABI evolution policy

> Status: **Accepted** (Phase 3.5 round-6).
> Authors: platform team.
> Last updated: 2026-05-25.
>
> Related: [interfaces.md](../interfaces.md),
> [wl_chassis_interfaces.md](../wl_chassis_interfaces.md),
> [ros2_ecosystem_compat.md](../ros2_ecosystem_compat.md),
> [package-ownership.md](../package-ownership.md).

## Context

`rosidl`-generated C/C++ struct layouts and `uXRCE-DDS` CR8-side generated
bindings are **compile-time-bound** to a message schema. There is no
runtime type-version negotiation across the CA55 ↔ CR8 boundary. A schema
change without coordinated rebuild produces silent wire-format mismatch:
the publisher and subscriber agree on the topic name and `rosidl` type
hash, but their in-memory field offsets disagree, and consumers read
garbage values without any error message.

`rzv2h_chassis_msgs/CmdBody` is the canonical CA55 → CR8 command
contract (see [wl_chassis_interfaces.md](../wl_chassis_interfaces.md)
and the `rzv2h_chassis_msgs` package). Casual schema drift here would
move the robot wrongly — a safety-relevant failure mode. This ADR locks
the schema-change rules to prevent that class of bug.

The policy applies to **every message in `rzv2h_chassis_msgs`** — current
(`CmdBody`) and future.

## Decision

The seven rules below govern every commit that touches
`app/common/ros/msgs/rzv2h_chassis_msgs/msg/*.msg`. A PR proposing a schema change must
cite which rule(s) it relies on, and how it satisfies the rebuild and
release-tagging consequences.

### 1. No reordering of existing fields

The IDL field order is the wire order. Reordering changes every
consumer's generated struct layout. Any reordering, even of two adjacent
fields of the same primitive type, is a breaking change.

### 2. No renaming of existing fields or constants

ROS 2 generated APIs use the field name as the public symbol (e.g.
`msg.linear_x_mps`). Renaming breaks downstream code at compile time —
which is at least loud — but it also breaks rosbag2 replay against older
bag files, which is silent.

### 3. No removal of existing fields

Dropping a field is a wire-format mismatch plus a downstream build
break. If a field is no longer used, leave it in place and stop reading
it. Reclaim it only at a major-version cut (rule 5).

### 4. No silent appends to a deployed message type

Appending a field is a wire-format change. The new
field shifts every consumer's expectation of the message size, and the
`rosidl` type hash changes — uXRCE-DDS sees a different type-hash and
silently fails to deliver across the boundary. Either:

- coordinate-deploy publisher and **all** subscribers in lock-step
  (re-flash CR8 firmware + re-install CA55 chassis_msgs + restart the
  bridge in the same maintenance window), or
- introduce a new message (rule 5).

This rule explicitly **supersedes** any prior backward-compatibility
rule in `docs/interfaces.md` that said "only ADD new fields". That rule
was written before this package existed and assumed ROS 2 graphs where
all publishers and subscribers rebuild together — which is not the case
once a CR8 firmware is in the loop.

### 5. Breaking changes go to a new message

If `CmdBody` needs an incompatible evolution (semantic change to a
field, type change, removal, or any append that cannot be coordinated),
ship `CmdBodyV2.msg` alongside `CmdBody.msg`. Both can coexist in
`rzv2h_chassis_msgs`. Do not delete `CmdBody.msg` until every consumer
(CR8 firmware + CA55 bridge + recorded bags) has migrated.

`CmdBodyV2` becomes a new topic (e.g. `/wl/in/cmd_body_v2`), not an
overload on `/wl/in/cmd_body`. The old topic continues serving the old
type until end-of-life.

### 6. Coordinated rebuild required

The CR8 firmware's uXRCE-DDS generated code, the CA55
`rzv2h_chassis_msgs` colcon install, and the bridge node must all be
built from the **same package version**. Mixed versions on the wire are
undefined behaviour even when the schema looks compatible.

In practice: every `rzv2h_chassis_msgs` schema change requires bumping
`rzv2h-platform` to a new release tag and rebuilding both sides from
that tag.

### 7. rosbag2 cross-version replay unsupported

A bag containing `rzv2h_chassis_msgs/...` can only be replayed on a
system where the **same package version** is installed. Cross-version
replay (recorded with V1, replayed with V2) is not supported — see
rule 5. Bag consumers must pin to the matching release tag.

## Practical consequence

Every schema change to a published `rzv2h_chassis_msgs` message requires:

1. A new `rzv2h-platform` release tag.
2. Coordinated CR8 firmware build (re-generated uXRCE-DDS bindings).
3. Coordinated CA55 chassis_msgs install (re-built rosidl bindings).
4. Coordinated bridge / consumer node rebuild against the new install.
5. A note in `CHANGELOG.md` calling out the schema change and the
   migration steps.

PRs that touch `msg/*.msg` files without these steps will be rejected.

## Rejected alternatives

- **"Only ADD new fields" (the original `interfaces.md` §6 rule).**
  Works for graphs where all publishers and subscribers rebuild
  together, but does not survive a CR8 firmware boundary. Rule 4 above
  overrides this for `rzv2h_chassis_msgs`.
- **Runtime type negotiation.** ROS 2 / DDS does not support
  cross-version type negotiation. Implementing one would be a
  per-message wrapper layer with its own ABI — adds complexity without
  removing the need for coordinated rebuilds at the CR8 boundary.
- **Auto-bump the package version on every msg change.** Catches the
  trivial case but does not enforce coordinated CR8 rebuild. Cannot
  replace the explicit rules above.

## Open items

- Should `active_track_msgs`, `gesture_msgs`, and other `rzv2h_*_msgs`
  packages adopt the same ADR? Probably yes for `gesture_msgs` (also
  crosses the CA55/CR8-bound XRCE boundary indirectly); less clear for
  `active_track_msgs` (CA55-internal). Defer to a future ADR per
  package.
- The exact rosbag2 release-pinning mechanism (e.g. embedding the
  platform release tag in bag metadata) is not specified by this ADR.
  TBD.
