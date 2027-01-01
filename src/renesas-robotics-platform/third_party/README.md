# third_party/ — vendored-by-submodule upstream dependencies

## Micro-XRCE-DDS-Agent (canonical XRCE agent source)

`Micro-XRCE-DDS-Agent/` is the **single canonical source** of the XRCE-DDS Agent SuperBuild
for all RZ/V2H products (WL, drone, …), pinned as a git submodule:

- **Fork:** `renesas-rdk/Micro-XRCE-DDS-Agent` (branch `feature/rzv2h-rpmsg-transport`) — the
  Renesas RZ/V2H fork of eProsima Micro-XRCE-DDS-Agent v3.0.1 with the RPMsg transport,
  cross-compile support, and the FastDDS type-hash/SEDP-matching fix in
  `TopicPubSubType.cpp`.
- **Pin:** immutable commit `02efbb564328d4b498637d59e10e6148b1bb15f1` (drone-validated).
- **FastDDS:** the SuperBuild pins FastDDS **`v3.6.1`** (fixed tag) + FastCDR — see
  `Micro-XRCE-DDS-Agent/CMakeLists.txt`.

### Why it's here
Previously each product carried its own copy — WL **vendored** it in-tree (with a *floating*
`3.x` FastDDS pin), drone had its **own submodule**. That defeats reproducibility (silent
source/version drift). The platform now owns one SHA-pinned copy; products consume it.

### How products consume it
The **SuperBuild output is still per-product** (built with each product's Poky cross-toolchain
into a product-local build dir). Only the **source** is shared. A product's
`build_platform_agent.sh`:
1. builds this source (`<platform>/third_party/Micro-XRCE-DDS-Agent`) with the product's
   `cross.cmake` + Poky into a product-local `MICRO_XRCE_BUILD_DIR`;
2. passes `-DMICRO_XRCE_BUILD_DIR=<that dir>` to the platform `ca55/agent` build (which
   links `libmicroxrcedds_agent` + FastDDS/FastCDR from it).

When consumed via the platform submodule, bootstrap with
`git submodule update --init --recursive` (this is a nested submodule).

**SSH requirement:** the submodule URL uses the private host-alias
`github-renesas-sst:renesas-rdk/…`. A cloner's `~/.ssh/config` must define a
`github-renesas-sst` Host entry (key + `HostName github.com`) or the recursive submodule
fetch fails. (CI / a public mirror should use the canonical
`https://github.com/renesas-rdk/Micro-XRCE-DDS-Agent.git` if the alias is unavailable.)

### Pin / upgrade policy
Pin by **immutable SHA** (never the branch). To upgrade: bump the gitlink to a new validated
fork SHA, rebuild + DDS-smoke **every** consuming product, then update consumers. Longer term
the fork should be tagged (e.g. `rzv2h-agent-3.6.1-rpmsg.1`) and its RZ/V2H patches upstreamed.
