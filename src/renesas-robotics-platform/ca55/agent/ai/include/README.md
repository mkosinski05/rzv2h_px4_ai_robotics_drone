# ca55/agent/ai/include — Apache TVM framework headers

These headers are vendored from the **Apache TVM** open-source project, pinned to
the version bundled with the Renesas DRP-AI TVM SDK.

## What is here

| Tree | Purpose |
|------|---------|
| `tvm/` | TVM C++ runtime API (NDArray, PackedFunc, profiling, ...) |
| `dlpack/` | DLPack tensor interchange format |
| `dmlc/` | DMLC utility headers (logging, threading, ...) |
| `builtin_fp16.h` | FP16 built-in type support |

## What is NOT here

The Renesas-specific DRP-AI runtime headers (`mera_runtime.h`, `rt.h`, etc.)
are **not** in this directory.  They live in the product repo's
`rzv_drp-ai_tvm/apps/include/` and are included separately via
`${RZV_DRP_TVM_DIR}/apps/include` in the product CMakeLists.txt.

## Why vendored here

The Renesas DRP-AI TVM SDK ships with pre-built `.so` files and a minimal set of
runtime headers (`apps/include/`, `setup/include/`).  It does **not** ship the
full Apache TVM `include/` tree, which `MeraDrpRuntimeWrapper.h` requires (e.g.
`tvm/runtime/profiling.h`).

Vendoring the TVM framework headers here removes the build-time dependency on a
full TVM source checkout and keeps the platform self-contained for cross builds.

## Version

Pinned to the Apache TVM version bundled with the DRP-AI TVM SDK revision used
by `rzv2h-platform`.  When upgrading the SDK, sync these headers from:

    ${TVM_ROOT}/tvm/include/          → tvm/
    ${TVM_ROOT}/tvm/3rdparty/dlpack/include/ → dlpack/
    ${TVM_ROOT}/tvm/3rdparty/dmlc-core/include/ → dmlc/
