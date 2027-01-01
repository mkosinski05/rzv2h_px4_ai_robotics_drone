# POSIX Shim Porting Notes

This directory is based on the FreeRTOS+POSIX shim used by the existing robot projects.

Some files intentionally keep `__PX4_FREERTOS` guards in Phase 2A to preserve PX4
compatibility behavior while moving shared runtime code into `rzv2h-platform`.

Do not convert these guards to `CONFIG_PX4_ENABLED` in the move-only phase.
Macro cleanup requires a dedicated regression pass on both drone and WL builds.
