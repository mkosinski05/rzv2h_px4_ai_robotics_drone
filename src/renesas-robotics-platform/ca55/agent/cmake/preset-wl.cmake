# preset-wl.cmake — wheel-legged robot product configuration for CustomXRCEAgent
#
# Included by ca55/agent/CMakeLists.txt when RZV2H_PRODUCT=wl.
# Sets RZV2H_PLUGIN_TARGET and builds agent_plugin_wl (static lib).
#
# Differences from drone preset:
#   - No GStreamer dependency (no H.264 stream pipeline)
#   - No hand_landmark_detector
#   - Uses UDP detection broadcast instead of GStreamer
#   - fp16/int8 model loading (added as forward-port PRs land per plan §Phase 4 step 4)
#   - Different MAX_READ_WAIT: WL board may need longer MHU poll timeout

# ── Target: agent_plugin_wl ───────────────────────────────────────────────────
# Static lib: WL transport-only stub.
#
# AI pipeline (YOLOv8n + obstacle detection + fp16/int8 + UDP broadcast) is
# forward-ported from the WL repo one commit at a time per plan §Phase 4 step 4.
# Until those PRs land this target has NO DRP-AI / GStreamer dependency.
# The plugin stub provides a no-op agent_plugin_pre_platform_init() so the
# agent runs transport-only on WL boards (identical to core-only build).
#
# When each WL forward-port commit lands:
#  1. Add its AI source(s) to this source list.
#  2. Add required include dirs / link dirs / link libs below the sentinel comment.
#  3. Adjust RZV2H_CORE_COMPILE_DEFS if the commit changes any core define.
add_library(agent_plugin_wl STATIC
  plugins/wl/agent_plugin_wl.cpp
  # ── AI sources added here per forward-port PRs ──────────────────────────────
)
target_include_directories(agent_plugin_wl PRIVATE ${_COMMON_INCS})
target_link_directories(agent_plugin_wl PRIVATE ${_COMMON_LINK_DIRS})
target_link_libraries(agent_plugin_wl PRIVATE ${_COMMON_LIBS})
# ── AI link deps added here per forward-port PRs ──────────────────────────────

# WL board uses longer MHU busy-poll timeout (wider timing window vs drone)
set(RZV2H_PLUGIN_TARGET agent_plugin_wl)
set(RZV2H_CORE_COMPILE_DEFS "MAX_READ_WAIT=10000000")

message(STATUS "[preset-wl] transport-only stub (AI pipeline added per forward-port PRs)")
