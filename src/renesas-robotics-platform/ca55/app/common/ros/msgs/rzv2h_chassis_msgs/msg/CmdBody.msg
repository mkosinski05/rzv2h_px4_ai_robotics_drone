# rzv2h_chassis_msgs/msg/CmdBody.msg
#
# CA55 -> CR8 chassis command. Single subscriber on CR8 (no arbitration).
# All fields are in the robot body frame (no frame_id; never TF-looked-up).
# REP-103 axis conventions: x forward, y left, z up; yaw positive = left.

uint32 source_stamp_ms      # CA55 monotonic clock at publish, milliseconds.
                            # PURPOSE: latency telemetry, rosbag correlation,
                            #          debug logging.
                            # NOT FOR CR8 watchdog / stale-command timeout --
                            # CA55 and CR8 monotonic clocks are NOT synchronised.
                            # CR8 MUST detect stale commands by stamping a
                            # local receive tick when the packet arrives and
                            # comparing against its own current tick.
                            # source_stamp_ms may only be used as a watchdog
                            # input in a future product that adds explicit
                            # cross-core clock sync.
                            # Rollover-safe unsigned subtraction is documented in
                            # docs/wl_chassis_interfaces.md.

float32 linear_x_mps        # forward velocity, m/s
float32 angular_z_radps     # yaw rate, rad/s, positive = turn left (REP-103)

uint8 posture_mode          # OPTIONAL chassis extension. POSTURE_* enum below.
                            # 0 = unchanged (default -- bridge V1 sets this).
                            # Non-legged chassis (pure-wheel robots, etc.) MUST
                            # ignore unsupported modes deterministically -- i.e.
                            # treat any unsupported value as POSTURE_UNCHANGED
                            # without raising an error. A wheeled-only product
                            # may legally ignore this field entirely.
uint8 POSTURE_UNCHANGED=0
uint8 POSTURE_STAND=1
uint8 POSTURE_CROUCH=2
uint8 POSTURE_PRONE=3

uint32 jump_sequence        # Increments once per NEW jump event, NOT per publish.
                            # At steady state with no new jump intent, this value
                            # is constant across many publishes (typically 0 from
                            # boot until the first jump, then N after the Nth jump).
                            # 0 = no event / initial value.
                            #
                            # CA55 bridge contract:
                            #   - Initialise local counter = 0 on process start.
                            #     Do NOT persist across restarts.
                            #   - Increment exactly once per new jump-intent event
                            #     from upstream. Do NOT increment per publish.
                            #
                            # CR8 dedup rule (suppress-first-sample):
                            #   On CR8 boot, subscriber reconnect, or first message
                            #   after a subscription gap:
                            #     last_jump_sequence = msg.jump_sequence
                            #     # do NOT fire jump
                            #   On subsequent messages:
                            #     if msg.jump_sequence != 0 and
                            #        msg.jump_sequence != last_jump_sequence:
                            #         fire one jump
                            #         last_jump_sequence = msg.jump_sequence
                            #
                            # Why suppress-first-sample: CA55 publishes the latest
                            # jump_sequence continuously even when nothing changes.
                            # Without first-sample suppression, a CR8 reboot or a
                            # rosbag2 replay starting mid-recording would observe
                            # a non-zero jump_sequence and falsely fire a jump.
                            #
                            # Robust to single-packet loss under BEST_EFFORT QoS
                            # (next publish carries the same sequence).
                            # Deterministic under rosbag2 replay once the first
                            # sample has been observed.
                            # Wraparound: a fresh counter value (after wrap) is
                            # still treated as a new event by the != comparison.
                            # At <= 50 Hz of NEW jump events the 32-bit counter
                            # wraps after ~2.7 years -- not practical.
