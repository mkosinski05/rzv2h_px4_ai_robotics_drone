#!/usr/bin/env python3
"""
px4-follower-enable.py — long-running supervisor that auto-engages the
person-centering follower.

Engage gates (all must hold for ENGAGE_DEBOUNCE_S):
    armed             == true
    altitude          >= MIN_ALTITUDE_ENGAGE  (0.5 m)
    nav_state         == OFFBOARD
    target_seen       (track_id != 0 within INITIAL_TARGET_GRACE_S)

Disengage gates (any of these immediately disengage):
    armed             == false
    nav_state         != OFFBOARD
    altitude          <  MIN_ALTITUDE_DISENGAGE  (0.0 m — see constant below)

Hysteresis: engage requires ≥0.5 m, disengage triggers below 0.0 m (i.e. the
barometer reads below the home point). The disengage floor is intentionally
buried below ground so the altitude gate never preempts the follower in
normal indoor flight; safety relies on the armed + OFFBOARD gates instead.
Raise MIN_ALTITUDE_DISENGAGE to ~0.3 m for outdoor flight with GPS.

Notably, **target loss alone does NOT trigger disengage**. The follower's
own state machine (FOLLOW → HOLD → DISENGAGE, with target_loss_grace_s and
target_loss_disengage_s in px4_follower.yaml) handles brief detection
drops; the supervisor stays out of the way so its 5 Hz tick can't preempt
the follower's grace period.

This script is launched from px4-follower-enable.service at boot. It runs
indefinitely; the systemd unit restarts it on crash.
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from rzv2h_perception_2d_msgs.msg import Track2D
from px4_follower.srv import SetFollowEnable
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus

# ---- Tuning ---------------------------------------------------------------
LOOP_HZ                = 5.0    # supervisor tick rate
MIN_ALTITUDE_ENGAGE    = 0.5    # engage only when altitude >= this (m)
MIN_ALTITUDE_DISENGAGE = 0.0    # disengage when altitude drops below this (m)
                                # 0.0 = only disengage if barometer reads below home
                                # point (never during normal flight). Safety is provided
                                # by armed + OFFBOARD gates. Altitude gate is reserved
                                # for outdoor flight (raise to 0.3+ when GPS is active).
INITIAL_TARGET_GRACE_S = 1.5    # for INITIAL engage only — target must have been
                                # seen within this gap. Once engaged, target loss
                                # is the follower's responsibility (don't preempt).
ENGAGE_DEBOUNCE_S      = 0.5    # all gates must hold true for this long before
                                # engaging
PENDING_CALL_TIMEOUT_S = 2.0    # if a service call_async never completes within
                                # this window, drop the future so the next tick
                                # can retry

# PX4 enum values (from px4_msgs).
ARMING_STATE_ARMED        = 2
NAVIGATION_STATE_OFFBOARD = 14


class FollowerSupervisor(Node):
    def __init__(self):
        super().__init__('px4_follower_supervisor')

        self._armed = False
        self._nav_state = 0
        self._altitude_m = 0.0
        self._z_valid = False
        self._last_target_t = 0.0     # monotonic of last non-zero target msg

        self._engaged = False
        self._gates_true_since = None  # monotonic when all gates first held

        # Non-blocking service-call state: we previously called
        # spin_until_future_complete inside the timer callback, which can
        # deadlock the default mutually-exclusive callback group. Now we kick
        # a call_async and check the future on subsequent ticks. _pending_since
        # bounds how long we'll wait before dropping the future and retrying.
        self._pending_future = None
        self._pending_kind = None     # 'enable' or 'disable'
        self._pending_since = None    # time.monotonic() when the call started

        qos_be = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status',
            self._on_status, qos_be)
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self._on_local_pos, qos_be)
        self.create_subscription(
            Track2D, '/active_track/target',
            self._on_target, qos_be)

        self.cli = self.create_client(
            SetFollowEnable, '/px4_follower/set_follow_enable')

        self.timer = self.create_timer(1.0 / LOOP_HZ, self._tick)
        self.get_logger().info(
            f'supervisor started: engage≥{MIN_ALTITUDE_ENGAGE}m disengage<{MIN_ALTITUDE_DISENGAGE}m '
            f'initial_target_grace={INITIAL_TARGET_GRACE_S}s tick={LOOP_HZ}Hz')

    def _on_status(self, msg: VehicleStatus):
        self._armed = (msg.arming_state == ARMING_STATE_ARMED)
        self._nav_state = int(msg.nav_state)

    def _on_local_pos(self, msg: VehicleLocalPosition):
        self._z_valid = bool(msg.z_valid)
        self._altitude_m = -msg.z      # NED: z is positive-down

    def _on_target(self, msg: Track2D):
        if msg.track_id != 0:
            self._last_target_t = time.monotonic()

    def _critical_gates_ok(self) -> bool:
        """Conditions that must hold while engaged. Loss → disengage immediately."""
        if not self._armed:
            return False
        if self._nav_state != NAVIGATION_STATE_OFFBOARD:
            return False
        if not (self._z_valid and self._altitude_m >= MIN_ALTITUDE_DISENGAGE):
            return False
        return True

    def _engage_gates_ok(self) -> bool:
        """Conditions for INITIAL engagement. Adds target_seen + higher altitude floor."""
        if not self._armed:
            return False
        if self._nav_state != NAVIGATION_STATE_OFFBOARD:
            return False
        if not (self._z_valid and self._altitude_m >= MIN_ALTITUDE_ENGAGE):
            return False
        if (time.monotonic() - self._last_target_t) > INITIAL_TARGET_GRACE_S:
            return False
        return True

    def _clear_pending(self) -> None:
        self._pending_future = None
        self._pending_kind = None
        self._pending_since = None

    def _kick_set_enable(self, enable: bool, capture: bool) -> None:
        """Fire-and-forget call_async; result is consumed in _drain_pending()."""
        if self._pending_future is not None and not self._pending_future.done():
            # Previous call still in flight — skip; we'll get to it next tick.
            return
        if not self.cli.service_is_ready():
            if not self.cli.wait_for_service(timeout_sec=0.0):
                self.get_logger().warning(
                    'set_follow_enable service not ready; will retry next tick')
                return
        req = SetFollowEnable.Request()
        req.enable = enable
        req.desired_distance_m = 0.0
        req.desired_height_m = 0.0
        req.capture_distance = capture
        self._pending_future = self.cli.call_async(req)
        self._pending_kind = 'enable' if enable else 'disable'
        self._pending_since = time.monotonic()

    def _drain_pending(self) -> None:
        """Check the latest in-flight call and update _engaged on completion.

        Also drops a future that has not completed within PENDING_CALL_TIMEOUT_S
        so subsequent ticks can retry — without this, a stuck future would
        starve all future enable/disable calls.
        """
        if self._pending_future is None:
            return
        if not self._pending_future.done():
            if (self._pending_since is not None
                    and time.monotonic() - self._pending_since > PENDING_CALL_TIMEOUT_S):
                self.get_logger().warning(
                    f'set_follow_enable ({self._pending_kind}) timed out '
                    f'after {PENDING_CALL_TIMEOUT_S:.1f}s — will retry')
                # Best-effort cancel so rclpy can free internal state.
                try:
                    self._pending_future.cancel()
                except Exception:  # noqa: BLE001
                    pass
                self._clear_pending()
            return
        try:
            res = self._pending_future.result()
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(
                f'set_follow_enable ({self._pending_kind}) raised: {e}')
            self._clear_pending()
            return
        if res is None:
            self.get_logger().warning(
                f'set_follow_enable ({self._pending_kind}) returned None')
        elif res.success:
            self.get_logger().info(
                f'set_follow_enable({self._pending_kind}) -> {res.message}')
            self._engaged = (self._pending_kind == 'enable')
        else:
            self.get_logger().warning(
                f'set_follow_enable ({self._pending_kind}) failed: {res.message}')
        self._clear_pending()

    def _tick(self):
        # First, settle any service call from the previous tick.
        self._drain_pending()

        now = time.monotonic()

        if not self._engaged:
            # Trying to engage: need full engage gates (incl. target_seen).
            if self._engage_gates_ok():
                if self._gates_true_since is None:
                    self._gates_true_since = now
                    self.get_logger().info(
                        f'gates ok — debouncing for {ENGAGE_DEBOUNCE_S:.1f}s '
                        f'(armed={self._armed} nav={self._nav_state} '
                        f'alt={self._altitude_m:.2f} target_age='
                        f'{now - self._last_target_t:.2f}s)')
                    return
                if now - self._gates_true_since >= ENGAGE_DEBOUNCE_S:
                    self._kick_set_enable(enable=True, capture=True)
                    self._gates_true_since = None
            else:
                self._gates_true_since = None
            return

        # Engaged: only critical gates (armed/OFFBOARD/altitude) trigger disengage.
        # Target loss is left to the follower's own grace/disengage state machine
        # (target_loss_grace_s, target_loss_disengage_s in px4_follower.yaml).
        if not self._critical_gates_ok():
            self.get_logger().info(
                f'critical gate dropped — disengaging '
                f'(armed={self._armed} nav={self._nav_state} '
                f'alt={self._altitude_m:.2f})')
            self._kick_set_enable(enable=False, capture=False)


def main():
    rclpy.init()
    node = FollowerSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Best-effort: ask the follower to disable on shutdown. Use a synchronous
        # wait here (not the timer) since rclpy.spin() has already exited.
        try:
            if node.cli.service_is_ready():
                req = SetFollowEnable.Request()
                req.enable = False
                fut = node.cli.call_async(req)
                rclpy.spin_until_future_complete(node, fut, timeout_sec=1.0)
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
