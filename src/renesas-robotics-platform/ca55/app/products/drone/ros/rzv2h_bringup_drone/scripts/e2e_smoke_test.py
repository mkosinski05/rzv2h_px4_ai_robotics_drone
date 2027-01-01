#!/usr/bin/env python3
"""
e2e_smoke_test.py — lightweight integration check for the C++ gesture stack.

Phase 1c replacement for the old e2e_integration_test.py. Self-contained:
publishes synthetic HumanPose2DArray + HandKeypoints2D directly on the
runtime topics and asserts the C++ classifier emits the expected gesture
within the configured debounce window. Does NOT import any Python module
from `gesture_classifier` (which is C++ now).

Prerequisites:
  - gesture_classifier node running (e.g. via ros2-gesture.service or
    `ros2 launch gesture_classifier gesture_classifier.launch.py`)
  - Its require_lock / hand_gate_* defaults assumed (true).

The test exercises LOCK_ME because under the default hand-gate it is one
of only two gestures gated on a specific hand shape (LOCK_ME=open_palm,
UNLOCK=fist); open_palm is the easier shape to synthesise correctly.
To satisfy require_lock for our synthetic track, the test latches its
own track id onto /active_track/locked_track_id at start and restores
the prior value on exit (see snapshot_lock / restore_lock).

Usage:
  ros2 run rzv2h_bringup_drone e2e_smoke_test.py [--verbose]

Exit codes:
  0 — all checks passed
  1 — any check failed (timeout, unexpected gesture, classifier silent)
"""

import argparse
import math
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSHistoryPolicy,
    QoSDurabilityPolicy,
)
from std_msgs.msg import Header, UInt32

from rzv2h_hri_msgs.msg import GestureObservation
from rzv2h_human_pose_msgs.msg import (
    HandKeypoints2D,
    Keypoint2D,
    HumanPose2D,
    HumanPose2DArray,
)

# Use a track_id well outside the range a real IoU tracker would emit so
# our synthetic stream does not collide with whatever pose_bridge /
# active_track_selector is publishing live.
SYNTH_TRACK_ID = 65534


# ----- inlined COCO-17 keypoint fixtures (no Python rules import) ---------

# Layout mirrors the previous test_fixtures.py: image-x grows to the right,
# LEFT_* sits at smaller x. Neutral standing pose with shoulders y=200,
# nose y=130, hips y=400.

NOSE, LE, RE, LR, RR = 0, 1, 2, 3, 4
LS, RS, LEL, REL, LW, RW = 5, 6, 7, 8, 9, 10
LH, RH, LK, RK, LA, RA = 11, 12, 13, 14, 15, 16


def _kp(x: float, y: float, c: float = 0.9) -> Keypoint2D:
    m = Keypoint2D()
    m.x = float(x)
    m.y = float(y)
    m.confidence = float(c)
    return m


def _pose(track_id: int, modify=None) -> HumanPose2D:
    p = HumanPose2D()
    p.track_id = track_id
    p.bbox_x, p.bbox_y, p.bbox_w, p.bbox_h = 100, 100, 200, 600
    p.confidence = 0.9
    # Neutral keypoints, mutated below.
    base = [
        (350, 130, 0.95),  # nose
        (345, 125, 0.9),   # left_eye
        (355, 125, 0.9),   # right_eye
        (335, 130, 0.8),   # left_ear
        (365, 130, 0.8),   # right_ear
        (300, 200, 0.95),  # left_shoulder
        (400, 200, 0.95),  # right_shoulder
        (270, 270, 0.9),   # left_elbow
        (430, 270, 0.9),   # right_elbow
        (250, 340, 0.9),   # left_wrist
        (450, 340, 0.9),   # right_wrist
        (310, 400, 0.9),   # left_hip
        (390, 400, 0.9),   # right_hip
        (310, 540, 0.8),
        (390, 540, 0.8),
        (310, 680, 0.7),
        (390, 680, 0.7),
    ]
    if modify is not None:
        modify(base)
    # HumanPose2D.keypoints is variable-length — pre-size + declare layout.
    p.keypoint_format = HumanPose2D.KEYPOINT_FORMAT_COCO_17
    p.keypoints = [Keypoint2D() for _ in range(len(base))]
    for i, (x, y, c) in enumerate(base):
        p.keypoints[i] = _kp(x, y, c)
    return p


def neutral_pose(track_id: int) -> HumanPose2D:
    return _pose(track_id)


def lock_me_pose(track_id: int) -> HumanPose2D:
    """Right hand at head height, x near nose (matches is_lock_me rule)."""
    def _mut(kp):
        kp[RW]  = (380, 100, 0.9)  # right wrist near nose, above shoulder
        kp[REL] = (410, 160, 0.9)
    return _pose(track_id, _mut)


def open_palm_hand() -> HandKeypoints2D:
    """Synthetic 21-landmark open palm. wrist at (300,300), every fingertip
    > 1.55× the MCP→wrist distance so build_hand_ctx counts 5 extended.
    """
    h = HandKeypoints2D()
    h.header.frame_id = "camera"
    h.track_id = 0
    h.handedness = HandKeypoints2D.HAND_UNKNOWN
    h.confidence = 1.0
    # wrist, 4-bone fingers ×5 (thumb, index, middle, ring, pinky).
    # Place MCPs ~30 px from wrist, TIPs ~80 px from wrist → ratio ~2.6 > 1.55.
    wrist = (300.0, 300.0)
    finger_dirs = [
        (-1.0,  0.0),  # thumb (image-left)
        ( 0.0, -1.0),  # index (up)
        ( 0.3, -1.1),  # middle
        ( 0.6, -1.0),  # ring
        ( 0.9, -0.8),  # pinky
    ]

    def at(d, scale):
        n = math.hypot(d[0], d[1])
        ux, uy = d[0] / n, d[1] / n
        return (wrist[0] + ux * scale, wrist[1] + uy * scale)

    # Order: wrist(0), then per-finger CMC/MCP, MCP, IP, TIP.
    layout = [0.0] * 21
    layout[0] = wrist
    # Thumb: 1=CMC, 2=MCP, 3=IP, 4=TIP
    layout[1]  = at(finger_dirs[0], 12)
    layout[2]  = at(finger_dirs[0], 24)
    layout[3]  = at(finger_dirs[0], 50)
    layout[4]  = at(finger_dirs[0], 80)
    # Index 5=MCP 6=PIP 7=DIP 8=TIP
    layout[5]  = at(finger_dirs[1], 30)
    layout[6]  = at(finger_dirs[1], 50)
    layout[7]  = at(finger_dirs[1], 70)
    layout[8]  = at(finger_dirs[1], 90)
    # Middle 9..12
    layout[9]  = at(finger_dirs[2], 30)
    layout[10] = at(finger_dirs[2], 50)
    layout[11] = at(finger_dirs[2], 70)
    layout[12] = at(finger_dirs[2], 90)
    # Ring 13..16
    layout[13] = at(finger_dirs[3], 30)
    layout[14] = at(finger_dirs[3], 50)
    layout[15] = at(finger_dirs[3], 70)
    layout[16] = at(finger_dirs[3], 90)
    # Pinky 17..20
    layout[17] = at(finger_dirs[4], 28)
    layout[18] = at(finger_dirs[4], 45)
    layout[19] = at(finger_dirs[4], 62)
    layout[20] = at(finger_dirs[4], 78)

    # HandKeypoints2D.keypoints is variable-length — pre-size + declare layout.
    h.keypoint_format = HandKeypoints2D.KEYPOINT_FORMAT_MEDIAPIPE_21
    h.keypoints = [Keypoint2D() for _ in range(len(layout))]
    for i, (x, y) in enumerate(layout):
        h.keypoints[i] = _kp(x, y, 1.0)
    return h


# ----- ROS node -----------------------------------------------------------

class SmokeNode(Node):
    def __init__(self, verbose: bool):
        super().__init__("e2e_smoke_test")
        self.verbose = verbose
        self.lock = threading.Lock()
        # Track gestures *for our synthetic track id only* so real-person
        # detections sharing /perception/gestures don't contaminate the
        # assertion.
        self.synth_last_gesture = None
        self.synth_gesture_count = 0

        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        cmd_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        # Match the latched publisher in active_track_selector so the
        # classifier sees our id as the locked one. transient_local +
        # reliable + keep_last 1 — last-writer-wins.
        latched_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.pub_pose = self.create_publisher(
            HumanPose2DArray, "/perception/poses", sensor_qos)
        self.pub_hand = self.create_publisher(
            HandKeypoints2D, "/perception/hand_landmarks", sensor_qos)
        self.pub_locked = self.create_publisher(
            UInt32, "/active_track/locked_track_id", latched_qos)
        self.create_subscription(
            GestureObservation, "/perception/gestures", self._on_gesture, cmd_qos)
        # Snapshot subscriber for the previous lock value so we can
        # restore it on exit instead of leaving the synthetic id latched
        # on a production topic.
        self.prev_locked_track_id = None
        self._prev_lock_received = threading.Event()
        # Flag flipped the first time claim_lock() actually writes our
        # synthetic id. Gates restore_lock(); see its docstring for why
        # we must not publish on the production topic if we never
        # claimed it.
        self.claimed_lock = False
        self.create_subscription(
            UInt32, "/active_track/locked_track_id",
            self._on_prev_locked, latched_qos)

    def _on_gesture(self, msg: GestureObservation):
        # Only act on messages emitted for our synthetic track id.
        if int(msg.track_id) != SYNTH_TRACK_ID:
            return
        with self.lock:
            self.synth_last_gesture = int(msg.observation)
            self.synth_gesture_count += 1
        if self.verbose:
            self.get_logger().info(
                f"recv gesture={msg.observation} hold={msg.hold_frames} "
                f"tid={msg.track_id} confidence={msg.confidence:.2f}")

    def _on_prev_locked(self, msg: UInt32):
        # Capture the first value that arrives BEFORE we publish anything
        # of our own, and reject our synthetic id outright in case
        # snapshot_lock timed out and our publication arrived through the
        # subscription loop-back.
        if self._prev_lock_received.is_set():
            return
        if int(msg.data) == SYNTH_TRACK_ID:
            return
        self.prev_locked_track_id = int(msg.data)
        self._prev_lock_received.set()

    def snapshot_lock(self, timeout_s: float = 1.0) -> bool:
        """Spin the executor until the selector's latched value is
        replayed (transient_local) or the timeout expires. Returns True
        if a non-synthetic value was captured. Event.wait() would block
        the executor and starve the rclpy callback that captures it."""
        t_end = time.monotonic() + timeout_s
        while time.monotonic() < t_end and not self._prev_lock_received.is_set():
            rclpy.spin_once(self, timeout_sec=0.05)
        return self._prev_lock_received.is_set()

    def claim_lock(self):
        """Publish our synthetic track id on the latched locked_track_id
        topic. Last-writer-wins, so we override whatever the live
        active_track_selector last said. Sets claimed_lock so
        restore_lock() knows it actually needs to publish a restore."""
        m = UInt32()
        m.data = SYNTH_TRACK_ID
        self.pub_locked.publish(m)
        self.claimed_lock = True

    def restore_lock(self):
        """Republish the lock value the selector had latched before the
        test ran — but ONLY if claim_lock() actually wrote our synthetic
        id at some point. If the test aborted before claim_lock (e.g.
        --require-prior-lock snapshot timeout), the production topic
        was never touched and we must not publish anything on it now.

        If we did claim but never captured a prior value, publish 0 —
        the same "unlocked" sentinel active_track_selector uses when no
        target is active. Skipping the restore in that case would leave
        our synthetic 65534 latched on the production topic."""
        if not self.claimed_lock:
            return
        m = UInt32()
        m.data = int(self.prev_locked_track_id or 0)
        self.pub_locked.publish(m)

    def publish_pose(self, p: HumanPose2D, frame_w=640, frame_h=480):
        arr = HumanPose2DArray()
        arr.header = Header()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.header.frame_id = "camera"
        arr.frame_w = frame_w
        arr.frame_h = frame_h
        p.header = arr.header
        arr.poses.append(p)
        self.pub_pose.publish(arr)

    def publish_hand(self, h: HandKeypoints2D):
        h.header.stamp = self.get_clock().now().to_msg()
        self.pub_hand.publish(h)

    def stream(self, pose_fn, with_hand: bool, duration_s: float, rate_hz: float):
        """Publish at rate_hz for duration_s. Reset gesture buffer first.

        Hand-then-pose ordering matters: the classifier's hand_gate runs
        on the pose-receive path and reads the last hand timestamp. If a
        pose is processed before any hand has been seen (start of a hand-
        gated stream block), hand_gate_fail_closed gates LOCK_ME / UNLOCK
        to NONE and the per-track debounce never builds. Publishing hand
        before pose closes that race within the loop iteration.
        """
        with self.lock:
            self.synth_last_gesture = None
            self.synth_gesture_count = 0
        period = 1.0 / rate_hz
        # One-shot pre-warm of the hand topic so the very first pose of a
        # hand-gated stream block already has a fresh hand to gate on.
        if with_hand:
            for _ in range(3):
                self.publish_hand(open_palm_hand())
                rclpy.spin_once(self, timeout_sec=0.01)
        t_end = time.monotonic() + duration_s
        # Re-claim the lock every reclaim_period_s in case
        # active_track_selector publishes mid-stream (it does on every
        # locked-track transition). Last-writer-wins on the latched
        # topic, so a real selector emission can shadow our synthetic id
        # for up to reclaim_period_s (~15 frames at the 30 Hz publish
        # rate used by the checks below). Drop the period if a test
        # needs tighter bounds.
        next_reclaim = time.monotonic()
        reclaim_period_s = 0.5
        while time.monotonic() < t_end:
            now = time.monotonic()
            if now >= next_reclaim:
                self.claim_lock()
                next_reclaim = now + reclaim_period_s
            if with_hand:
                self.publish_hand(open_palm_hand())
            self.publish_pose(pose_fn(track_id=SYNTH_TRACK_ID))
            rclpy.spin_once(self, timeout_sec=period)


# ----- checks -------------------------------------------------------------

def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--verbose", "-v", action="store_true")
    parser.add_argument(
        "--snapshot-timeout", type=float, default=3.0,
        help="Seconds to wait for the selector's latched lock value to "
             "replay before falling back to 0 on restore. Bump this on "
             "boards where DDS discovery is slow.")
    parser.add_argument(
        "--require-prior-lock", action="store_true",
        help="Fail the test if the snapshot does not capture a prior "
             "lock value within --snapshot-timeout. Use this in CI runs "
             "against a known-active active_track_selector so a 0 "
             "restore never sneaks through.")
    args = parser.parse_args()

    rclpy.init()
    node = SmokeNode(args.verbose)

    passed = 0
    failed = 0
    restore_failed = False

    def check(name: str, ok: bool, extra: str = ""):
        nonlocal passed, failed
        status = "PASS" if ok else "FAIL"
        msg = f"  [{status}] {name}"
        if extra:
            msg += f"  ({extra})"
        print(msg, flush=True)
        if ok: passed += 1
        else:  failed += 1

    try:
        # Discover: wait briefly for subscriber connect, then capture
        # whatever active_track_selector last latched on
        # /active_track/locked_track_id so we can restore it on exit.
        # transient_local replay should deliver it within ~50 ms but DDS
        # discovery on a busy board can be much slower; --snapshot-timeout
        # defaults to 3 s.
        time.sleep(1.0)
        prior_seen = node.snapshot_lock(timeout_s=args.snapshot_timeout)
        if not prior_seen:
            msg = (f"  [WARN] no prior locked_track_id publisher seen within "
                   f"{args.snapshot_timeout:.1f}s — test will restore to 0 on exit")
            if args.require_prior_lock:
                print(msg, file=sys.stderr, flush=True)
                check("snapshot captured prior locked_track_id",
                      False,
                      "--require-prior-lock set but no value arrived")
                raise RuntimeError("snapshot timeout with --require-prior-lock")
            print(msg, flush=True)

        # Claim the synthetic track as the locked one. The classifier
        # reads locked_track_id from a latched topic; only the *latest*
        # value wins. We reclaim before each step and again inside
        # stream() on a slow timer so a mid-test selector emission only
        # leaks one cycle into the stream block before our id wins back.
        node.claim_lock()

        # ── 1. Classifier is alive: streaming neutral poses must produce
        #      at least one GESTURE message *for our synthetic track id*
        #      within a few seconds.
        print("\n[1] stream neutral pose for 3 s, expect classifier emits >= 1 msg")
        node.claim_lock()
        node.stream(neutral_pose, with_hand=False, duration_s=3.0, rate_hz=30.0)
        with node.lock:
            n = node.synth_gesture_count
        check("classifier responding to /perception/poses",
              n > 0, f"got {n} messages for tid={SYNTH_TRACK_ID}")

        # ── 2. Stream LOCK_ME pose + open_palm hand long enough to clear
        #      the default min_hold_frames.LOCK_ME=40 (~2 s at 20 Hz). We
        #      pick LOCK_ME because the hand gate only checks it and
        #      UNLOCK; other gestures would also need explicit hand
        #      shape validation skipped.
        print("\n[2] stream LOCK_ME pose + open_palm hand for 4 s, expect LOCK_ME")
        node.claim_lock()
        node.stream(lock_me_pose, with_hand=True, duration_s=4.0, rate_hz=30.0)
        with node.lock:
            g = node.synth_last_gesture
        check("LOCK_ME emitted",
              g == GestureObservation.OBS_OPEN_PALM,
              f"got {g} (expected {GestureObservation.OBS_OPEN_PALM})")

        # ── 3. Switch back to neutral; gesture must decay to NONE.
        print("\n[3] stream neutral for 3 s, expect NONE")
        node.claim_lock()
        node.stream(neutral_pose, with_hand=False, duration_s=3.0, rate_hz=30.0)
        with node.lock:
            g = node.synth_last_gesture
        check("returns to NONE on neutral pose",
              g == GestureObservation.OBS_NONE,
              f"got {g}")

    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
    except RuntimeError as exc:
        # Raised by --require-prior-lock when snapshot times out.
        print(f"aborting checks: {exc}", file=sys.stderr, flush=True)
    finally:
        # Always attempt to restore the lock topic, even on failure /
        # Ctrl+C. Restore failure is *itself* a test failure because
        # this script touches a production topic and a silent swallow
        # would leave the live pipeline with a stale synthetic id
        # latched on /active_track/locked_track_id.
        try:
            if not node.claimed_lock:
                # Aborted before any claim_lock() — the production topic
                # was never written, so do not publish a restore value
                # (which would itself dirty the topic).
                print("  [INFO] no claim_lock() ran; production "
                      "locked_track_id left untouched", flush=True)
            else:
                node.restore_lock()
                if node.prev_locked_track_id is not None:
                    print(f"  [INFO] restored locked_track_id={node.prev_locked_track_id}",
                          flush=True)
                else:
                    print("  [WARN] no prior locked_track_id captured; "
                          "restored to 0 (unlocked)", flush=True)
                t_drain = time.monotonic() + 0.3
                while time.monotonic() < t_drain:
                    rclpy.spin_once(node, timeout_sec=0.05)
        except Exception as exc:
            restore_failed = True
            print(f"  [FAIL] restore_lock() raised: {exc}", file=sys.stderr, flush=True)
        node.destroy_node()
        rclpy.try_shutdown()

    if restore_failed:
        failed += 1
        print("  [FAIL] /active_track/locked_track_id may be left dirty — "
              "republish manually if needed", file=sys.stderr, flush=True)

    print(f"\nSummary: {passed} passed, {failed} failed")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
