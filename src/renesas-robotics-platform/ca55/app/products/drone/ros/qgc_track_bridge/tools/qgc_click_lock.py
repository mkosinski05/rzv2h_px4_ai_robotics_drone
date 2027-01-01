#!/usr/bin/env python3
"""
qgc_click_lock.py — transparent overlay for click-to-lock person tracking
                    + draggable gesture info panel
                    + draggable drone control panel (orbit / follow buttons).

Run on the PC (not on the board).  Drag the semi-transparent window over
QGC's video pane, then:

  Left-click   → MAV_CMD_CAMERA_TRACK_POINT  (lock nearest person)
  Right-click  → MAV_CMD_CAMERA_STOP_TRACKING (release lock)
  Scroll-up/dn → resize overlay window
  Middle-drag  → move overlay window

Gesture panel (separate floating window):
  - Draggable: click anywhere on the panel title bar to move it
  - Alpha slider on right edge: drag up = more opaque, down = transparent
  - Shows 4 ORBIT arm-pose diagrams + all other gesture descriptions
  - Active gesture highlighted in cyan; dims non-usable gestures
  - NOTE: ALL gestures except LOCK_ME require a locked target (tid > 0)

Control panel (separate floating window):
  - Toggle buttons: ↺ Orbit CCW, ↻ Orbit CW (mutually exclusive), ▶ Follow
  - Active = bright cyan; click again to deactivate (drone holds position)
  - Orbit sends ORBIT_LEFT/ORBIT_RIGHT gesture to board at 5 Hz via UDP
  - Follow toggles px4_follower enable/disable via bridge (UDP port 50022)
  - Orbit buttons require a locked target (TID > 0)

Requirements (PC-side):
    pip install pymavlink

Usage:
    # From Harry network (laptop 192.168.1.x) — via TP-Link port forwarding:
    python3 qgc_click_lock.py [--host 192.168.1.61] [--port 14560]
    # From TP-Link direct (laptop 192.168.0.x) — direct to board:
    python3 qgc_click_lock.py --host 192.168.0.141 [--port 14560]
                               [--width 640] [--height 480]
                               [--alpha 0.15]
                               [--panel-alpha 0.88]
                               [--gesture-port 50020]
                               [--ctrl-port 50022]
"""
import argparse
import os
import socket
import struct
import sys
import threading
import time

os.environ.setdefault('MAVLINK20', '1')

try:
    import tkinter as tk
except ImportError:
    sys.exit('tkinter not found — install python3-tk')

try:
    from pymavlink import mavutil
    from pymavlink.dialects.v20 import common as mav
except ImportError:
    sys.exit('pymavlink not found — run: pip install pymavlink')

# ── Gesture IDs (mirror rules.py) ────────────────────────────────────────────
G_NONE        = 0
G_HOVER       = 1
G_CLIMB       = 2
G_DESCEND     = 3
G_YAW_LEFT    = 4
G_YAW_RIGHT   = 5
G_FORWARD     = 6
G_BACKWARD    = 7
G_LOCK_ME     = 8
G_UNLOCK      = 9
G_LAND        = 10
G_RTL         = 11
G_ORBIT_UP    = 12
G_ORBIT_DOWN  = 13
G_ORBIT_LEFT  = 14
G_ORBIT_RIGHT = 15

GESTURE_NAMES = {
    G_NONE: 'NONE', G_HOVER: 'HOVER', G_CLIMB: 'CLIMB',
    G_DESCEND: 'DESCEND', G_YAW_LEFT: 'YAW_LEFT', G_YAW_RIGHT: 'YAW_RIGHT',
    G_FORWARD: 'FORWARD', G_BACKWARD: 'BACKWARD', G_LOCK_ME: 'LOCK_ME',
    G_UNLOCK: 'UNLOCK', G_LAND: 'LAND', G_RTL: 'RTL',
    G_ORBIT_UP: 'ORBIT_UP', G_ORBIT_DOWN: 'ORBIT_DOWN',
    G_ORBIT_LEFT: 'ORBIT_LEFT', G_ORBIT_RIGHT: 'ORBIT_RIGHT',
}

_ORBIT_FAMILY = {G_ORBIT_UP, G_ORBIT_DOWN, G_ORBIT_LEFT, G_ORBIT_RIGHT}

# ── Gesture reference table ───────────────────────────────────────────────────
# (id, name, body_description, command_label, lock_required)
#
# Arm convention (no mirror, user faces camera):
#   img-LEFT  (kpts[LEFT_*])  = user's anatomical RIGHT arm
#   img-RIGHT (kpts[RIGHT_*]) = user's anatomical LEFT arm
#
# IMPORTANT: CLIMB/DESCEND use img-RIGHT = YOUR LEFT ARM.
#            ORBIT/YAW_LEFT use img-LEFT  = YOUR RIGHT ARM.
_GESTURE_REF = [
    (G_ORBIT_UP,    'ORBIT_UP',    'R-arm: forearm↑',    '▲ alt+',        True),
    (G_ORBIT_DOWN,  'ORBIT_DOWN',  'R-arm: forearm↓',    '▼ alt−',        True),
    (G_ORBIT_RIGHT, 'ORBIT_RIGHT', 'R-arm: straight out','↻ orbit CW',    True),
    (G_ORBIT_LEFT,  'ORBIT_LEFT',  'R-arm: forearm in',  '↺ orbit CCW',   True),
    (G_HOVER,       'HOVER',       'Both arms T-pose',   'Hover',          True),
    (G_CLIMB,       'CLIMB',       'L-wrist above head', 'Climb',          True),
    (G_DESCEND,     'DESCEND',     'L-wrist below hip',  'Descend',        True),
    (G_YAW_LEFT,    'YAW_LEFT',    'R-arm extend right', 'Yaw left',       True),
    (G_YAW_RIGHT,   'YAW_RIGHT',   'L-arm extend left',  'Yaw right',      True),
    (G_LOCK_ME,     'LOCK_ME',     'Palm near face',     '🔒 Lock me',     False),
    (G_UNLOCK,      'UNLOCK',      'Arms cross chest',   '🔓 Unlock',      True),
    (G_LAND,        'LAND',        'X above head',       'Land',           True),
    (G_RTL,         'RTL',         'Both hands→head',    'RTL',            True),
]

# ── ORBIT arm-pose geometry ───────────────────────────────────────────────────
# (shoulder_xy, elbow_xy, wrist_xy) in a 70×52 coordinate box.
# Shoulder at right, upper arm goes left, forearm direction varies.
_ARM_POSES = {
    G_ORBIT_RIGHT: ((62, 26), (32, 26), ( 4, 26)),
    G_ORBIT_LEFT:  ((62, 26), (32, 26), (55, 44)),
    G_ORBIT_UP:    ((62, 26), (32, 26), (32,  4)),
    G_ORBIT_DOWN:  ((62, 26), (32, 26), (32, 50)),
}
_ARROW_DELTA = {
    G_ORBIT_RIGHT: (-8,   0),
    G_ORBIT_LEFT:  ( 7,   9),
    G_ORBIT_UP:    ( 0,  -8),
    G_ORBIT_DOWN:  ( 0,   8),
}


def _draw_orbit_cell(canvas, ox, oy, gid, active, cell_w=92, cell_h=80):
    tag = f'gp_{gid}'
    canvas.delete(tag)

    c_arm   = '#00FFFF' if active else '#909090'
    c_joint = '#00FFFF' if active else '#787878'
    c_bg    = '#001a26' if active else '#1e1e1e'
    c_bord  = '#00AAAA' if active else '#505050'
    c_lbl   = '#00FFFF' if active else '#808080'

    canvas.create_rectangle(ox, oy, ox + cell_w, oy + cell_h,
                            fill=c_bg, outline=c_bord,
                            width=2 if active else 1, tags=tag)
    if gid not in _ARM_POSES:
        return

    shoulder, elbow, wrist = _ARM_POSES[gid]
    draw_h = cell_h - 22
    scx = (cell_w - 10) / 70
    scy = draw_h / 52

    def tx(x): return ox + 5 + int(x * scx)
    def ty(y): return oy + 5 + int(y * scy)

    # Head
    hx, hy = tx(shoulder[0] + 10), ty(shoulder[1] - 16)
    canvas.create_oval(hx-5, hy-5, hx+5, hy+5, fill=c_joint, outline='', tags=tag)

    # Upper arm + forearm
    canvas.create_line(tx(shoulder[0]), ty(shoulder[1]),
                       tx(elbow[0]),    ty(elbow[1]),
                       fill=c_arm, width=3, tags=tag)
    canvas.create_line(tx(elbow[0]), ty(elbow[1]),
                       tx(wrist[0]), ty(wrist[1]),
                       fill=c_arm, width=3, tags=tag)

    # Joints
    for jx, jy in (shoulder, elbow, wrist):
        cx, cy = tx(jx), ty(jy)
        canvas.create_oval(cx-4, cy-4, cx+4, cy+4,
                           fill=c_joint, outline='', tags=tag)

    # Arrow on wrist
    if gid in _ARROW_DELTA:
        dx, dy = _ARROW_DELTA[gid]
        wx, wy = tx(wrist[0]), ty(wrist[1])
        ax = wx + int(dx * scx * 0.8)
        ay = wy + int(dy * scy * 0.8)
        px_a, py_a = -dy * 0.38, dx * 0.38
        canvas.create_polygon(ax, ay,
                              wx + int(px_a), wy + int(py_a),
                              wx - int(px_a), wy - int(py_a),
                              fill=c_arm, outline='', tags=tag)

    # Labels
    gname = GESTURE_NAMES.get(gid, '')
    cmd   = next((r[3] for r in _GESTURE_REF if r[0] == gid), '')
    canvas.create_text(ox + cell_w // 2, oy + cell_h - 13,
                       text=gname, fill=c_lbl,
                       font=('Courier', 7, 'bold'), anchor='center', tags=tag)
    canvas.create_text(ox + cell_w // 2, oy + cell_h - 4,
                       text=cmd, fill=c_lbl,
                       font=('Courier', 7), anchor='center', tags=tag)


# ─────────────────────────────────────────────────────────────────────────────

def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument('--host',         default='192.168.0.141',
                   help='TP-Link WAN IP or board IP reachable from PC '
                        '(default 192.168.1.61 — via port forwarding from Harry network; '
                        'use 192.168.0.141 if connected directly to TP-Link_AB80)')
    p.add_argument('--port',         type=int, default=14560)
    p.add_argument('--width',        type=int, default=640)
    p.add_argument('--height',       type=int, default=480)
    p.add_argument('--alpha',        type=float, default=0.15,
                   help='overlay window transparency 0.05-0.5 (default 0.15)')
    p.add_argument('--panel-alpha',  type=float, default=0.88,
                   help='info panel opacity 0.2-1.0 (default 0.88)')
    p.add_argument('--gesture-port', type=int, default=50020)
    p.add_argument('--ctrl-port',    type=int, default=CTRL_PORT,
                   help='UDP port on board for orbit/follow control (default 50022)')
    p.add_argument('--fullscreen',   action='store_true')
    return p.parse_args()


# ── Gesture info panel (separate draggable window) ────────────────────────────

class GesturePanel:
    """Floating, draggable window showing gesture reference + live status."""

    ALPHA_MIN  = 0.15
    ALPHA_MAX  = 1.0
    SLIDER_W   = 32          # right-edge alpha slider width
    TITLEBAR_H = 22          # drag handle at top
    CELL_W     = 90
    CELL_H     = 82
    PAD        = 10
    HDR_H      = 26
    TXT_ROW_H  = 22
    N_TXT_COLS = 2

    def __init__(self, parent, gest_lock, gest_state_ref, initial_alpha=0.88):
        self._lock      = gest_lock
        self._state_ref = gest_state_ref   # dict updated by receiver thread

        self._alpha         = max(self.ALPHA_MIN, min(self.ALPHA_MAX, initial_alpha))
        self._alpha_dragging = False
        self._last_gid      = -1
        self._drag_x = self._drag_y = 0

        # Compute fixed panel dimensions
        orbit_row_w = 4 * self.CELL_W + 2 * self.PAD
        text_gestures = [r for r in _GESTURE_REF if r[0] not in _ORBIT_FAMILY]
        n_txt_rows = -(-len(text_gestures) // self.N_TXT_COLS)  # ceiling div
        self._panel_w = orbit_row_w + self.SLIDER_W
        self._panel_h = (self.TITLEBAR_H + self.HDR_H + self.PAD + 6 +
                         self.CELL_H + self.PAD +
                         n_txt_rows * self.TXT_ROW_H + self.PAD)

        self.win = tk.Toplevel(parent)
        self.win.title('')
        self.win.overrideredirect(True)          # no OS title bar
        self.win.attributes('-topmost', True)
        self.win.attributes('-alpha', self._alpha)
        self.win.configure(bg='#0a0a0a')
        self.win.geometry(
            f'{self._panel_w}x{self._panel_h}+80+80')

        self.canvas = tk.Canvas(
            self.win, width=self._panel_w, height=self._panel_h,
            bg='#0a0a0a', highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True)

        self._draw_titlebar()
        self._draw_alpha_slider()
        self._redraw_content(force=True)

        # Bindings
        self.canvas.bind('<Button-1>',           self._on_press)
        self.canvas.bind('<B1-Motion>',          self._on_drag)
        self.canvas.bind('<ButtonRelease-1>',    self._on_release)

        # Periodic refresh at 5 Hz
        self._schedule_refresh()

    # ── Helpers ──────────────────────────────────────────────────────────

    def _in_slider_zone(self, x):
        return x >= self._panel_w - self.SLIDER_W

    def _in_titlebar(self, y):
        return y < self.TITLEBAR_H

    def _y_to_alpha(self, y):
        pad = 30
        track_h = max(self._panel_h - 2 * pad, 1)
        norm = 1.0 - max(0.0, min(1.0, (y - pad) / track_h))
        return self.ALPHA_MIN + norm * (self.ALPHA_MAX - self.ALPHA_MIN)

    def _alpha_to_y(self, alpha):
        pad = 30
        track_h = self._panel_h - 2 * pad
        norm = (alpha - self.ALPHA_MIN) / (self.ALPHA_MAX - self.ALPHA_MIN)
        return int(pad + (1.0 - norm) * track_h)

    def _set_alpha(self, a):
        self._alpha = max(self.ALPHA_MIN, min(self.ALPHA_MAX, a))
        self.win.attributes('-alpha', self._alpha)
        self._draw_alpha_slider()

    # ── Drawing ───────────────────────────────────────────────────────────

    def _draw_titlebar(self):
        self.canvas.delete('titlebar')
        w = self._panel_w - self.SLIDER_W
        # Background bar
        self.canvas.create_rectangle(
            0, 0, w, self.TITLEBAR_H,
            fill='#1a1a2e', outline='#333355', tags='titlebar')
        # Drag dots + label
        self.canvas.create_text(
            12, self.TITLEBAR_H // 2,
            text='⠿', fill='#555588', font=('Courier', 11),
            anchor='w', tags='titlebar')
        self.canvas.create_text(
            w // 2, self.TITLEBAR_H // 2,
            text='GESTURE GUIDE  ·  R/L = your arm (no-mirror cam)  ·  drag',
            fill='#8888aa', font=('Courier', 7),
            anchor='center', tags='titlebar')

    def _draw_alpha_slider(self):
        self.canvas.delete('alpha_sl')
        sw = self.SLIDER_W
        sx = self._panel_w - sw
        h  = self._panel_h
        pad = 30

        # Gradient background: dark gray at bottom → mid-gray at top
        steps = 24
        track_h = h - 2 * pad
        for i in range(steps):
            y0 = pad + i * track_h // steps
            y1 = pad + (i + 1) * track_h // steps
            g  = int(0x0a + (0x40 - 0x0a) * (steps - 1 - i) / (steps - 1))
            canvas_color = f'#{g:02x}{g:02x}{g:02x}'
            self.canvas.create_rectangle(
                sx, y0, sx + sw, y1,
                fill=canvas_color, outline='', tags='alpha_sl')

        # Border
        self.canvas.create_rectangle(
            sx, 0, sx + sw, h,
            fill='', outline='#333333', width=1, tags='alpha_sl')

        # Center track line
        cx = sx + sw // 2
        self.canvas.create_line(cx, pad, cx, h - pad,
                                fill='#444444', width=1, tags='alpha_sl')

        # Tick marks
        for pct in (100, 75, 50, 25, 0):
            a_val = self.ALPHA_MIN + pct/100*(self.ALPHA_MAX - self.ALPHA_MIN)
            ty    = self._alpha_to_y(a_val)
            self.canvas.create_line(sx+5, ty, sx+sw-5, ty,
                                    fill='#555555', tags='alpha_sl')
            self.canvas.create_text(cx, ty - 6, text=f'{pct}%',
                                    fill='#555555', font=('Courier', 6),
                                    anchor='center', tags='alpha_sl')

        # Handle
        hy  = self._alpha_to_y(self._alpha)
        hw, hh = sw - 6, 18
        hx  = sx + 3
        # Shadow
        self.canvas.create_rectangle(
            hx+1, hy-hh//2+1, hx+hw+1, hy+hh//2+1,
            fill='#000000', outline='', tags='alpha_sl')
        # Body — shifts cyan(opaque) → dark(transparent)
        iv = int(0x22 + (0xCC-0x22) *
                 (self._alpha - self.ALPHA_MIN) / (self.ALPHA_MAX - self.ALPHA_MIN))
        self.canvas.create_rectangle(
            hx, hy-hh//2, hx+hw, hy+hh//2,
            fill=f'#00{iv:02x}{iv:02x}', outline='#00FFFF',
            width=1, tags='alpha_sl')
        pct_v = int((self._alpha - self.ALPHA_MIN) /
                    (self.ALPHA_MAX - self.ALPHA_MIN) * 100)
        self.canvas.create_text(
            cx, hy, text=f'{pct_v}%',
            fill='white', font=('Courier', 7, 'bold'),
            anchor='center', tags='alpha_sl')

        # "α BG" label
        self.canvas.create_text(cx, pad - 18, text='α',
                                fill='#777777', font=('Courier', 10, 'bold'),
                                anchor='center', tags='alpha_sl')
        self.canvas.create_text(cx, pad - 8, text='BG',
                                fill='#444444', font=('Courier', 6),
                                anchor='center', tags='alpha_sl')

    def _redraw_content(self, force=False):
        with self._lock:
            gid    = self._state_ref['gid']
            ts     = self._state_ref['ts']
            locked = self._state_ref['locked']

        if time.monotonic() - ts > 2.0:
            gid = G_NONE

        if not force and gid == self._last_gid:
            return
        self._last_gid = gid

        self.canvas.delete('gp')

        content_w = self._panel_w - self.SLIDER_W
        y0        = self.TITLEBAR_H

        # ── Header ────────────────────────────────────────────────────
        self.canvas.create_rectangle(
            0, y0, content_w, y0 + self.HDR_H,
            fill='#0d0d18', outline='#222233', tags='gp')

        lock_str   = f'🔒 TID {locked}' if locked else '🔓  NO LOCK'
        lock_color = '#00FF44'           if locked else '#888888'
        self.canvas.create_text(
            8, y0 + self.HDR_H // 2,
            text=lock_str, fill=lock_color,
            font=('Courier', 9, 'bold'), anchor='w', tags='gp')

        ref_row = next((r for r in _GESTURE_REF if r[0] == gid), None)
        cmd_str = ref_row[3] if ref_row else ''
        if gid != G_NONE:
            gc = '#00FFFF' if gid in _ORBIT_FAMILY else '#FFEE44'
            gt = f'▶ {cmd_str}'
        else:
            gc = '#444444'
            gt = '— no gesture —'
        self.canvas.create_text(
            content_w - 6, y0 + self.HDR_H // 2,
            text=gt, fill=gc,
            font=('Courier', 9, 'bold'), anchor='e', tags='gp')

        # ── Divider ───────────────────────────────────────────────────
        dy = y0 + self.HDR_H
        self.canvas.create_line(0, dy, content_w, dy,
                                fill='#2a2a2a', tags='gp')

        # ── ORBIT arm diagrams ────────────────────────────────────────
        # Hint: raise your-R arm, upper arm horizontal, forearm varies
        self.canvas.create_text(
            content_w // 2, dy + 7,
            text='ORBIT (needs 🔒) — right arm: upper-arm horizontal, elbow at shoulder height, left arm DOWN',
            fill='#666677', font=('Courier', 6), anchor='center', tags='gp')

        orbit_ids = [G_ORBIT_UP, G_ORBIT_DOWN, G_ORBIT_RIGHT, G_ORBIT_LEFT]
        oy = dy + self.PAD + 6
        for i, oid in enumerate(orbit_ids):
            ox = self.PAD + i * self.CELL_W
            _draw_orbit_cell(self.canvas, ox, oy, oid,
                             active=(oid == gid),
                             cell_w=self.CELL_W, cell_h=self.CELL_H)

        # ── Divider ───────────────────────────────────────────────────
        ty_divider = oy + self.CELL_H + self.PAD - 2
        self.canvas.create_line(0, ty_divider, content_w, ty_divider,
                                fill='#2a2a2a', tags='gp')

        # ── Text gesture rows ─────────────────────────────────────────
        text_gestures = [r for r in _GESTURE_REF if r[0] not in _ORBIT_FAMILY]
        ty_start = ty_divider + 4
        col_w    = content_w // self.N_TXT_COLS

        for idx, (g, nm, body, _, lock_req) in enumerate(text_gestures):
            row = idx // self.N_TXT_COLS
            col = idx % self.N_TXT_COLS
            tx  = col * col_w + col_w // 2
            ty  = ty_start + row * self.TXT_ROW_H + self.TXT_ROW_H // 2

            active = (g == gid)
            if active:
                c = '#00FFFF'
                self.canvas.create_rectangle(
                    col * col_w + 2, ty - self.TXT_ROW_H // 2 + 1,
                    col * col_w + col_w - 2, ty + self.TXT_ROW_H // 2,
                    fill='#001a1a', outline='#006666', tags='gp')
            elif not lock_req:
                c = '#DDDD88'   # LOCK_ME — always available, highlight slightly
            elif not locked:
                c = '#444444'   # locked required but no lock → dimmed
            else:
                c = '#aaaaaa'

            label = f'{nm}: {body}'
            self.canvas.create_text(
                tx, ty, text=label, fill=c,
                font=('Courier', 7, 'bold' if active else 'normal'),
                anchor='center', tags='gp')

    # ── Periodic refresh ──────────────────────────────────────────────────

    def _schedule_refresh(self):
        self._redraw_content()
        self.win.after(200, self._schedule_refresh)

    # ── Event handlers ────────────────────────────────────────────────────

    def _on_press(self, ev):
        if self._in_slider_zone(ev.x):
            self._alpha_dragging = True
            self._set_alpha(self._y_to_alpha(ev.y))
        else:
            self._alpha_dragging = False
            self._drag_x = ev.x_root
            self._drag_y = ev.y_root

    def _on_drag(self, ev):
        if self._alpha_dragging:
            self._set_alpha(self._y_to_alpha(ev.y))
        else:
            dx = ev.x_root - self._drag_x
            dy = ev.y_root - self._drag_y
            x  = self.win.winfo_x() + dx
            y  = self.win.winfo_y() + dy
            self.win.geometry(f'+{x}+{y}')
            self._drag_x = ev.x_root
            self._drag_y = ev.y_root

    def _on_release(self, ev):
        self._alpha_dragging = False


# ── Control panel (orbit + follow toggle buttons) ─────────────────────────────

CTRL_PORT = 50022       # PC → board: orbit/follow overrides
CTRL_MAGIC = b'OVEC'   # "Orbit VECtors" control channel


class ControlPanel:
    """Floating control panel with toggle buttons for orbit and follow."""

    PANEL_W    = 310
    TITLEBAR_H = 22
    BTN_H      = 50
    PAD        = 8
    STATUS_H   = 20
    PANEL_H    = TITLEBAR_H + PAD + BTN_H + PAD + BTN_H + PAD + STATUS_H + PAD

    def __init__(self, parent, gest_lock, gest_state_ref, board_host, ctrl_port):
        self._board_host = board_host
        self._ctrl_port  = ctrl_port
        self._gest_lock  = gest_lock
        self._gest_state = gest_state_ref

        self._lock        = threading.Lock()
        self._orbit_ccw   = False
        self._orbit_cw    = False
        self._follow      = False
        self._follow_cmd  = 0    # one-shot: 0=none, 1=enable, 2=disable
        self._is_dragging = False
        self._drag_x = self._drag_y = 0

        self.win = tk.Toplevel(parent)
        self.win.title('')
        self.win.overrideredirect(True)
        self.win.attributes('-topmost', True)
        self.win.configure(bg='#0a0a0a')
        self.win.geometry(f'{self.PANEL_W}x{self.PANEL_H}+410+80')

        self.canvas = tk.Canvas(
            self.win, width=self.PANEL_W, height=self.PANEL_H,
            bg='#0a0a0a', highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True)

        self.canvas.bind('<Button-1>',        self._on_press)
        self.canvas.bind('<B1-Motion>',       self._on_drag)
        self.canvas.bind('<ButtonRelease-1>', self._on_release)

        self._redraw()

        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        threading.Thread(target=self._sender_loop, daemon=True,
                         name='ctrl-send').start()

    # ── Layout ────────────────────────────────────────────────────────────

    def _half_w(self):
        return (self.PANEL_W - self.PAD * 3) // 2

    def _btn_orbit_ccw_bbox(self):
        x0 = self.PAD
        y0 = self.TITLEBAR_H + self.PAD
        return x0, y0, x0 + self._half_w(), y0 + self.BTN_H

    def _btn_orbit_cw_bbox(self):
        x0 = self.PAD * 2 + self._half_w()
        y0 = self.TITLEBAR_H + self.PAD
        return x0, y0, self.PANEL_W - self.PAD, y0 + self.BTN_H

    def _btn_follow_bbox(self):
        y0 = self.TITLEBAR_H + self.PAD * 2 + self.BTN_H
        return self.PAD, y0, self.PANEL_W - self.PAD, y0 + self.BTN_H

    def _status_y(self):
        return self.TITLEBAR_H + self.PAD * 3 + self.BTN_H * 2 + self.STATUS_H // 2

    # ── Drawing ───────────────────────────────────────────────────────────

    def _draw_button(self, tag, x0, y0, x1, y1, label, sublabel, active,
                     color_active='#00FFFF'):
        self.canvas.delete(tag)
        if active:
            c_bg = '#001a26'
            c_bord = color_active
            c_text = color_active
            bwidth = 2
            # Inner glow
            self.canvas.create_rectangle(x0 + 1, y0 + 1, x1 - 1, y1 - 1,
                                         fill='#002233', outline='', tags=tag)
        else:
            c_bg = '#1a1a1a'
            c_bord = '#404040'
            c_text = '#707070'
            bwidth = 1
        self.canvas.create_rectangle(x0, y0, x1, y1,
                                     fill=c_bg, outline=c_bord,
                                     width=bwidth, tags=tag)
        cx   = (x0 + x1) // 2
        cy_m = (y0 + y1) // 2 - (6 if sublabel else 0)
        self.canvas.create_text(cx, cy_m, text=label,
                                fill=c_text, font=('Courier', 12, 'bold'),
                                anchor='center', tags=tag)
        if sublabel:
            self.canvas.create_text(
                cx, cy_m + 14, text=sublabel,
                fill=c_text if active else '#555555',
                font=('Courier', 8), anchor='center', tags=tag)

    def _redraw(self):
        self.canvas.delete('ctrl')

        # Titlebar
        self.canvas.create_rectangle(0, 0, self.PANEL_W, self.TITLEBAR_H,
                                     fill='#12122a', outline='#333355', tags='ctrl')
        self.canvas.create_text(12, self.TITLEBAR_H // 2, text='⠿',
                                fill='#555588', font=('Courier', 11),
                                anchor='w', tags='ctrl')
        self.canvas.create_text(self.PANEL_W // 2, self.TITLEBAR_H // 2,
                                text='DRONE CONTROL  ·  drag',
                                fill='#8888aa', font=('Courier', 7),
                                anchor='center', tags='ctrl')

        with self._lock:
            orbit_ccw = self._orbit_ccw
            orbit_cw  = self._orbit_cw
            follow    = self._follow

        with self._gest_lock:
            locked = self._gest_state.get('locked', 0)

        self._draw_button('btn_ccw', *self._btn_orbit_ccw_bbox(),
                          '↺ ORBIT', 'CCW', orbit_ccw)
        self._draw_button('btn_cw', *self._btn_orbit_cw_bbox(),
                          '↻ ORBIT', 'CW', orbit_cw)
        self._draw_button('btn_follow', *self._btn_follow_bbox(),
                          '▶ FOLLOW', 'track & center', follow,
                          color_active='#00FF88')

        # Status
        sy = self._status_y()
        if (orbit_ccw or orbit_cw) and not locked:
            stxt, scol = '⚠  No lock — click person first', '#FF8800'
        elif orbit_ccw:
            stxt, scol = '● Orbit CCW active', '#00FFFF'
        elif orbit_cw:
            stxt, scol = '● Orbit CW active', '#00FFFF'
        elif follow:
            stxt, scol = '● Following person', '#00FF88'
        else:
            stxt, scol = '○ Idle — click to activate', '#555555'

        self.canvas.create_text(self.PANEL_W // 2, sy, text=stxt,
                                fill=scol, font=('Courier', 8),
                                anchor='center', tags='ctrl')

    # ── Toggle handlers ───────────────────────────────────────────────────

    def _toggle_orbit_ccw(self):
        with self._lock:
            self._orbit_ccw = not self._orbit_ccw
            self._orbit_cw  = False
        self._redraw()

    def _toggle_orbit_cw(self):
        with self._lock:
            self._orbit_cw  = not self._orbit_cw
            self._orbit_ccw = False
        self._redraw()

    def _toggle_follow(self):
        with self._lock:
            self._follow     = not self._follow
            self._follow_cmd = 1 if self._follow else 2
        self._redraw()

    # ── Hit-test + drag ───────────────────────────────────────────────────

    @staticmethod
    def _hit(ev, bbox):
        x0, y0, x1, y1 = bbox
        return x0 <= ev.x <= x1 and y0 <= ev.y <= y1

    def _on_press(self, ev):
        if self._hit(ev, self._btn_orbit_ccw_bbox()):
            self._toggle_orbit_ccw()
        elif self._hit(ev, self._btn_orbit_cw_bbox()):
            self._toggle_orbit_cw()
        elif self._hit(ev, self._btn_follow_bbox()):
            self._toggle_follow()
        else:
            self._is_dragging = True
            self._drag_x = ev.x_root
            self._drag_y = ev.y_root

    def _on_drag(self, ev):
        if not self._is_dragging:
            return
        dx = ev.x_root - self._drag_x
        dy = ev.y_root - self._drag_y
        self.win.geometry(f'+{self.win.winfo_x() + dx}+{self.win.winfo_y() + dy}')
        self._drag_x = ev.x_root
        self._drag_y = ev.y_root

    def _on_release(self, ev):
        self._is_dragging = False

    # ── UDP sender (5 Hz background thread) ──────────────────────────────

    def _sender_loop(self):
        """Send control packet to board every 150 ms while any button is active."""
        while True:
            with self._lock:
                gid = (G_ORBIT_LEFT  if self._orbit_ccw else
                       G_ORBIT_RIGHT if self._orbit_cw  else 0)
                follow_cmd      = self._follow_cmd
                self._follow_cmd = 0   # consume one-shot

            pkt = CTRL_MAGIC + bytes([gid & 0xFF, follow_cmd & 0xFF])
            try:
                self._sock.sendto(pkt, (self._board_host, self._ctrl_port))
            except OSError:
                pass
            time.sleep(0.15)


# ── Main overlay window ───────────────────────────────────────────────────────

class ClickLockApp:
    STEP = 20

    def __init__(self, args):
        self.host         = args.host
        self.port         = args.port
        self.alpha        = args.alpha
        self.w            = args.width
        self.h            = args.height
        self.fullscreen   = args.fullscreen
        self.gesture_port = args.gesture_port

        self.locked_id = None
        self.last_cmd  = ''
        self.ctrl_port = args.ctrl_port

        # Shared gesture state dict — written by UDP thread, read by panel
        self._gest_lock  = threading.Lock()
        self._gest_state = {'gid': G_NONE, 'locked': 0, 'track': 0, 'ts': 0.0}

        self._build_conn()
        self._build_ui(args.panel_alpha)
        self._start_hb_thread()
        self._start_mav_recv_thread()
        self._start_gesture_receiver()

    # ── MAVLink ──────────────────────────────────────────────────────────

    def _build_conn(self):
        addr = f'udpout:{self.host}:{self.port}'
        self.conn = mavutil.mavlink_connection(
            addr, source_system=255, source_component=190, dialect='common')

    def _start_hb_thread(self):
        def _loop():
            while True:
                try:
                    self.conn.mav.heartbeat_send(
                        mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                except Exception:
                    pass
                time.sleep(1.0)
        threading.Thread(target=_loop, daemon=True).start()

    def _start_mav_recv_thread(self):
        """Receive CAMERA_TRACKING_IMAGE_STATUS from board to keep locked state in sync.

        Board sends this at ~5 Hz via bridge_node.py. tracking_status==ACTIVE means
        the selector has a locked target; IDLE means no lock.  We use this as the
        authoritative source; the optimistic local update in _on_left/_on_right
        handles the lag before the first board reply arrives.
        """
        def _loop():
            while True:
                try:
                    msg = self.conn.recv_msg()
                    if msg is None:
                        time.sleep(0.02)
                        continue
                    if msg.get_type() == 'CAMERA_TRACKING_IMAGE_STATUS':
                        # tracking_status 0 = IDLE, non-zero = ACTIVE
                        active = (msg.tracking_status != 0)
                        with self._gest_lock:
                            self._gest_state['locked'] = 1 if active else 0
                except Exception:
                    time.sleep(0.05)
        threading.Thread(target=_loop, daemon=True, name='mav-recv').start()

    def send_track_point(self, cx_norm, cy_norm):
        self.conn.mav.command_long_send(
            1, 100, mav.MAV_CMD_CAMERA_TRACK_POINT, 0,
            float(cx_norm), float(cy_norm), 0.0, 0, 0, 0, 0)
        self.last_cmd = f'LOCK ({cx_norm:.3f},{cy_norm:.3f})'
        self._refresh_label()

    def send_stop_tracking(self):
        self.conn.mav.command_long_send(
            1, 100, mav.MAV_CMD_CAMERA_STOP_TRACKING, 0,
            0, 0, 0, 0, 0, 0, 0)
        self.locked_id = None
        self.last_cmd  = 'STOP'
        self._refresh_label()

    # ── Gesture UDP receiver ──────────────────────────────────────────────

    def _start_gesture_receiver(self):
        def _loop():
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                s.bind(('', self.gesture_port))
                s.settimeout(1.0)
            except OSError as e:
                print(f'[gesture-rx] bind failed: {e}', flush=True)
                return
            print(f'[gesture-rx] listening on UDP :{self.gesture_port}', flush=True)
            while True:
                try:
                    data, _ = s.recvfrom(64)
                    if len(data) >= 10 and data[:4] == b'GEST':
                        gid, locked, track = struct.unpack('>HHH', data[4:10])
                        with self._gest_lock:
                            self._gest_state.update(
                                gid=gid, locked=locked,
                                track=track, ts=time.monotonic())
                except socket.timeout:
                    pass
                except Exception:
                    pass
        threading.Thread(target=_loop, daemon=True).start()

    # ── UI ───────────────────────────────────────────────────────────────

    def _build_ui(self, panel_alpha):
        self.root = tk.Tk()
        self.root.title('Click-Lock overlay')
        self.root.configure(bg='black')
        self.root.attributes('-alpha', self.alpha)
        if self.fullscreen:
            try:
                self.root.state('zoomed')
            except tk.TclError:
                self.root.attributes('-zoomed', True)
        else:
            self.root.geometry(f'{self.w}x{self.h}+100+100')

        self.canvas = tk.Canvas(self.root, bg='black',
                                highlightthickness=0, cursor='crosshair')
        self.canvas.pack(fill=tk.BOTH, expand=True)

        self._draw_guide()

        self.status_var = tk.StringVar(
            value='Ready — left-click LOCK | right-click UNLOCK')
        self.status_lbl = tk.Label(
            self.root, textvariable=self.status_var,
            fg='cyan', bg='black', font=('Courier', 10, 'bold'))
        self.status_lbl.place(relx=0.5, rely=0.99, anchor='s')

        # Floating gesture panel (separate window)
        self._panel = GesturePanel(
            self.root, self._gest_lock, self._gest_state,
            initial_alpha=panel_alpha)

        # Floating control panel (orbit / follow toggle buttons)
        self._ctrl_panel = ControlPanel(
            self.root, self._gest_lock, self._gest_state,
            self.host, self.ctrl_port)

        # Keep floating windows in sync with main window minimize/restore.
        def _on_unmap(e):
            if e.widget is self.root:
                self._panel.win.withdraw()
                self._ctrl_panel.win.withdraw()

        def _on_map(e):
            if e.widget is self.root:
                self._panel.win.deiconify()
                self._ctrl_panel.win.deiconify()

        self.root.bind('<Unmap>', _on_unmap)
        self.root.bind('<Map>',   _on_map)

        self.canvas.bind('<Button-1>',    self._on_left)
        self.canvas.bind('<Button-3>',    self._on_right)
        self.canvas.bind('<Button-2>',    self._drag_start)
        self.canvas.bind('<B2-Motion>',   self._drag_move)
        self.root.bind('<Configure>',     self._on_resize)
        self.canvas.bind('<MouseWheel>',  self._on_scroll)
        self.canvas.bind('<Button-4>',    self._on_scroll)
        self.canvas.bind('<Button-5>',    self._on_scroll)

        self._drag_x = 0
        self._drag_y = 0

    def _draw_guide(self):
        self.canvas.delete('guide')
        w = self.canvas.winfo_width()  or self.w
        h = self.canvas.winfo_height() or self.h
        for x in [w//3, 2*w//3]:
            self.canvas.create_line(x, 0, x, h, fill='#404040',
                                    dash=(4, 4), tags='guide')
        for y in [h//3, 2*h//3]:
            self.canvas.create_line(0, y, w, y, fill='#404040',
                                    dash=(4, 4), tags='guide')
        cx, cy = w//2, h//2
        self.canvas.create_line(cx-20, cy, cx+20, cy, fill='#606060', tags='guide')
        self.canvas.create_line(cx, cy-20, cx, cy+20, fill='#606060', tags='guide')

    def _refresh_label(self):
        self.status_var.set(self.last_cmd)

    # ── Event handlers ────────────────────────────────────────────────────

    def _on_left(self, ev):
        w = self.canvas.winfo_width()
        h = self.canvas.winfo_height()
        cx = ev.x / w
        cy = ev.y / h
        print(f'TRACK_POINT  x={cx:.4f} y={cy:.4f}', flush=True)
        self.send_track_point(cx, cy)
        # Optimistically mark locked immediately; MAVLink recv thread will confirm.
        with self._gest_lock:
            self._gest_state['locked'] = 1
        r = 10
        oid = self.canvas.create_oval(ev.x-r, ev.y-r, ev.x+r, ev.y+r,
                                      outline='cyan', width=2, tags='flash')
        self.root.after(400, lambda: self.canvas.delete(oid))

    def _on_right(self, ev):
        print('STOP_TRACKING', flush=True)
        self.send_stop_tracking()
        with self._gest_lock:
            self._gest_state['locked'] = 0

    def _drag_start(self, ev):
        self._drag_x = ev.x_root
        self._drag_y = ev.y_root

    def _drag_move(self, ev):
        dx = ev.x_root - self._drag_x
        dy = ev.y_root - self._drag_y
        self.root.geometry(
            f'+{self.root.winfo_x()+dx}+{self.root.winfo_y()+dy}')
        self._drag_x = ev.x_root
        self._drag_y = ev.y_root

    def _on_resize(self, ev):
        self._draw_guide()

    def _on_scroll(self, ev):
        delta = getattr(ev, 'delta', 0) or (120 if ev.num == 4 else -120)
        step  = self.STEP if delta > 0 else -self.STEP
        w = max(160, self.root.winfo_width()  + step)
        h = max(120, self.root.winfo_height() + step * self.h // self.w)
        self.root.geometry(f'{w}x{h}')

    def run(self):
        self.root.mainloop()


def main():
    args = parse_args()
    print(f'Overlay:  {args.host}:{args.port}  {args.width}x{args.height}'
          f'  alpha={args.alpha}')
    print(f'Panel:    alpha={args.panel_alpha}  gesture-port={args.gesture_port}')
    print(f'Control:  ctrl-port={args.ctrl_port}  (orbit/follow → board:{args.ctrl_port})')
    print('Drag the transparent overlay over QGC video pane.')
    print('Drag the gesture / control panels anywhere on screen.')
    print('  Left-click       = LOCK person at cursor')
    print('  Right-click      = STOP tracking')
    print('  Scroll           = resize overlay window')
    print('  ↺ / ↻ buttons    = orbit CCW / CW (needs locked target)')
    print('  ▶ FOLLOW button  = toggle px4_follower enable')
    ClickLockApp(args).run()


if __name__ == '__main__':
    main()
