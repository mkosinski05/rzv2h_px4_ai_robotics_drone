#!/bin/sh
# install_wlu1_recovery.sh — install the RTL8822BU (wlu1) WiFi self-heal stack
# on an RZ/V2H CA55 board. Run ON the board (as root), or pipe over SSH.
#
# WHY: the USB WiFi dongle (RTL8822BU, rtw_8822bu) intermittently wedges its
# firmware ("failed to get tx report from firmware"), which escalates to a USB
# disconnect. wpa_supplicant re-associates, but the interface is renamed and
# the static IPv4 is lost — SSH and the QGC video stream drop until a manual
# re-plug. This installs three cooperating layers so recovery is unattended:
#
#   1. power_save OFF  — folded into wlu1-static.service's ExecStart (and
#      applied immediately here). Rules out PS-poll firmware stalls.
#   2. udev re-IP      — 99-wlu1-recover.rules re-runs wlu1-static.service
#      every time the wlu1 interface (re)appears, so a re-enumerated dongle
#      gets its static IP + route + power_save back with no operator action.
#   3. watchdog        — wlu1-watchdog.timer (every 30s) pings the gateway;
#      two consecutive misses force a USB re-enumeration, which triggers
#      layer 2. This recovers a hard firmware hang that never self-clears.
#
# NOTE: layer 2 assumes a wlu1-static.service already exists on the board
#   (it owns the static IP). This script does NOT create it — it only adds
#   the power_save-off line if missing. Board bring-up owns wlu1-static.
#
# Parameterise for a new board via env vars:
#   IFACE (default wlu1)  GW (default 192.168.0.1)
# Usage:
#   scp board/ca55/install_wlu1_recovery.sh root@<board>:/tmp/
#   ssh root@<board> "GW=192.168.0.1 sh /tmp/install_wlu1_recovery.sh"
set -e

IFACE="${IFACE:-wlu1}"
GW="${GW:-192.168.0.1}"
STATIC_SVC="/etc/systemd/system/${IFACE}-static.service"

echo "[wlu1-recovery] iface=${IFACE} gateway=${GW}"

# ── Layer 1: power_save off now (best-effort; persists via layer 2 on re-IP) ──
iw dev "${IFACE}" set power_save off 2>/dev/null || true

# Fold power_save-off into the static-IP unit so it survives re-association.
if [ -f "${STATIC_SVC}" ] && ! grep -q "power_save off" "${STATIC_SVC}"; then
    sed -i "s|ip route replace default via ${GW} dev ${IFACE};|&   iw dev ${IFACE} set power_save off 2>/dev/null;|" "${STATIC_SVC}"
    echo "[wlu1-recovery] added power_save-off to ${STATIC_SVC}"
fi

# ── Layer 2: udev rule — re-run static-IP unit whenever the iface reappears ──
cat > "/etc/udev/rules.d/99-${IFACE}-recover.rules" <<RULE
# RTL8822BU firmware hangs ("failed to get tx report") escalate to a USB
# disconnect + re-enumeration. wpa_supplicant re-associates on its own, but
# the static IPv4 from ${IFACE}-static.service is lost with the old interface.
# Re-run the unit every time ${IFACE} (re)appears so SSH/QGC recover unattended.
ACTION=="add|move", SUBSYSTEM=="net", ENV{INTERFACE}=="${IFACE}", RUN+="/bin/systemctl --no-block restart ${IFACE}-static.service"
RULE

# ── Layer 3: watchdog script + timer ─────────────────────────────────────────
cat > "/usr/local/bin/${IFACE}-watchdog.sh" <<WD
#!/bin/sh
# Self-heal a wedged RTL8822BU ("failed to get tx report" firmware hang).
# If the gateway is unreachable twice in a row, force a USB re-enumeration;
# the 99-${IFACE}-recover.rules udev rule + ${IFACE}-static.service then restore
# association, static IP and power_save=off without operator action.
GW=${GW}
ping -c1 -W2 "\$GW" >/dev/null 2>&1 && exit 0
sleep 5
ping -c1 -W2 "\$GW" >/dev/null 2>&1 && exit 0
usbdev=\$(readlink -f /sys/class/net/${IFACE}/device 2>/dev/null | sed 's|/[^/]*\$||')
[ -w "\$usbdev/authorized" ] || exit 0
echo "${IFACE}-watchdog: link dead, re-enumerating \$usbdev" > /dev/kmsg
echo 0 > "\$usbdev/authorized"; sleep 2; echo 1 > "\$usbdev/authorized"
WD
chmod +x "/usr/local/bin/${IFACE}-watchdog.sh"

cat > "/etc/systemd/system/${IFACE}-watchdog.service" <<SVC
[Unit]
Description=Recover wedged RTL8822BU WiFi (re-enumerate USB on link loss)
[Service]
Type=oneshot
ExecStart=/usr/local/bin/${IFACE}-watchdog.sh
SVC

cat > "/etc/systemd/system/${IFACE}-watchdog.timer" <<TMR
[Unit]
Description=Run ${IFACE}-watchdog every 30s
[Timer]
OnBootSec=90
OnUnitActiveSec=30
[Install]
WantedBy=timers.target
TMR

udevadm control --reload
systemctl daemon-reload
systemctl enable --now "${IFACE}-watchdog.timer"

echo "[wlu1-recovery] installed. Verify:"
echo "  systemctl list-timers ${IFACE}-watchdog.timer"
echo "  iw dev ${IFACE} get power_save   # -> off"
