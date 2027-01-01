#!/bin/bash
# Vòng lặp debug: forge ELF từ Debug/*.bin -> scp /lib/firmware -> stop+start CR8 qua remoteproc.
# KHÔNG reboot CA55. Dùng sau khi rebuild firmware CR8 (compile.sh).
#
#   ./reload.sh [BOARD_IP]      (mặc định 192.168.0.140)
#
# Lần đầu phải: ./build.sh + cài DTB debug + insmod (xem README). reload.sh chỉ lo nạp lại fw.
set -euo pipefail

HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
BOARD="${1:-192.168.0.140}"
RP="/sys/class/remoteproc/remoteproc1"
ELF="$HERE/rzv2h_px4_freertos_rproc.elf"
SSH=(ssh -o ConnectTimeout=8 -o BatchMode=yes "root@$BOARD")

echo ">> forge ELF từ Debug/*.bin"
"$HERE/mk_rproc_elf.sh" >/dev/null
ls -la "$ELF"

echo ">> kiểm tra remoteproc1 = cr8_0"
name="$("${SSH[@]}" "cat $RP/name 2>/dev/null" || true)"
[ "$name" = "cr8_0" ] || { echo "ERROR: $RP không phải cr8_0 (driver chưa insmod? chưa boot DTB debug?)"; exit 1; }

echo ">> scp ELF -> /lib/firmware"
scp -o ConnectTimeout=8 -o BatchMode=yes "$ELF" "root@$BOARD:/lib/firmware/" >/dev/null

# QUAN TRỌNG — thứ tự để KHÔNG làm treo CA55:
#  1) STOP agent trước (nhả OpenAMP transport) — nếu reload CR8 khi agent đang chạy, CR8
#     reset vring/transport dưới chân agent -> uxrce retry storm -> MHU IRQ storm -> CA55 treo.
#  2) reload CR8 (stop/start remoteproc).
#  3) START agent lại -> kết nối sạch với CR8 mới (B2 reset_epoch handshake).
echo ">> stop agent + reload CR8 + start agent (no CA55 reboot)"
"${SSH[@]}" "
  systemctl stop custom_xrce_agent.service 2>/dev/null
  echo rzv2h_px4_freertos_rproc.elf > $RP/firmware
  [ \"\$(cat $RP/state)\" = running ] && echo stop > $RP/state
  echo start > $RP/state
  echo cr8_state=\$(cat $RP/state)
"
echo ">> chờ CR8 init rồi start agent"
"${SSH[@]}" "sleep 8; systemctl start custom_xrce_agent.service; sleep 2; systemctl is-active custom_xrce_agent.service"
"${SSH[@]}" "dmesg | grep -iE 'remoteproc1|cr8' | tail -4"
echo ">> xong. Kiểm DDS: ros2 topic list | grep fmu   |   UART: stty -F /dev/ttyUSB0 115200 raw -echo; cat /dev/ttyUSB0"
