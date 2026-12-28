
```bash
set -a
source /etc/default/custom_xrce_agent
set +a
bash -x /usr/bin/xrce-agent-start
```
```bash
● custom_xrce_agent.service - Custom XRCE-DDS Agent (OpenAMP/RPMsg bridge CR8 <-> ROS2)

     Loaded: loaded (/etc/systemd/system/custom_xrce_agent.service; disabled; preset: enabled)

    Drop-In: /etc/systemd/system/custom_xrce_agent.service.d

             └─agent-libs.conf, cpu-affinity.conf, fastdds-lo.conf, fastdds-version.conf

     Active: activating (auto-restart) (Result: exit-code) since Tue 2026-11-03 21:58:34 UTC; 113ms ago

    Process: 5596 ExecStart=/usr/bin/xrce-agent-start (code=exited, status=1/FAILURE)

   Main PID: 5596 (code=exited, status=1/FAILURE)

        CPU: 128ms

root@ubuntu:~# set -a

source /etc/default/custom_xrce_agent

set +a

bash -x /usr/bin/xrce-agent-start

+ set -euo pipefail

+ CANDIDATES=192.168.1.10

+ TIMEOUT=2

+ RETRY_TIMEOUT_S=30

+ RETRY_INTERVAL_S=5

+ PROBE_ENABLED=0

+ VERBOSITY=1

+ COMM_CORE=2

+ live_csv=

+ [[ 0 == \1 ]]

+ [[ -n 192.168.1.10 ]]

++ echo 192.168.1.10

++ tr -d '[:space:]'

++ awk -F, '{ for (i=1;i<=NF;i++) if (!seen[$i]++) printf "%s%s", (out++?",":""), $i }'

+ live_csv=192.168.1.10

+ log 'probe disabled — streaming to all candidates: 192.168.1.10'

+ echo '[xrce-agent-start] probe disabled — streaming to all candidates: 192.168.1.10'

[xrce-agent-start] probe disabled — streaming to all candidates: 192.168.1.10

+ QGC_WIFI_WAIT_S=0

+ _wifi_gw=

+ ip link show wlu1

++ ip route show dev wlu1 default

++ awk 'NR==1{print $3}'

+ _wifi_gw=
```