- systemctl
```bash
● custom_xrce_agent.service - Custom XRCE-DDS Agent (OpenAMP/RPMsg bridge CR8 <-> ROS2)
     Loaded: loaded (/etc/systemd/system/custom_xrce_agent.service; enabled; preset: enabled)
    Drop-In: /etc/systemd/system/custom_xrce_agent.service.d
             └─agent-libs.conf, cpu-affinity.conf, fastdds-lo.conf, fastdds-version.conf
     Active: active (running) since Tue 2026-11-03 18:54:20 UTC; 32min ago
   Main PID: 325 (CustomXRCEAgent)
      Tasks: 18 (limit: 16776)
     Memory: 48.9M (peak: 49.1M)
        CPU: 6min 6.421s
     CGroup: /system.slice/custom_xrce_agent.service
             └─325 /usr/bin/CustomXRCEAgent -c 2 -v 1 --qgc-ip 192.168.0.100 --ai-camera /dev/video0 --ai-model /home/root/ai_models/yolov8n

Nov 03 18:54:29 ubuntu CustomXRCEAgent[325]: [CR8_0 ] register sig:2 succeeded.
Nov 03 18:54:29 ubuntu CustomXRCEAgent[325]: [CR8_0 ] register sig:15 succeeded.
Nov 03 18:54:29 ubuntu CustomXRCEAgent[325]: [CR8_0 ] register sig:11 succeeded.
Nov 03 18:54:29 ubuntu CustomXRCEAgent[325]: [CR8_1 ] UXRCE: Waiting for service 'rpmsg-service-1' to be advertised on shared vdev...
Nov 03 18:54:29 ubuntu CustomXRCEAgent[325]: [YoloDetector] Initialising DRP-AI Runtime...
Nov 03 18:54:29 ubuntu CustomXRCEAgent[325]: [YoloDetector] DRP-AI memory start: 0x240000000
Nov 03 18:54:29 ubuntu CustomXRCEAgent[325]: [YoloDetector] Loading PreRuntime from: /home/root/ai_models/yolov8n/preprocess
Nov 03 18:54:29 ubuntu CustomXRCEAgent[325]: [ERROR] Directory /home/root/ai_models/yolov8n/preprocess not found.
Nov 03 18:54:29 ubuntu CustomXRCEAgent[325]: [ERROR] Failed to load PreRuntime from /home/root/ai_models/yolov8n/preprocess
Nov 03 18:54:29 ubuntu CustomXRCEAgent[325]: [AI ERR] DRP-AI model failed to load — streaming without AI

```
		*** Error is YoloV8 missing preprocessing ***
- journalctl