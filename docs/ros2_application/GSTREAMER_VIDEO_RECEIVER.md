# Receive the Drone Video Stream with GStreamer

Use this guide to view the XRCE agent's live RTP/UDP video on a host PC without
QGroundControl. The receiver only displays video; it does not send control
commands or arm the aircraft.

## Stream details

The agent captures and processes camera frames, then internally runs a
GStreamer pipeline that sends RTP over UDP to the configured host:

- Host destination: `QGC_IP_CANDIDATES` in `/etc/default/custom_xrce_agent`
  (or the legacy `QGC_IP`, when candidates are not set)
- Destination UDP port: `5600` by default
- Payload type: `96`
- Codec: selected by `QGC_CODEC` (`h264` or `h265`)

This is the agent's existing stream, not the standalone camera pipeline in
[`qgc_stream.sh`](../board/ca55/tools/qgc_stream.sh). Do not start the
standalone script while the agent is already using the camera unless you
intentionally want a second independent camera/encoder pipeline.

## 1. Configure the board destination

Find the host PC's IP address on the same network as the RZ/V2H board. Set
that address in the board's `/etc/default/custom_xrce_agent`, for example:

```ini
QGC_IP_CANDIDATES=192.168.1.10
QGC_CODEC=h264
QGC_BITRATE=2000000
```

Replace `192.168.0.100` with the host's reachable address. If
`QGC_IP_CANDIDATES` is defined, `QGC_IP` is ignored. Restart the service
after changing the environment:

```bash
systemctl restart custom_xrce_agent.service
journalctl -u custom_xrce_agent.service -b --no-pager |
  grep -E 'QGC H\.|GST-H264.*Pipeline:'
```

Check the logged pipeline to confirm the codec, payload and target. H.264
uses `rtph264pay` and H.265 uses `rtph265pay`; both normally target UDP
port `5600`.

## 2. Install/check GStreamer on the host

On Debian/Ubuntu, install GStreamer tools, RTP plugins and a decoder:

```bash
sudo apt update
sudo apt install gstreamer1.0-tools gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad gstreamer1.0-libav
```

Check that the needed elements are available:

```bash
gst-inspect-1.0 udpsrc
gst-inspect-1.0 rtph264depay
gst-inspect-1.0 h264parse
gst-inspect-1.0 avdec_h264

gst-inspect-1.0 rtph265depay
gst-inspect-1.0 h265parse
gst-inspect-1.0 avdec_h265
```

Not every distribution packages the H.265 decoder as `avdec_h265`. If an
element is missing, install a GStreamer plugin package that provides it, or
replace the decoder with one supported by that host.

## 3. Start the receiver

Run the matching pipeline on the host **before** or while the agent is
streaming. The receiver listens on all host interfaces at UDP port `5600`.

### H.264

Use this when the board's pipeline log contains `rtph264pay`:

```bash
gst-launch-1.0 -v \
  udpsrc port=5600 \
    caps="application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96" \
  ! rtph264depay ! h264parse ! avdec_h264 \
  ! videoconvert ! autovideosink sync=false
```

### H.265 / HEVC

Use this when the board's pipeline log contains `rtph265pay`:

```bash
gst-launch-1.0 -v \
  udpsrc port=5600 \
    caps="application/x-rtp,media=video,clock-rate=90000,encoding-name=H265,payload=96" \
  ! rtph265depay ! h265parse ! avdec_h265 \
  ! videoconvert ! autovideosink sync=false
```

Stop the receiver with `Ctrl-C`.

## 4. Verify network and stream

On the board, confirm its destination and the selected pipeline:

```bash
grep -E '^(QGC_IP_CANDIDATES|QGC_IP|QGC_CODEC|QGC_BITRATE)=' \
  /etc/default/custom_xrce_agent

journalctl -u custom_xrce_agent.service --since "2 minutes ago" --no-pager |
  grep -E 'GST-H264.*Pipeline:|QGC H\\.'
```

On the host, ensure inbound UDP port `5600` is allowed by its firewall. For
Ubuntu with UFW:

```bash
sudo ufw allow 5600/udp
```

If packets are arriving but no video appears, check that the receiver codec
matches the board pipeline, and that the required depayloader/parser/decoder
elements are installed. GStreamer `-v` output should show RTP caps negotiation
and then decoded video frames.

## Notes

- The agent applies settings from `/etc/default/custom_xrce_agent` at service
  startup; restart it after changing the destination or codec.
- The receiver does not configure the drone's camera or start its stream.
  `custom_xrce_agent.service` must be running and its AI camera/stream enabled.
- The sample caps assume the agent's RTP payload type `96` and clock rate
  `90000`. If the logged pipeline changes these, update the receiver caps to
  match.
- Video streaming and the agent's AI inference share the camera frames.
  Receiving the stream does not require setting the agent's demo mode.

## Source

The agent builds the pipeline in
[`gst_h264_streamer.cpp`](../src/renesas-robotics-platform/ca55/agent/ai/gst_h264_streamer.cpp).
The standalone board camera-stream helper is
[`qgc_stream.sh`](../board/ca55/tools/qgc_stream.sh), and the broader
network/board setup is documented in
[`QGC_VIDEO_STREAMING_SETUP.md`](./QGC_VIDEO_STREAMING_SETUP.md).

## Target Agent  Gstreamer

The agent builds and runs the GStreamer pipeline internally; it isn’t launched as a separate `gst-launch-1.0` command. Camera frames enter through `appsrc`, then the agent encodes and sends them to QGC.

Your earlier agent log showed this **H.264** pipeline (with the then-configured QGC destination and recording branch):

```text
appsrc name=src format=time is-live=true block=false do-timestamp=true
! video/x-raw,format=BGR,width=640,height=480,framerate=30/1
! videoconvert
! video/x-raw,format=I420
! queue max-size-buffers=2 max-size-time=0 max-size-bytes=0 leaky=2
! omxh264enc target-bitrate=2000000 control-rate=variable b-frames=0 periodicity-idr=3
! h264parse config-interval=-1
! tee name=enc_t
  enc_t. ! queue max-size-buffers=64 max-size-time=0 max-size-bytes=0 leaky=0
         ! valve name=rec_valve drop=true
         ! splitmuxsink name=rec_sink location="/ros2-data/recordings/<run>/seg-%05d.mp4"
           max-size-time=60000000000 max-files=60 async-finalize=true
  enc_t. ! queue max-size-buffers=2 max-size-time=0 max-size-bytes=0 leaky=2
! rtph264pay config-interval=-1 pt=96 perfect-rtptime=false
! multiudpsink clients=<QGC-IP>:5600 sync=false async=false
```

The exact codec, destination, bitrate, and recording path can vary with the board’s current configuration. Check what it is running now with:

```bash
journalctl -u custom_xrce_agent.service -b --no-pager |
  grep 'GST-H264.*Pipeline:'
```

The pipeline is assembled in `gst_h264_streamer.cpp`.