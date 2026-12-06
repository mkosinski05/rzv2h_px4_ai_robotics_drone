# Green and Magenta Bands in the H.264 Stream

## Summary

The XRCE agent's H.264 stream showed green and magenta vertical bands. The
artifact was also present in a saved MP4 captured from the RTP stream, so it
was not limited to the host's live GStreamer display.

The camera was not the likely cause:

- A direct V4L2 MJPEG capture decoded with GStreamer's `jpegdec` looked normal.
- A known-good 640x480 BGR test frame (`921600` bytes) looked normal when
  decoded directly.
- The agent logged `TEST IMAGE active: /tmp/test.bgr — live camera bypassed`,
  but its H.264 stream still showed the bands.

An isolated test, with `custom_xrce_agent.service` stopped, reproduced the
bands by passing the known-good BGR frame through
`videoconvert ! video/x-raw,format=I420 ! omxh264enc`. Encoding the same
`videoconvert` I420 output to JPEG instead looked normal. This points to the
Renesas OMX H.264 encoding path (or its handling of I420 input) as the likely
source. It does not by itself identify the specific OMX defect or establish a
permanent fix.

The visual symptom disappears when `custom_xrce_agent.service` is stopped
because that also stops its H.264 stream. The standalone reproduction below
isolates the encoder path without opening the camera or running the agent.

```bash  
# FAILS with megenta and green hue  
gst-launch-1.0 v4l2src device=/dev/video0 \
  ! image/jpeg,width=640,height=480,framerate=30/1 \
  ! jpegdec \
  ! videoconvert \
  ! video/x-raw,format=I420 \
  ! queue max-size-buffers=2 max-size-time=0 max-size-bytes=0 leaky=2 \
  ! omxh264enc target-bitrate=2000000 control-rate=variable b-frames=0 periodicity-idr=3 \
  ! h264parse config-interval=-1 \
  ! tee name=enc_t \
  enc_t. ! queue max-size-buffers=64 max-size-time=0 max-size-bytes=0 leaky=0 \
    ! valve name=rec_valve drop=true \
    ! splitmuxsink name=rec_sink \
        location="/ros2-data/recordings/20261203-183716/seg-%05d.mp4" \
        max-size-time=60000000000 max-files=60 async-finalize=true \
  enc_t. ! queue max-size-buffers=2 max-size-time=0 max-size-bytes=0 leaky=2 \
    ! rtph264pay config-interval=-1 pt=96 perfect-rtptime=false \
    ! multiudpsink clients=192.168.1.10:5600 sync=false async=false
    
# Works
gst-launch-1.0 v4l2src device=/dev/video0 \
  ! image/jpeg,width=640,height=480,framerate=30/1 \
  ! jpegdec \
  ! videoconvert \
  ! video/x-raw,format=I420 \
  ! queue max-size-buffers=2 max-size-time=0 max-size-bytes=0 leaky=2 \
  ! x264enc bitrate=2000 speed-preset=ultrafast tune=zerolatency \
      bframes=0 key-int-max=3 \
  ! h264parse config-interval=-1 \
  ! tee name=enc_t \
  enc_t. ! queue max-size-buffers=64 max-size-time=0 max-size-bytes=0 leaky=0 \
    ! valve name=rec_valve drop=true \
    ! splitmuxsink name=rec_sink \
        location="/ros2-data/recordings/20261203-183716/seg-%05d.mp4" \
        max-size-time=60000000000 max-files=60 async-finalize=true \
  enc_t. ! queue max-size-buffers=2 max-size-time=0 max-size-bytes=0 leaky=2 \
    ! rtph264pay config-interval=-1 pt=96 perfect-rtptime=false \
    ! multiudpsink clients=192.168.1.10:5600 sync=false async=false
```
## Reproduce the artifact

Run this on the RZ/V2H board. It expects `/tmp/test.bgr` to contain one clean,
packed 640x480 BGR frame (exactly 921600 bytes). Stop the agent first so the
OMX encoder is not in use. The shell trap starts the agent again when the test
finishes, including if the pipeline fails:

```bash
test "$(stat -c %s /tmp/test.bgr)" -eq 921600 || {
  echo "Expected /tmp/test.bgr to be exactly 921600 bytes" >&2
  exit 1
}

set -e
trap 'systemctl start custom_xrce_agent.service' EXIT
systemctl stop custom_xrce_agent.service

gst-launch-1.0 -e -v \
  filesrc location=/tmp/test.bgr blocksize=921600 \
  ! rawvideoparse format=bgr width=640 height=480 framerate=30/1 \
  ! videoconvert \
  ! video/x-raw,format=I420 \
  ! omxh264enc target-bitrate=2000000 control-rate=variable \
      b-frames=0 periodicity-idr=1 \
  ! h264parse config-interval=-1 \
  ! mp4mux \
  ! filesink location=/tmp/omx-bgr-isolation.mp4
```

The raw file contains a single frame, so the resulting MP4 is about one frame
long. Extract that frame to inspect the encoded output:

```bash
ffmpeg -v error -i /tmp/omx-bgr-isolation.mp4 \
  -frames:v 1 -y /tmp/omx-bgr-isolation.png
```

The test reproduced the bands in `/tmp/omx-bgr-isolation.png`. The verbose
caps showed BGR at the input to `videoconvert`, I420 at the OMX encoder input,
and H.264 at its output.

## Conversion-only comparison

To check whether the GStreamer BGR-to-I420 conversion alone introduces the
visible artifact, encode its output to JPEG instead of OMX H.264. Run while
the agent is stopped:

```bash
gst-launch-1.0 -e \
  filesrc location=/tmp/test.bgr blocksize=921600 \
  ! rawvideoparse format=bgr width=640 height=480 framerate=30/1 \
  ! videoconvert \
  ! video/x-raw,format=I420 \
  ! jpegenc quality=95 \
  ! filesink location=/tmp/gst-i420-jpeg-isolation.jpg
```

This JPEG looked normal in the test. Together with the OMX result, that
narrows the issue to the OMX H.264 path more than to `videoconvert`, although
it is not a formal pixel-by-pixel comparison.

## Operational notes

- The agent normally owns `/dev/video0` and uses `omxh264enc`. Stop
  `custom_xrce_agent.service` before running an independent encoder test.
- Confirm the service is back afterward with:

  ```bash
  systemctl is-active custom_xrce_agent.service
  ```

- The static image override is `RZV_TEST_IMAGE` in
  `/etc/default/custom_xrce_agent`. Remove the override after diagnosis if
  normal camera streaming is desired.
- The regular RTP receiver setup is documented in
  [GSTREAMER_VIDEO_RECEIVER.md](./GSTREAMER_VIDEO_RECEIVER.md).
