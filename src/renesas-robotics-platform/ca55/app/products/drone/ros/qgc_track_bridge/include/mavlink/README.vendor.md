# Vendored: MAVLink C library (c_library_v2)

This directory contains auto-generated MAVLink v2 C headers vendored
verbatim from the official `mavlink/c_library_v2` repository. The
RZ/V2H cross-build sysroot does not ship a MAVLink C library, so the
qgc_track_bridge C++ port consumes the headers directly at build time.

| Field        | Value                                                                      |
|--------------|----------------------------------------------------------------------------|
| Upstream     | https://github.com/mavlink/c_library_v2                                    |
| Branch       | master                                                                     |
| Revision     | `1c7b03ff273eaa46710f18c2f9f5393eee9c6c61`                                 |
| Vendored at  | 2026-05-21                                                                 |
| Subtrees     | `common/`, `minimal/`, `standard/`, plus top-level helpers (`checksum.h`, `mavlink_conversions.h`, `mavlink_get_info.h`, `mavlink_helpers.h`, `mavlink_sha256.h`, `mavlink_types.h`, `protocol.h`) |
| License      | MIT — see "License" below                                                  |
| Generator    | Auto-generated from MAVLink message XML at https://github.com/mavlink/mavlink (commit `635c15f4e4e2267998585907862e3aa1015981da` per the upstream README) |
| Modifications| None — headers are byte-for-byte from upstream.                            |

## Why these subtrees only

`common/` is the dialect QGroundControl uses for the camera tracking
messages this bridge implements (`COMMAND_LONG`, `COMMAND_INT`,
`CAMERA_INFORMATION`, `VIDEO_STREAM_INFORMATION`,
`CAMERA_TRACKING_IMAGE_STATUS`, `COMMAND_ACK`). `minimal/` is required
because `common/common.h` `#include`s `../minimal/minimal.h`, and
`standard/` is required because `common/common.h` also `#include`s
`../standard/standard.h`. Top-level helpers are the protocol layer
(checksum, frame encode/decode, types) that every dialect depends on.

Other dialects (ardupilotmega, ASLUAV, etc.) are intentionally NOT
vendored — they bloat the repo and we don't use them.

## How to refresh

```bash
# 1. Clone the latest c_library_v2.
git clone --depth=1 https://github.com/mavlink/c_library_v2 /tmp/c_library_v2

# 2. Replace the vendored subtrees.
cd ca55_stack/ros2_ws/src/qgc_track_bridge/include/mavlink
rm -rf common minimal standard *.h
cp -r /tmp/c_library_v2/common ./
cp -r /tmp/c_library_v2/minimal ./
cp -r /tmp/c_library_v2/standard ./
cp /tmp/c_library_v2/{checksum,mavlink_conversions,mavlink_get_info,mavlink_helpers,mavlink_sha256,mavlink_types,protocol}.h ./

# 3. Update Revision / Vendored-at fields above to the new SHA / date.
# 4. Cross-build (run_renesas_build.sh qgc_track_bridge) and address any
#    new pack/unpack signature drift (e.g. extra fields like
#    camera_device_id were added in a recent dialect refresh).
```

## License

The `c_library_v2` repository does not ship its own LICENSE file (it is
auto-generated); the license is taken from the upstream MAVLink XML
project at https://github.com/mavlink/mavlink/blob/master/COPYING which
is MIT. The full text is reproduced here for in-tree audit convenience:

```
The MIT License (MIT)

Copyright (c) 2009-2015 Lorenz Meier, MAVLink Development Team

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.
```
