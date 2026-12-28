# IHU 3.0 CarPlay map port — development only

Goal: the iPhone's own secondary CarPlay navigation picture (Apple Maps, Google Maps or any iOS app that supplies the cluster picture), on the 12.3-inch Volvo Sensus instrument display. This is not a map reconstruction and not an Android Auto receiver.

## What exists here

- This separate GPLv3 fork is based on [klusekP/SensusCarPlay-Source](https://github.com/klusekP/SensusCarPlay-Source), whose receiver negotiates two CarPlay screens with the iPhone. The upstream author reports Apple Maps and Google Maps working on IHU 3.2. Other IHU versions are untested by that project.
- Upstream `src/receiver.cpp` already routes the negotiated map through `session::flow` and `mapPeek/mapPop/mapWant`. Its `src/decoder.h` opens the 3.2 OpenMAX decoder; that library is absent on 3.0 according to [Android Auto+ hardware notes](https://github.com/aaayd/SensusAndroidAutoPlus/blob/main/docs/DETAILS.md).
- Android Auto+ reports an actual live map on a 2018 IHU 3.0. Its native FFmpeg decoder exposes planar YUV420 through `src/clusterdec.c` and `src/cluster.h`. This proves a useful 3.0-specific software path, not CarPlay compatibility.
- `map_bridge.h` accepts a separately routed CarPlay Annex B map stream, uses a decoder callback, validates 640x480, owns an NV12 output buffer and rejects unsupported frames. Its host CI exercises queue and buffer behavior using a mock backend.
- `cluster_backend.cpp` is the integration binding for the real Android Auto+ software decoder. Native compilation/linking against that source and ARM runtime validation remain outstanding.

## Release blockers

1. Pin and link the GPLv3 Android Auto+ software decoder and its FFmpeg/CE dependencies; verify actual encoded secondary frames from the CarPlay receiver rather than assume a stream ID.
2. Port the centre decoder and receiver's hardware-specific APIs to IHU 3.0. The fork's existing production targets remain IHU 3.2.
3. Run the independent map receiver and decoder off-car. Validate the output descriptor on the specific IHU and a bench DIM; do not assume 3.2 graphics registers, buffer geometry, or SDK interfaces match.
4. Verify restoration on disconnect, stop, timeout and process failure, native mandatory instrument warnings, and priority of camera and other vehicle displays before any vehicle package is offered.

No new vehicle package or Homebrew catalog update accompanies this branch. Neither it nor upstream 3.2 builds should be installed on a 3.0 as a way of testing this port. The host test does not qualify an IHU or DIM.
