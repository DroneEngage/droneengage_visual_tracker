# AGENTS.md — droneengage_tracking

DroneEngage object tracker (`de_tracker`). Reads video from an input
device (physical or `v4l2loopback` virtual), tracks objects, writes the
result to its `output_video_device_name` virtual device for the next
module. C++17, OpenCV, ONNX.

## Quickstart

    ./build.sh                 # DEBUG -> bin/de_tracker
    make -C test test          # lock-on rules + capability advert tests

## Index — `.agents/wiki/`

| File | What it covers |
|---|---|
| [`agents_overview.md`](.agents/wiki/agents_overview.md) | build/CMake options, lock-on semantics, config files, source layout & docs |

See `../AGENTS.md` for the virtual video device pipeline contract and
`de_common` vendoring.
