Status: DEMO — not supported for operations until DE-Pilot is finished.

# droneengage_visual_tracker — de_tracker

`de_tracker` is the DroneEngage visual object tracker. It reads video
from a `de_capture` frame-bus channel (or a camera device in a
development setup), tracks a selected object and publishes tracking
messages on the `de_comm` message bus. It can write an overlay image to
an output video device for the next module.

See `AGENTS.md` and `wiki/` for the full module walkthrough.
