# X02 locomotion model provenance

`X02LocomotionPolicy.onnx` is copied from
`../unity-nav2/Assets/x02stair/gewuomni.onnx` at unity-nav2 commit `2271e29`.
Its SHA-256 is `3536c9d0c46fe42c2f508d1b82978859f355b6101370d0033bd4a0e02f7c540e`.

The model expects the observation and 12-action layout implemented by
`X02LocomotionAgent` (formerly `X02newAgent`). Keep its action scale, articulation drive gains, and inference
upright assist aligned with `X02omniAgent` in that source project.
