# Unity physical geometry snapshots

These descriptions and exports record Unity's robot and target collision geometry.
They are installed as optional resources under `share/x2_grasp/urdf/simulation`.
The delivery runtime does not load them or run collision prediction.

The SDK IK solver continues to use `../x2_ultra_plus_omnipicker_omnipicker.urdf`.
Its implementation, parameters and original 105-file baseline remain unchanged.
`SIMULATION_SOURCE_SHA256.json` in the workspace verifies these additional resources
separately from `ROBOT_SOURCE_SHA256.json`.

`full_body.urdf.xacro` includes `x02.urdf.xacro`, which includes
`measured_grippers.urdf.xacro`; keep this relative include chain together.
`unity_robot_geometry.json`, `physical_convex_meshes.json` and the measured collision
elements share the same bounds SHA256. The other JSON/SRDF files retain the captured
model calibration and semantic descriptions.

The Unity exporters and `unity/Tools/Geometry` maintain these snapshots. Their tests
verify export provenance and preserve joints when updating bounds. Updating snapshots
requires explicitly refreshing the simulation manifest after inspecting the changes.
It does not change Unity's live physics or require a MoveIt service.
