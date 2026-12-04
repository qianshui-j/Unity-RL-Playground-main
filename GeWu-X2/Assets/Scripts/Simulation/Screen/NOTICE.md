# Expression implementation provenance

The fitted head display and antialiased oval/curve/heart/stroke drawing are adapted
from the user-specified Unity-Agent-Playground project, under its root Apache-2.0 license:

- `unity-agent-playground/Assets/X02Competition/Robot/Skills/EmotionController.cs`
  SHA256 `A17130F79CA3D214E61F9C7ED9F754E24122945B06D92635A4D4CAECCD3BC0ED`
- `unity-agent-playground/Assets/X02Competition/Robot/Skills/EmotionScreenSurface.cs`
  SHA256 `8E7BDBC5AAC83C79DD87DC69FE46AB3CD281B8FC12C6BD5CC33B7909D8FC1FBD`

Changes in this project: separate raster, surface, display and playback classes;
28 AimDK IDs; local animation durations; priority arbitration; playlists;
ROS 2 services/topics; explicit shader retention and missing-surface errors.
The reference project's agent gateway, debug workbench and voice routing are not copied.
The head-fit validation adapts its `EmotionVerification.VerifyHeadFit` approach.

A copy of the Apache-2.0 license ships in
`Assets/StreamingAssets/ThirdPartyNotices/Unity-Agent-Playground-LICENSE.txt`.
These are newly rendered Unity expressions, not AgiBot's original video assets.
