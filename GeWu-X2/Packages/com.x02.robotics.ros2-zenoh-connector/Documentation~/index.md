# X02 ROS 2 Zenoh Connector

This embedded package provides generated ROS messages, CDR serialization, TF,
and native Zenoh transport for the X02 Unity simulator. Its UPM identifier is
`com.x02.robotics.ros2-zenoh-connector`; C# namespaces and assemblies use
`X02.Robotics.ROS2ZenohConnector`. It no longer speaks the ROS-TCP Endpoint protocol.
Existing `.meta` GUIDs are preserved. Consumers must update their imports,
assembly references and reflection strings; generated message imports must
also use the new message-generation namespace.

## Runtime requirements

- Unity 2022.3, with the project's `ROS2` scripting define.
- Windows x86_64 or Ubuntu 22.04 x86_64 Player.
- The pinned zenohc 1.10.1 library in `Assets/Plugins/Zenoh`.
- The matching patched bridge and configuration in `Assets/StreamingAssets/ZenohBridge`.
- ROS 2 Humble with CycloneDDS for the tested ROS-side environment.

Native dependency installation and provenance belong to `unity/Tools/Zenoh`
and `Assets/Plugins/Zenoh/dependencies.json`. Copying only this package into
another project is insufficient. Runtime configuration, platform network
requirements and distribution instructions are in the repository's
`docs/zenoh-transport.md`.

## Topic API and QoS

```csharp
using X02.Robotics.ROS2ZenohConnector;

var ros = ROSConnection.GetOrCreateInstance();
ros.RegisterPublisher<MyStateMsg>("/example/state",
    queue_size: 1, latch: true, reliable: false);
ros.Subscribe<MyCommandMsg>("/example/command", ReceiveCommand, reliable: true);
```

Use the generated message type and a concrete ROS topic name.
`RegisterPublisher` defaults to RELIABLE / VOLATILE, KEEP_LAST depth 10.
`latch: true` declares TRANSIENT_LOCAL and enables the native publisher cache.
`queue_size` also bounds the local send queue; overflow discards its oldest sample.

`Subscribe` and `SubscribeByMessageName` default to BEST_EFFORT / VOLATILE.
`reliable: true` declares a RELIABLE reader. The setting is saved for reconnection.
Callbacks sharing one topic must agree on reliability; conflicting declarations
throw `InvalidOperationException`. `Unsubscribe(topic)` removes all callbacks
and permits a subsequent registration with a different setting.
The current subscriber API does not implement transient-local history retrieval.

A RELIABLE reader cannot match a BEST_EFFORT DDS writer. Select each AIMDK
endpoint's reliability and durability using the official interface table, as
captured in `unity/Tools/Zenoh/contracts/aimdk-qos.json`; do not infer all sensor
QoS from the message type. The RGB-D interfaces, for example, are RELIABLE /
VOLATILE, while AIMDK motion status is BEST_EFFORT / TRANSIENT_LOCAL.
The online tables do not prescribe history depth.

Zenoh scheduling is separate: large image/point-cloud frames use a lower
priority and may be dropped under congestion; reliable non-bulk data blocks
instead. A DDS RELIABLE declaration is not an end-to-end no-loss guarantee.

## Ownership and services

`ROSConnection` owns the Zenoh session and, unless `--zenoh-no-bridge` is set,
the platform-native bridge it starts. Windows uses a Job Object; Linux uses
the bundled supervisor. An occupied port is an error, not an invitation to
reuse or terminate an unrelated bridge.

Native callbacks copy bytes; message deserialization and topic callbacks run
through Unity's main-thread pump. Services use the existing
`ImplementService`, `RegisterRosService`, and `SendServiceMessage` API.
Service discovery can lag topic discovery, and service timeout is separately
configurable. `Disconnect()` releases resources; a subsequent `Connect()`
restores registrations. There is no automatic bridge crash/restart guarantee.

## Verification

Run the package's `X02.Robotics.ROS2ZenohConnector.Runtime.Tests` assembly in
**PlayMode**; running that assembly in EditMode can select zero tests.
Native C#/ROS integration and Windows lifecycle scripts live under
`unity/Tools/Zenoh/tests`. `qos_probe.py` checks all implemented AIMDK DDS topic
endpoints on a dedicated Player in domain 193 or 194. `history_probe.py`
measures late-reader delivery after witnessing the corresponding live events.
Neither probe is a full delivery workflow acceptance test.
For the complete 18-endpoint check, start the Player executable directly without
`--no-compressed-rgb`; the normal distribution launcher disables that optional
compressed image stream to reduce traffic.
