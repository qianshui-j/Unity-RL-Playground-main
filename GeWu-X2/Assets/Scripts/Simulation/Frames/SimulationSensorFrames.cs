using UnityEngine;
using X02.Robotics.ROS2ZenohConnector.ROSGeometry;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;

namespace NavigationSimulation
{
    /// <summary>Sensor frame conventions, independent of detection and task truth.</summary>
    public static class SimulationSensorFrames
    {
        public static QuaternionMsg OpticalRotation(Quaternion unityRotation)
        {
            QuaternionMsg flu = unityRotation.To<FLU>();
            Quaternion link = new Quaternion((float)flu.x, (float)flu.y,
                (float)flu.z, (float)flu.w);
            // Optical right/down/forward expressed in the FLU camera-link frame.
            Quaternion optical = link * new Quaternion(-0.5f, 0.5f, -0.5f, 0.5f);
            return new QuaternionMsg(optical.x, optical.y, optical.z, optical.w);
        }

        public static TransformStampedMsg CameraTransform(Transform camera, string frame,
            RosMessageTypes.BuiltinInterfaces.TimeMsg stamp)
        {
            return new TransformStampedMsg
            {
                header = new HeaderMsg { stamp = stamp, frame_id = "map" },
                child_frame_id = frame,
                transform = new TransformMsg
                {
                    translation = camera.position.To<FLU>(),
                    rotation = OpticalRotation(camera.rotation)
                }
            };
        }
    }
}
