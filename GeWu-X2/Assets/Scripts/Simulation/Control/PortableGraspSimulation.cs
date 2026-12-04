using System;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Emulate the deployed robot's sensor frames without changing ROS grasp code.</summary>
    public static class PortableGraspSimulation
    {
        public static bool Requested =>
            Array.IndexOf(Environment.GetCommandLineArgs(), "--x2-portable-grasp") >= 0;

        public static void ConfigureDepthCamera(Transform rgb, Transform depth)
        {
            // Robot's calibrated depth-optical -> RGB-optical transform.
            // Unity optical coordinates use up; ROS optical coordinates use down.
            Vector3 forward = new Vector3(-0.00293098484f, -0.00374907012f, 0.999988677f);
            Vector3 up = new Vector3(-0.00187591241f, 0.999991233f, 0.00374358138f);
            depth.rotation = rgb.rotation * Quaternion.LookRotation(forward, up);
            depth.position = rgb.TransformPoint(new Vector3(-0.0140256472f, -0.00008041247f, -0.00191236746f));
        }
    }
}
