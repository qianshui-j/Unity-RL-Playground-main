using NUnit.Framework;
using UnityEngine;
using System;

public class PortableGraspSimulationTests
{
    [Test]
    public void DepthCameraMatchesRobotOpticalCalibrationAfterRobotRotation()
    {
        var rgb = new GameObject("rgb");
        var depth = new GameObject("depth");
        try
        {
            rgb.transform.SetPositionAndRotation(new Vector3(2f, 1f, -3f), Quaternion.Euler(31f, -27f, 14f));
            Type.GetType("NavigationSimulation.PortableGraspSimulation, Assembly-CSharp", true)
                .GetMethod("ConfigureDepthCamera").Invoke(null, new object[] { rgb.transform, depth.transform });
            Vector3 sample = new Vector3(.02f, -.01f, .4f); // ROS optical coordinates.
            Vector3 world = depth.transform.TransformPoint(new Vector3(sample.x, -sample.y, sample.z));
            Vector3 actual = rgb.transform.InverseTransformPoint(world);
            actual.y = -actual.y;
            Vector3 expected = new Vector3(
                .999993945f * sample.x + .00187591241f * sample.y - .00293098484f * sample.z - .0140256472f,
                -.00186491879f * sample.x + .999991233f * sample.y + .00374907012f * sample.z + .00008041247f,
                .00293799207f * sample.x - .00374358138f * sample.y + .999988677f * sample.z - .00191236746f);
            Assert.That(Vector3.Distance(actual, expected), Is.LessThan(1e-6f));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(rgb);
            UnityEngine.Object.DestroyImmediate(depth);
        }
    }
}
