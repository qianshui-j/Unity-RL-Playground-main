using System;
using System.Collections;
using System.Linq;
using System.Reflection;
using NUnit.Framework;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

public class AimdkHeadModelTests
{
    [Test]
    public void GeometryExporterReadsTheRetainedRobotDescription()
    {
        Type exporter = Type.GetType("X2GeometryDump, Assembly-CSharp-Editor", true);
        var links = (System.Collections.Generic.HashSet<string>)exporter
            .GetMethod("LoadRobotLinkNames").Invoke(null, null);
        CollectionAssert.IsSubsetOf(new[]
        {
            "pelvis", "head_pitch_link", "head_yaw_link",
            "imu_in_head_link", "rgbd_head_front", "stereo_head_front"
        }, links);
        Assert.IsFalse(links.Contains("base_link"));
    }

    [Test]
    public void SensorCoordinateFramesDoNotAddArtificialMassToTheNeck()
    {
        Scene scene = EditorSceneManager.OpenScene("Assets/Scenes/ElderCareSimulation.unity", OpenSceneMode.Additive);
        try
        {
            var transforms = scene.GetRootGameObjects().SelectMany(root => root.GetComponentsInChildren<Transform>(true)).ToArray();
            Transform pitch = transforms.Single(value => value.name == "head_pitch_link" && value.GetComponent<ArticulationBody>() != null);
            Transform yaw = transforms.Single(value => value.name == "head_yaw_link" && value.GetComponent<ArticulationBody>() != null);
            foreach (string name in new[]
            {
                "imu_in_head_link", "rgbd_head_front", "stereo_head_front", "rgb_head_rear", "rgb_head_center"
            })
            {
                Transform frame = transforms.Single(value => value.name == name && value.parent == pitch);
                Assert.IsTrue(frame.IsChildOf(pitch), name);
                Assert.IsNull(frame.GetComponent<ArticulationBody>(), name);
            }
            Assert.AreEqual(.999287f, pitch.GetComponent<ArticulationBody>().mass, .000001f);
            Assert.AreEqual(.720047f, yaw.GetComponent<ArticulationBody>().mass, .000001f);
            Assert.Greater(Vector3.Dot(yaw.GetComponent<ArticulationBody>().anchorRotation * Vector3.right, Vector3.down), .999f);
            Assert.Greater(Vector3.Dot(pitch.GetComponent<ArticulationBody>().anchorRotation * Vector3.right, Vector3.right), .999f);
        }
        finally { EditorSceneManager.CloseScene(scene, true); }
    }

    [Test]
    public void SwitchingActiveModesPreservesAnAlreadyHeldDriveTarget()
    {
        var host = new GameObject("mode handover fixture");
        host.AddComponent<ArticulationBody>();
        var child = new GameObject("head drive");
        child.transform.SetParent(host.transform);
        var body = child.AddComponent<ArticulationBody>();
        body.jointType = ArticulationJointType.RevoluteJoint;
        body.twistLock = ArticulationDofLock.LimitedMotion;
        try
        {
            Type type = Type.GetType("NavigationSimulation.AimdkMotionController, Assembly-CSharp", true);
            Component controller = host.AddComponent(type);
            const BindingFlags flags = BindingFlags.Instance | BindingFlags.NonPublic;
            var original = body.xDrive;
            original.stiffness = 40;
            original.forceLimit = 2.6f;
            ((IDictionary)type.GetField("drives", flags).GetValue(controller)).Add(body, original);
            var held = original;
            held.target = 12f;
            body.xDrive = held;
            type.GetField("appliedMode", flags).SetValue(controller, "STAND_DEFAULT");
            object state = type.GetField("state", flags).GetValue(controller);
            state.GetType().GetMethod("SetAction").Invoke(state,
                new object[] { "sdk_test", "UPPERBODY_REMOTE_SPLIT", true, true, false });
            type.GetMethod("ApplyMode", flags).Invoke(controller, null);
            Assert.AreEqual(12f, body.xDrive.target);
            Assert.AreEqual(2.6f, body.xDrive.forceLimit);
        }
        finally { UnityEngine.Object.DestroyImmediate(host); }
    }
}
