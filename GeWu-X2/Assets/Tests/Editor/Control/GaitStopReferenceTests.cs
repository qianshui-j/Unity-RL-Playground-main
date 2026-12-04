using System;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class GaitStopReferenceTests
{
    const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;

    [TestCase(40f, .02f, .05f, 1f, false)]
    [TestCase(0f, .25f, .05f, 1f, false)]
    [TestCase(0f, .02f, .50f, 1f, false)]
    [TestCase(0f, .02f, .05f, 6f, false)]
    [TestCase(0f, .02f, .05f, 1f, true)]
    public void PhysicalParkingRequiresStepAndMeasuredMotionToSettle(
        float amplitude, float speed, float angularSpeed, float tilt, bool expected)
    {
        Type type = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
        MethodInfo check = type.GetMethod("CanEnterPhysicalParking",
            BindingFlags.Static | BindingFlags.NonPublic);
        Assert.That(check.Invoke(null, new object[] { amplitude, speed, angularSpeed, tilt }),
            Is.EqualTo(expected));
    }

    [TestCase(40f, 0f, false)]
    [TestCase(0f, .25f, false)]
    [TestCase(0f, 0f, true)]
    public void SupportPhaseKeepsPolicyControlUntilPhysicalParkingIsReady(
        float amplitude, float speed, bool expected)
    {
        float initialStep = Time.fixedDeltaTime;
        GameObject root = new GameObject("Moving parking handoff test");
        GameObject host = new GameObject("Inactive parking handoff test");
        host.SetActive(false);
        ArticulationBody body = root.AddComponent<ArticulationBody>();
        try
        {
            Type type = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
            Component agent = host.AddComponent(type);
            type.GetField("body", Private).SetValue(agent, root.transform);
            type.GetField("articulationBodies", Private).SetValue(agent, new[] { body });
            type.GetField("competitionMode").SetValue(agent, true);
            type.GetField("freezeStationaryRoot").SetValue(agent, false);
            type.GetField("gaitAmplitude", Private).SetValue(agent, amplitude);
            body.velocity = Vector3.forward * speed;
            Assert.That(type.GetMethod("SettleGaitAtSupportPhase").Invoke(agent,
                new object[] { 1 }), Is.EqualTo(expected));
            Assert.That(type.GetProperty("UsesPolicyActions").GetValue(agent), Is.EqualTo(!expected));
            Assert.That(body.immovable, Is.False);
        }
        finally
        {
            Time.fixedDeltaTime = initialStep;
            UnityEngine.Object.DestroyImmediate(host);
            UnityEngine.Object.DestroyImmediate(root);
        }
    }

    [TestCase(0.01f, 60)]
    [TestCase(0.005f, 120)]
    [TestCase(0.0025f, 240)]
    public void PhysicsIntegrationRetainsSixtyPolicyTicksPerGaitCycle(float step, int count)
    {
        Type type = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
        MethodInfo tick = type.GetMethod("IsPolicyTick", BindingFlags.Static | BindingFlags.NonPublic);
        int policyTicks = 0;
        for (int i = 1; i <= count; i++)
            if ((bool)tick.Invoke(null, new object[] { i * (double)step, step })) policyTicks++;
        Assert.That(policyTicks, Is.EqualTo(60));
    }

    [Test]
    public void PhysicalParkingAndWalkingKeepCurrentIntegrationWithoutChangingPolicyTiming()
    {
        float initialStep = Time.fixedDeltaTime;
        GameObject root = new GameObject("Parking integration test");
        root.SetActive(false);
        try
        {
            Type type = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
            Component agent = root.AddComponent(type);
            type.GetField("competitionMode").SetValue(agent, true);
            type.GetField("fixbody").SetValue(agent, false);
            type.GetField("train").SetValue(agent, false);
            type.GetMethod("HoldStationary").Invoke(agent, null);
            Assert.That(Time.fixedDeltaTime, Is.EqualTo(.005f));
            type.GetMethod("SetLocomotionCommand").Invoke(agent, new object[] { .4f, 0f, 0f });
            Assert.That(Time.fixedDeltaTime, Is.EqualTo(.005f));
            Assert.That((float)type.GetField("vr").GetValue(agent), Is.EqualTo(.4f));
        }
        finally
        {
            Time.fixedDeltaTime = initialStep;
            UnityEngine.Object.DestroyImmediate(root);
        }
    }

    [TestCase(40f)]
    [TestCase(80f)]
    public void FreeBaseParkingUsesConfiguredDampingWithoutLockingRoot(float damping)
    {
        GameObject root = new GameObject("Physical parking damping test");
        GameObject controlHost = new GameObject("Inactive parking control test");
        controlHost.SetActive(false);
        ArticulationBody body = root.AddComponent<ArticulationBody>();
        try
        {
            Type type = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
            Component agent = controlHost.AddComponent(type);
            var joints = new ArticulationBody[20];
            for (int i = 0; i < 2; i++)
            {
                GameObject foot = new GameObject(i == 0 ? "left_ankle_roll" : "right_ankle_roll");
                foot.transform.SetParent(root.transform);
                foot.transform.localPosition = new Vector3(i == 0 ? -0.1f : 0.1f, -0.7f, 0f);
                foot.AddComponent<BoxCollider>().size = new Vector3(0.1f, 0.05f, 0.2f);
                joints[i] = foot.AddComponent<ArticulationBody>();
                joints[i].jointType = ArticulationJointType.RevoluteJoint;
            }
            type.GetField("legJoints", Private).SetValue(agent, joints);
            type.GetField("articulationBodies", Private).SetValue(agent,
                new[] { body, joints[0], joints[1] });
            type.GetField("ActionNum").SetValue(agent, 2);
            type.GetField("standingJointDamping").SetValue(agent, damping);
            type.GetMethod("ApplyFreeBaseStandingHold", Private).Invoke(agent, null);
            for (int i = 0; i < 2; i++)
            {
                Assert.That(joints[i].xDrive.damping, Is.EqualTo(damping));
                Assert.That(joints[i].xDrive.stiffness, Is.EqualTo(800f));
                Assert.That(joints[i].xDrive.forceLimit, Is.EqualTo(24f));
            }
            Assert.That(body.immovable, Is.False);
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(controlHost);
            UnityEngine.Object.DestroyImmediate(root);
        }
    }

    [TestCase(0f, -20f, 40f)]
    [TestCase(0.3f, -5f, 10f)]
    [TestCase(0.6f, 10f, -20f)]
    public void ParkingBlendKeepsOppositeJointTargetsInTheSameProportion(
        float elapsed, float expectedFirst, float expectedSecond)
    {
        GameObject root = new GameObject("Parking transition geometry test");
        GameObject host = new GameObject("Inactive parking transition test");
        host.SetActive(false);
        ArticulationBody body = root.AddComponent<ArticulationBody>();
        try
        {
            Type type = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
            Component agent = host.AddComponent(type);
            var joints = new ArticulationBody[20];
            for (int i = 0; i < 2; i++)
            {
                GameObject foot = new GameObject(i == 0 ? "left_ankle_roll" : "right_ankle_roll");
                foot.transform.SetParent(root.transform);
                foot.transform.localPosition = new Vector3(i == 0 ? -0.1f : 0.1f, -0.7f, 0f);
                foot.AddComponent<BoxCollider>().size = new Vector3(0.1f, 0.05f, 0.2f);
                joints[i] = foot.AddComponent<ArticulationBody>();
                joints[i].jointType = ArticulationJointType.RevoluteJoint;
                var drive = joints[i].xDrive;
                drive.lowerLimit = -90f;
                drive.upperLimit = 90f;
                joints[i].xDrive = drive;
            }
            type.GetField("legJoints", Private).SetValue(agent, joints);
            type.GetField("articulationBodies", Private).SetValue(agent,
                new[] { body, joints[0], joints[1] });
            type.GetField("ActionNum").SetValue(agent, 2);
            float[] stance = (float[])type.GetField("stableStanceTargets", Private).GetValue(agent);
            float[] start = (float[])type.GetField("parkingStartTargets", Private).GetValue(agent);
            stance[0] = 10f;
            stance[1] = -20f;
            start[0] = -20f;
            start[1] = 40f;
            type.GetField("parkingJointBlendElapsed", Private).SetValue(agent, elapsed - Time.fixedDeltaTime);
            type.GetMethod("ApplyFreeBaseStandingHold", Private).Invoke(agent, null);
            Assert.That(joints[0].xDrive.target, Is.EqualTo(expectedFirst).Within(0.001f));
            Assert.That(joints[1].xDrive.target, Is.EqualTo(expectedSecond).Within(0.001f));
            Assert.That(body.immovable, Is.False);
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
            UnityEngine.Object.DestroyImmediate(root);
        }
    }

    [Test]
    public void CompetitionResetRestoresStandingDrivesWithoutAnActionCallback()
    {
        float initialStep = Time.fixedDeltaTime;
        GameObject root = new GameObject("Gait reset test");
        root.SetActive(false);
        ArticulationBody body = root.AddComponent<ArticulationBody>();
        try
        {
            Type type = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
            Component agent = root.AddComponent(type);
            var joints = new ArticulationBody[20];
            for (int i = 0; i < 12; i++)
            {
                GameObject leg = new GameObject("leg " + i);
                leg.transform.SetParent(root.transform);
                joints[i] = leg.AddComponent<ArticulationBody>();
                joints[i].jointType = ArticulationJointType.RevoluteJoint;
                ArticulationDrive drive = joints[i].xDrive;
                drive.target = 30f;
                drive.targetVelocity = 20f;
                joints[i].xDrive = drive;
            }
            type.GetField("legJoints", Private).SetValue(agent, joints);
            type.GetField("articulationBodies", Private).SetValue(agent, new[] { body });
            type.GetField("initialRootRotation", Private).SetValue(agent, Quaternion.identity);
            type.GetField("competitionMode").SetValue(agent, true);
            type.GetField("freezeStationaryRoot").SetValue(agent, false);
            type.GetField("ActionNum").SetValue(agent, 12);
            float[] stance = (float[])type.GetField("stableStanceTargets", Private).GetValue(agent);
            stance[0] = -6f;
            type.GetMethod("ResetCompetitionEpisode").Invoke(agent, null);
            Assert.That(joints[0].xDrive.target, Is.EqualTo(-6f).Within(0.001f));
            Assert.That(joints[1].xDrive.target, Is.Zero);
            foreach (ArticulationBody joint in joints)
                if (joint != null) Assert.That(joint.xDrive.targetVelocity, Is.Zero);
            Assert.That((float)type.GetProperty("CurrentGaitAmplitude").GetValue(agent), Is.Zero);
            Assert.That(body.immovable, Is.False);
        }
        finally
        {
            Time.fixedDeltaTime = initialStep;
            UnityEngine.Object.DestroyImmediate(root);
        }
    }

    [TestCase(15, -5f, 500f, 45f)]
    [TestCase(35, -10f, 200f, 10f)]
    public void ParkingExitBlendsToUnmodifiedWalkingTargetsAndDrives(
        int ticks, float target, float stiffness, float damping)
    {
        float initialStep = Time.fixedDeltaTime;
        GameObject root = new GameObject("Parking exit reference test");
        GameObject controlHost = new GameObject("Inactive parking exit control test");
        controlHost.SetActive(false);
        root.AddComponent<ArticulationBody>();
        try
        {
            Type type = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
            Component agent = controlHost.AddComponent(type);
            GameObject leg = new GameObject("right_hip_pitch");
            leg.transform.SetParent(root.transform);
            var joint = leg.AddComponent<ArticulationBody>();
            joint.jointType = ArticulationJointType.RevoluteJoint;
            ArticulationDrive drive = joint.xDrive;
            drive.stiffness = 800f;
            drive.damping = 80f;
            joint.xDrive = drive;
            var joints = new ArticulationBody[20];
            joints[0] = joint;
            // This test feeds policy actions directly, one call per 10 ms tick.
            type.GetField("walkingPhysicsStepSeconds").SetValue(agent, .01f);
            type.GetField("legJoints", Private).SetValue(agent, joints);
            type.GetField("ActionNum").SetValue(agent, 1);
            type.GetField("competitionMode").SetValue(agent, true);
            type.GetField("freezeStationaryRoot").SetValue(agent, false);
            type.GetMethod("HoldStationary").Invoke(agent, null);
            type.GetMethod("SetLocomotionCommand").Invoke(agent, new object[] { .4f, 0f, 0f });
            MethodInfo act = type.GetMethod("OnActionReceived");
            object actions = Activator.CreateInstance(act.GetParameters()[0].ParameterType,
                new object[] { new float[12], Array.Empty<int>() });
            for (int i = 0; i < ticks; i++) act.Invoke(agent, new[] { actions });
            Assert.That(joint.xDrive.target, Is.EqualTo(target).Within(0.01f));
            Assert.That(joint.xDrive.stiffness, Is.EqualTo(stiffness).Within(0.01f));
            Assert.That(joint.xDrive.damping, Is.EqualTo(damping).Within(0.01f));
        }
        finally
        {
            Time.fixedDeltaTime = initialStep;
            UnityEngine.Object.DestroyImmediate(controlHost);
            UnityEngine.Object.DestroyImmediate(root);
        }
    }

    [TestCase(false, 0f, -10f, 20f, -10f, false)]
    [TestCase(false, 20f, -30f, 60f, -10f, false)]
    [TestCase(false, 40f, -50f, 100f, -10f, false)]
    [TestCase(true, 0f, -10f, 20f, -10f, false)]
    [TestCase(false, 0f, -6f, 24f, -6f, true)]
    [TestCase(false, 40f, -46f, 104f, -6f, true)]
    public void ActiveGaitMatchesStandaloneScaffoldResidualAndJointDrives(
        bool training, float amplitude, float expectedHipTarget, float expectedKneeTarget,
        float expectedOtherHipTarget, bool residualPolicy)
    {
        GameObject root = new GameObject("Gait reference test");
        root.SetActive(false);
        root.AddComponent<ArticulationBody>();
        try
        {
            Type type = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
            Component agent = root.AddComponent(type);
            var joints = new ArticulationBody[20];
            for (int i = 0; i < 12; i++)
            {
                GameObject leg = new GameObject("leg " + i);
                leg.transform.SetParent(root.transform);
                joints[i] = leg.AddComponent<ArticulationBody>();
                joints[i].jointType = ArticulationJointType.RevoluteJoint;
            }
            type.GetField("legJoints", Private).SetValue(agent, joints);
            type.GetField("ActionNum").SetValue(agent, 12);
            type.GetField("train").SetValue(agent, training);
            type.GetField("leftLegLift", Private).SetValue(agent, 1f);
            type.GetField("rightLegLift", Private).SetValue(agent, 0f);
            type.GetField("gaitAmplitude", Private).SetValue(agent, amplitude);
            float[] stance = (float[])type.GetField("stableStanceTargets", Private).GetValue(agent);
            stance[0] = -6f;
            stance[3] = 12f;
            stance[6] = -4f;
            MethodInfo act = type.GetMethod("OnActionReceived");
            float[] policy = new float[12];
            if (residualPolicy)
                for (int i = 0; i < policy.Length; i++)
                    policy[i] = 1f;
            object actions = Activator.CreateInstance(act.GetParameters()[0].ParameterType,
                new object[] { policy, Array.Empty<int>() });
            act.Invoke(agent, new[] { actions });
            Assert.That(joints[0].xDrive.target, Is.EqualTo(expectedHipTarget).Within(0.001f));
            Assert.That(joints[3].xDrive.target, Is.EqualTo(expectedKneeTarget).Within(0.001f));
            Assert.That(joints[6].xDrive.target, Is.EqualTo(expectedOtherHipTarget).Within(0.001f));
            Assert.That(joints[0].xDrive.stiffness, Is.EqualTo(200f));
            Assert.That(joints[0].xDrive.damping, Is.EqualTo(10f));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(root);
        }
    }
}
