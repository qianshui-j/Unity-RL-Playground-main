using System;
using System.Reflection;
using NUnit.Framework;

public class SimulationSpeedTests
{
    static MethodInfo Parser => Type.GetType(
        "NavigationSimulation.SimulationClockPublisher, Assembly-CSharp", true)
        .GetMethod("ParseSimulationSpeed", BindingFlags.Static | BindingFlags.Public);

    [TestCase("1", 1f)]
    [TestCase("4", 4f)]
    [TestCase("8", 8f)]
    [TestCase("0.5", 0.5f)]
    public void ExplicitSpeedOverridesSceneDefault(string argument, float expected)
    {
        Assert.AreEqual(expected, Parser.Invoke(null,
            new object[] { new[] { "Player", "--sim-speed", argument }, 2f }));
    }

    [TestCase("NaN")]
    [TestCase("Infinity")]
    [TestCase("0")]
    [TestCase("9")]
    [TestCase("4,0")]
    public void InvalidSpeedIsRejected(string argument)
    {
        TargetInvocationException error = Assert.Throws<TargetInvocationException>(() =>
            Parser.Invoke(null, new object[] { new[] { "--sim-speed", argument }, 2f }));
        Assert.IsInstanceOf<ArgumentException>(error.InnerException);
    }

    [Test]
    public void MissingSpeedIsRejectedAndAbsentFlagPreservesDefault()
    {
        Assert.Throws<TargetInvocationException>(() => Parser.Invoke(null,
            new object[] { new[] { "--sim-speed" }, 2f }));
        Assert.AreEqual(2f, Parser.Invoke(null,
            new object[] { new[] { "Player" }, 2f }));
    }

    [TestCase(4f, 0f, 2f)]
    [TestCase(4f, 1f, 1f)]
    [TestCase(1f, 2f, 1f)]
    [TestCase(0.5f, 0f, 0.5f)]
    public void ControlRateIsBoundedWithoutRosTaskPhases(float speed, float limit, float expected)
    {
        Assert.AreEqual(expected, Parser.DeclaringType.GetMethod("BoundedSimulationSpeed").Invoke(
            null, new object[] { speed, limit }));
    }

    [Test]
    public void PortableClockMatchesHardwareStampsWhileNormalSimulationRetainsScaledTime()
    {
        MethodInfo select = Parser.DeclaringType.GetMethod("ClockStampForMode",
            BindingFlags.Static | BindingFlags.NonPublic);
        Type stampType = select.GetParameters()[2].ParameterType;
        object stamp = Activator.CreateInstance(stampType);
        stampType.GetField("sec").SetValue(stamp, 1791850000);
        stampType.GetField("nanosec").SetValue(stamp, 123456789u);
        Assert.AreSame(stamp, select.Invoke(null, new object[] { 12.5d, true, stamp }));
        object scaled = select.Invoke(null, new object[] { 12.5d, false, stamp });
        Assert.AreEqual(12, stampType.GetField("sec").GetValue(scaled));
        Assert.AreEqual(500000000u, stampType.GetField("nanosec").GetValue(scaled));
    }
}
