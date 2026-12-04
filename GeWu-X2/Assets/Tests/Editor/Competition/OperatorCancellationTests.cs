using System;
using System.Reflection;
using NUnit.Framework;

public class OperatorCancellationTests
{
    static readonly Type UiType = Type.GetType(
        "NavigationSimulation.CompetitionUiController, Assembly-CSharp", true);
    const BindingFlags Static = BindingFlags.Static | BindingFlags.NonPublic;

    [TestCase("Running", true)]
    [TestCase("Paused", true)]
    [TestCase("Failed", true)]
    [TestCase("Ready", true)]
    [TestCase("Stopped", true)]
    [TestCase("Resetting", false)]
    public void ResetAvailabilityDependsOnlyOnLocalLifecycle(string state, bool expected)
    {
        Type runtimeType = Type.GetType(
            "NavigationSimulation.CompetitionRuntimeController, Assembly-CSharp", true);
        object value = Enum.Parse(runtimeType.GetNestedType("RuntimeState"), state);
        Assert.AreEqual(expected, UiType.GetMethod("CanRequestReset", Static)
            .Invoke(null, new[] { value }));
    }
}
