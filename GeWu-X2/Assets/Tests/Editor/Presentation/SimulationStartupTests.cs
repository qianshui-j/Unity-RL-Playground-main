using System;
using NUnit.Framework;

public class SimulationStartupTests
{
    [TestCase("Resetting", true, false)]
    [TestCase("Ready", false, false)]
    [TestCase("Ready", true, true)]
    [TestCase("Failed", true, false)]
    [TestCase("Stopped", true, false)]
    [TestCase("Running", true, true)]
    [TestCase("Paused", true, true)]
    public void WorkspaceRequiresLocalReadinessAndCamera(string state, bool camera, bool expected)
    {
        Type runtime = Type.GetType("NavigationSimulation.CompetitionRuntimeController, Assembly-CSharp", true);
        Type screen = Type.GetType("NavigationSimulation.SimulationStartupScreen, Assembly-CSharp", true);
        object value = Enum.Parse(runtime.GetNestedType("RuntimeState"), state);
        Assert.That(screen.GetMethod("CanEnterWorkspace").Invoke(null, new[] { value, (object)camera }),
            Is.EqualTo(expected));
    }
}
