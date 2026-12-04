using System;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class CompetitionUiTransitionTests
{
    [Test]
    public void HistoryNeverGrowsOverVisibleSidebarActions()
    {
        Type ui = Type.GetType("NavigationSimulation.CompetitionUiController, Assembly-CSharp", true);
        MethodInfo reveal = ui.GetMethod("HistoryReveal", BindingFlags.Static | BindingFlags.NonPublic);
        Vector2 previous = Vector2.zero;
        for (int step = 0; step <= 100; step++)
        {
            var current = (Vector2)reveal.Invoke(null, new object[] { step / 100f });
            if (current.y > 0f)
                Assert.That(current.x, Is.EqualTo(1f), "The drawer must clear both sidebars first.");
            Assert.That(current.x, Is.GreaterThanOrEqualTo(previous.x));
            Assert.That(current.y, Is.GreaterThanOrEqualTo(previous.y));
            Assert.That(Vector2.Distance(previous, current), Is.LessThan(.05f),
                "Adjacent animation frames must not switch between summary and history layouts.");
            previous = current;
        }
        Assert.That(previous, Is.EqualTo(Vector2.one));
    }
}
