using System;
using NUnit.Framework;
using UnityEngine;

public class DesktopWindowSizeTests
{
    static Type WindowType => Type.GetType("NavigationSimulation.DesktopWindow, Assembly-CSharp", true);

    [Test]
    public void LargeDesktopUsesTheLargerDefaultWithoutUpscalingIt()
    {
        var size = (Vector2Int)WindowType.GetMethod("FitWindowSize").Invoke(null,
            new object[] { new Vector2Int(1920, 1080), new Vector2Int(3072, 1824) });
        Assert.That(size, Is.EqualTo(new Vector2Int(1920, 1080)));
    }

    [TestCase(1920, 1040)]
    [TestCase(1280, 672)]
    [TestCase(900, 600)]
    public void SmallerWorkAreaFitsTheWholeWindowAndPreservesAspect(int width, int height)
    {
        var size = (Vector2Int)WindowType.GetMethod("FitWindowSize").Invoke(null,
            new object[] { new Vector2Int(1920, 1080), new Vector2Int(width, height) });
        Assert.That(size.x, Is.LessThanOrEqualTo(width - 64));
        Assert.That(size.y, Is.LessThanOrEqualTo(height - 64));
        Assert.That((float)size.x / size.y, Is.EqualTo(16f / 9f).Within(.005f));
    }

    [TestCase("-popupwindow", false)]
    [TestCase("--ros-port", false)]
    [TestCase("-screen-width", true)]
    [TestCase("-screen-height=720", true)]
    [TestCase("-parentHWND", true)]
    public void ExplicitSizeAndEmbeddingOverrideTheDefault(string option, bool expected)
    {
        Assert.That(WindowType.GetMethod("HasExplicitSize").Invoke(null,
            new object[] { new[] { option } }), Is.EqualTo(expected));
    }
}
