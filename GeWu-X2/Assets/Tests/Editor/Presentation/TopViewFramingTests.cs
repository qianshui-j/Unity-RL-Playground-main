using System;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class TopViewFramingTests
{
    static Type CameraType => Type.GetType(
        "NavigationSimulation.CompetitionCameraController, Assembly-CSharp", true);
    static Quaternion DefaultRotation => (Quaternion)CameraType.GetField("DefaultTopViewRotation",
        BindingFlags.Static | BindingFlags.NonPublic).GetValue(null);

    [Test]
    public void DefaultTopViewPlacesDepartureUpperLeftAndLongSideHorizontally()
    {
        Quaternion inverse = Quaternion.Inverse(DefaultRotation);
        Vector3 departure = inverse * new Vector3(-1.75f, 0f, .5f);
        Assert.That(departure.x, Is.LessThan(0));
        Assert.That(departure.y, Is.GreaterThan(0));
        Vector3 longEdge = inverse * Vector3.right;
        Assert.That(longEdge.x, Is.EqualTo(1).Within(.0001f));
        Assert.That(longEdge.y, Is.EqualTo(0).Within(.0001f));
    }

    [TestCase(.8f)]
    [TestCase(1.5f)]
    [TestCase(2.06f)]
    [TestCase(3.2f)]
    public void EntireArenaFitsIncludingWallsAtDifferentViewportShapes(float aspect)
    {
        var bounds = new Bounds(Vector3.zero, new Vector3(5.02f, 2f, 3.02f));
        var size = (float)CameraType.GetMethod("FittedOrthographicSize",
            BindingFlags.Static | BindingFlags.NonPublic).Invoke(null,
                new object[] { bounds, DefaultRotation, aspect });
        Quaternion inverse = Quaternion.Inverse(DefaultRotation);
        for (int x = -1; x <= 1; x += 2)
            for (int y = -1; y <= 1; y += 2)
                for (int z = -1; z <= 1; z += 2)
                {
                    Vector3 corner = inverse * Vector3.Scale(bounds.extents, new Vector3(x, y, z));
                    Assert.That(Mathf.Abs(corner.x), Is.LessThan(size * aspect));
                    Assert.That(Mathf.Abs(corner.y), Is.LessThan(size));
                }
        Assert.That(Mathf.Max(2.51f / (size * aspect), 1.51f / size),
            Is.InRange(.9f, .98f), "Fit the arena tightly with a small margin, not a fixed distant zoom.");
    }

}
