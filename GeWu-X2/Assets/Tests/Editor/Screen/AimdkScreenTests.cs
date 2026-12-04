using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class AimdkScreenTests
{
    static Type Runtime(string name) => Type.GetType("NavigationSimulation." + name + ", Assembly-CSharp", true);
    static object NewPlayback() => Activator.CreateInstance(Runtime("FaceEmojiPlayback"));
    static T Read<T>(object value, string name) => (T)value.GetType().GetProperty(name).GetValue(value);
    static bool Advance(object value, double now) =>
        (bool)value.GetType().GetMethod("Advance").Invoke(value, new object[] { now });

    static bool Play(object value, byte[] ids, byte mode, int priority, double now, string trace = "test")
    {
        var args = new object[] { ids, mode, priority, trace, now, null };
        return (bool)value.GetType().GetMethod("TryPlay").Invoke(value, args);
    }

    [Test]
    public void CatalogCoversEveryDocumentedIdAndRejectsUnknownIds()
    {
        var ids = new List<byte>();
        Type catalog = Runtime("FaceEmojiCatalog");
        foreach (object clip in (IEnumerable)catalog.GetProperty("Clips").GetValue(null))
        {
            ids.Add((byte)clip.GetType().GetField("Id").GetValue(clip));
            Assert.Greater((double)clip.GetType().GetField("Duration").GetValue(clip), 0);
        }
        CollectionAssert.AreEqual(new byte[]
        {
            1,10,11,20,30,31,32,33,40,50,60,70,80,90,100,101,110,120,130,140,150,160,170,180,190,200,210,220
        }, ids);
        Assert.IsNull(catalog.GetMethod("Find").Invoke(null, new object[] { (byte)2 }));
    }

    [Test]
    public void OnceGroupReportsCurrentItemTimeAndReleasesPriorityAfterCompletion()
    {
        object player = NewPlayback();
        Assert.IsTrue(Play(player, new byte[] { 1, 90 }, 1, 10, 100));
        Advance(player, 100.25);
        Assert.AreEqual(750, Read<double>(player, "RemainingMilliseconds"), 0.0001);
        Assert.IsTrue(Advance(player, 101));
        Assert.AreEqual(90, Read<byte>(player, "CurrentId"));
        Assert.AreEqual(3000, Read<double>(player, "RemainingMilliseconds"), 0.0001);
        Assert.IsTrue(Advance(player, 104));
        Assert.AreEqual(3, Read<byte>(player, "Status"));
        Assert.AreEqual(0, Read<double>(player, "RemainingMilliseconds"));
        Assert.IsFalse(Read<bool>(player, "IsPlaying"));
        Assert.IsTrue(Play(player, new byte[] { 80 }, 1, -1, 105));
    }

    [Test]
    public void LoopPreservesListOrderAcrossCyclesAndLongFrameGaps()
    {
        object player = NewPlayback();
        Play(player, new byte[] { 1, 90 }, 2, 0, 0);
        Advance(player, 1.5);
        Assert.AreEqual(90, Read<byte>(player, "CurrentId"));
        Assert.AreEqual(2500, Read<double>(player, "RemainingMilliseconds"), 0.0001);
        Advance(player, 4.25);
        Assert.AreEqual(1, Read<byte>(player, "CurrentId"));
        Advance(player, 4000001.5);
        Assert.AreEqual(90, Read<byte>(player, "CurrentId"));
        Assert.AreEqual(2, Read<byte>(player, "Status"));
        Assert.AreEqual(2500, Read<double>(player, "RemainingMilliseconds"), 0.0001);
    }

    [Test]
    public void LowerPriorityDoesNotChangePlaybackAndEqualPriorityRestartsIt()
    {
        object player = NewPlayback();
        Assert.IsTrue(Play(player, new byte[] { 90 }, 2, 12, 0, "first"));
        Advance(player, 1);
        Assert.IsFalse(Play(player, new byte[] { 180 }, 1, 11, 1, "ignored"));
        Assert.AreEqual(90, Read<byte>(player, "CurrentId"));
        Assert.AreEqual("first", Read<string>(player, "TraceId"));
        Assert.IsTrue(Play(player, new byte[] { 180 }, 1, 12, 1, "replacement"));
        Assert.AreEqual(180, Read<byte>(player, "CurrentId"));
        Assert.AreEqual("replacement", Read<string>(player, "TraceId"));
        Assert.AreEqual(0, Read<double>(player, "ItemElapsed"));
    }

    [Test]
    public void InvalidGroupIsRejectedAtomicallyAndCallerCannotMutateAcceptedList()
    {
        object player = NewPlayback();
        byte[] list = { 90, 180 };
        Assert.IsTrue(Play(player, list, 2, 0, 0));
        list[0] = 70;
        Assert.IsFalse(Play(player, new byte[] { 90, 2 }, 2, 20, 0));
        Assert.IsFalse(Play(player, Array.Empty<byte>(), 2, 20, 0));
        Assert.IsFalse(Play(player, null, 2, 20, 0));
        Assert.IsFalse(Play(player, new byte[] { 90 }, 0, 20, 0));
        Assert.IsFalse(Play(player, new byte[129], 2, 20, 0));
        Assert.AreEqual(90, Read<byte>(player, "CurrentId"));
        byte[] copy = (byte[])player.GetType().GetMethod("CopyIds").Invoke(player, null);
        copy[0] = 70;
        Assert.AreEqual(90, ((byte[])player.GetType().GetMethod("CopyIds").Invoke(player, null))[0]);
    }

    [Test]
    public void SingleItemLoopReportsAnItemBoundaryWithoutInventingRemainingLoops()
    {
        object player = NewPlayback();
        Play(player, new byte[] { 1 }, 2, int.MaxValue, 0);
        Assert.IsTrue(Advance(player, 1.2));
        Assert.AreEqual(800, Read<double>(player, "RemainingMilliseconds"), 0.0001);
        Assert.IsFalse(Play(player, new byte[] { 90 }, 2, int.MinValue, 1.2));
    }

    [Test]
    public void ExplicitStopReleasesPriorityAndCannotResumeOnClockAdvance()
    {
        object player = NewPlayback();
        Play(player, new byte[] { 90 }, 2, 100, 0);
        Assert.IsTrue((bool)player.GetType().GetMethod("Stop").Invoke(player, null));
        Assert.AreEqual(4, Read<byte>(player, "Status"));
        Assert.IsFalse(Advance(player, 100));
        Assert.IsFalse(Read<bool>(player, "IsPlaying"));
        Assert.IsTrue(Play(player, new byte[] { 10 }, 1, 0, 100));
    }

    [Test]
    public void DisabledDisplayDoesNotCreateAnUninitializedVisibleScreen()
    {
        var host = new GameObject("Disabled expression test");
        Type type = Runtime("FaceEmojiDisplay");
        var display = (Behaviour)host.AddComponent(type);
        display.enabled = false;
        try
        {
            Assert.IsFalse((bool)type.GetMethod("Initialize").Invoke(display, null));
            Assert.IsNull(type.GetProperty("Screen").GetValue(display));
            Assert.IsFalse((bool)type.GetProperty("Ready").GetValue(display));
        }
        finally { UnityEngine.Object.DestroyImmediate(host); }
    }

    [Test]
    public void ReleasingControllerUnbindsStandardServicesAndCanRegisterAgain()
    {
        Type type = Runtime("AimdkScreenController");
        Type connectionType = Type.GetType(
            "X02.Robotics.ROS2ZenohConnector.ROSConnection, X02.Robotics.ROS2ZenohConnector", true);
        Component existing = UnityEngine.Object.FindFirstObjectByType(connectionType) as Component;
        var host = new GameObject("Expression registration test");
        host.SetActive(false);
        Component controller = host.AddComponent(type);
        Component connection = null;
        try
        {
            MethodInfo ensure = type.GetMethod("EnsureTransportRegistered");
            MethodInfo release = type.GetMethod("ReleaseTransport", BindingFlags.Instance | BindingFlags.NonPublic);
            ensure.Invoke(controller, null);
            connection = UnityEngine.Object.FindFirstObjectByType(connectionType) as Component;
            object[] services = new[] { "PlayEmoji", "PlayEmojiGroup" }.Select(name =>
                connectionType.GetMethod("GetTopic").Invoke(connection,
                    new object[] { "/aimdk_5Fmsgs/srv/" + name })).ToArray();
            foreach (object service in services)
                Assert.IsTrue(Read<bool>(service, "IsUnityService"));
            Assert.IsNull(connectionType.GetMethod("GetTopic").Invoke(connection,
                new object[] { "/x2_sim/screen/command" }));
            release.Invoke(controller, null);
            foreach (object service in services)
                Assert.IsFalse(Read<bool>(service, "IsUnityService"));
            ensure.Invoke(controller, null);
            ensure.Invoke(controller, null);
            foreach (object service in services)
                Assert.IsTrue(Read<bool>(service, "IsUnityService"));
            release.Invoke(controller, null);
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
            if (existing == null && connection != null) UnityEngine.Object.DestroyImmediate(connection.gameObject);
        }
    }

    [Test]
    public void EachDocumentedExpressionProducesDistinctOpaqueArtwork()
    {
        Type rasterType = Runtime("FaceEmojiRaster");
        object raster = Activator.CreateInstance(rasterType);
        var hashes = new HashSet<ulong>();
        foreach (object clip in (IEnumerable)Runtime("FaceEmojiCatalog").GetProperty("Clips").GetValue(null))
        {
            byte id = (byte)clip.GetType().GetField("Id").GetValue(clip);
            double duration = (double)clip.GetType().GetField("Duration").GetValue(clip);
            rasterType.GetMethod("Draw").Invoke(raster, new object[] { id, duration * 0.37 });
            Color32[] pixels = (Color32[])rasterType.GetField("Pixels").GetValue(raster);
            Assert.AreEqual(256 * 160, pixels.Length);
            ulong hash = 14695981039346656037UL;
            int lit = 0;
            foreach (Color32 pixel in pixels)
            {
                Assert.AreEqual(255, pixel.a);
                if (pixel.r > 50 || pixel.g > 50 || pixel.b > 50) lit++;
                unchecked { hash = (hash ^ pixel.r) * 1099511628211UL; hash = (hash ^ pixel.g) * 1099511628211UL; hash = (hash ^ pixel.b) * 1099511628211UL; }
            }
            Assert.Greater(lit, 150, "Blank expression " + id);
            Assert.IsTrue(hashes.Add(hash), "Duplicate artwork for expression " + id);
        }
    }
}
