using System;
using System.Reflection;
using NUnit.Framework;
using Unity.Collections;
using UnityEngine;

public class RgbdFrameEncodingTests
{
    private sealed class Encoder : IDisposable
    {
        private readonly object instance;
        private readonly Type type = Type.GetType(
            "NavigationSimulation.RgbdFrameEncodingJobs, Assembly-CSharp", true);

        public Encoder(int rgbWidth, int rgbHeight, int depthWidth, int depthHeight)
        {
            instance = Activator.CreateInstance(type, rgbWidth, rgbHeight, depthWidth, depthHeight);
        }

        public object Call(string method, params object[] arguments) =>
            type.GetMethod(method).Invoke(instance, arguments);

        public void Dispose() => ((IDisposable)instance).Dispose();
    }

    private static T Field<T>(object frame, string name) =>
        (T)frame.GetType().GetField(name).GetValue(frame);

    [Test]
    public void EncodesIndependentRgbAndDepthDimensionsWithOriginalByteSemantics()
    {
        var colors = new[]
        {
            new Color32(1, 2, 3, 4), new Color32(5, 6, 7, 8), new Color32(9, 10, 11, 12),
            new Color32(13, 14, 15, 16), new Color32(17, 18, 19, 20), new Color32(21, 22, 23, 24)
        };
        var meters = new[]
        {
            float.NaN, float.PositiveInfinity, float.NegativeInfinity, -1f,
            0f, .0001f, .1f, 10f,
            10.001f, .0005f, .0015f, .0025f,
            .0035f, 1.2345f, 1.2355f, 9.999f
        };
        using (var encoder = new Encoder(3, 2, 4, 4))
        using (var rgb = new NativeArray<Color32>(colors, Allocator.TempJob))
        using (var depth = new NativeArray<float>(meters, Allocator.TempJob))
        {
            encoder.Call("ScheduleRgb", rgb);
            encoder.Call("ScheduleDepth", depth, 0f, 10f);
            encoder.Call("Complete");
            object frame = encoder.Call("ReadCompleted");
            CollectionAssert.AreEqual(new byte[]
            {
                13, 14, 15, 17, 18, 19, 21, 22, 23,
                1, 2, 3, 5, 6, 7, 9, 10, 11
            }, Field<byte[]>(frame, "rgb"));

            // Compare against the existing synchronous implementation, including half-to-even rounding.
            Type publisher = Type.GetType("NavigationSimulation.AimdkRgbdCameraPublisher, Assembly-CSharp", true);
            MethodInfo reference = publisher.GetMethod("EncodeTopDownDepth",
                BindingFlags.Static | BindingFlags.NonPublic, null,
                new[] { typeof(NativeArray<float>), typeof(int), typeof(int), typeof(float), typeof(float),
                    typeof(int).MakeByRefType(), typeof(ushort).MakeByRefType(), typeof(ushort).MakeByRefType() }, null);
            object[] arguments = { depth, 4, 4, 0f, 10f, 0, (ushort)0, (ushort)0 };
            byte[] expected = (byte[])reference.Invoke(null, arguments);
            CollectionAssert.AreEqual(expected, Field<byte[]>(frame, "depthMillimeters"));
            Assert.That(Field<int>(frame, "validDepthPixels"), Is.EqualTo(arguments[5]));
            Assert.That(Field<ushort>(frame, "minimumDepthMillimeters"), Is.EqualTo(arguments[6]));
            Assert.That(Field<ushort>(frame, "maximumDepthMillimeters"), Is.EqualTo(arguments[7]));
        }
    }

    [Test]
    public void ReadbackInputsCanExpireAfterSchedulingAndSlotsCanBeReused()
    {
        using (var first = new Encoder(2, 2, 2, 2))
        using (var second = new Encoder(2, 2, 2, 2))
        {
            for (int iteration = 0; iteration < 8; iteration++)
            {
                var rgb = new NativeArray<Color32>(4, Allocator.TempJob);
                var depth = new NativeArray<float>(4, Allocator.TempJob);
                try
                {
                    for (int i = 0; i < 4; i++)
                    {
                        rgb[i] = new Color32((byte)iteration, 2, 3, 255);
                        depth[i] = iteration + 1;
                    }
                    first.Call("ScheduleRgb", rgb);
                    first.Call("ScheduleDepth", depth, .1f, 10f);
                    second.Call("ScheduleDepth", depth, .1f, 10f);
                    second.Call("ScheduleRgb", rgb);
                    rgb[0] = new Color32(255, 255, 255, 255);
                    depth[0] = float.NaN;
                }
                finally
                {
                    rgb.Dispose();
                    depth.Dispose();
                }
                foreach (Encoder encoder in new[] { first, second })
                {
                    encoder.Call("Complete");
                    object frame = encoder.Call("ReadCompleted");
                    Assert.That(Field<byte[]>(frame, "rgb")[6], Is.EqualTo(iteration));
                    Assert.That(Field<int>(frame, "validDepthPixels"), Is.EqualTo(4));
                    Assert.That(Field<ushort>(frame, "minimumDepthMillimeters"), Is.EqualTo((iteration + 1) * 1000));
                    encoder.Call("Reset");
                }
            }
        }
    }

    [Test]
    public void EmptyDepthHasZeroStatisticsAndPartialFrameCannotBeRead()
    {
        using (var encoder = new Encoder(1, 1, 1, 1))
        using (var rgb = new NativeArray<Color32>(1, Allocator.TempJob))
        using (var depth = new NativeArray<float>(new[] { float.NaN }, Allocator.TempJob))
        {
            encoder.Call("ScheduleRgb", rgb);
            Assert.That(Assert.Throws<TargetInvocationException>(() => encoder.Call("ReadCompleted")).InnerException,
                Is.TypeOf<InvalidOperationException>());
            encoder.Call("ScheduleDepth", depth, .1f, 10f);
            encoder.Call("Complete");
            object frame = encoder.Call("ReadCompleted");
            CollectionAssert.AreEqual(new byte[] { 0, 0 }, Field<byte[]>(frame, "depthMillimeters"));
            Assert.That(Field<int>(frame, "validDepthPixels"), Is.Zero);
            Assert.That(Field<ushort>(frame, "minimumDepthMillimeters"), Is.Zero);
            Assert.That(Field<ushort>(frame, "maximumDepthMillimeters"), Is.Zero);
        }
    }

    [Test]
    public void DisposalCompletesInFlightWorkAndIsIdempotent()
    {
        var encoder = new Encoder(640, 360, 640, 400);
        try
        {
            using (var rgb = new NativeArray<Color32>(640 * 360, Allocator.TempJob))
                encoder.Call("ScheduleRgb", rgb);
            encoder.Dispose();
            encoder.Dispose();
            Assert.That(Assert.Throws<TargetInvocationException>(() => encoder.Call("Reset")).InnerException,
                Is.TypeOf<ObjectDisposedException>());
        }
        finally { encoder.Dispose(); }
    }
}
