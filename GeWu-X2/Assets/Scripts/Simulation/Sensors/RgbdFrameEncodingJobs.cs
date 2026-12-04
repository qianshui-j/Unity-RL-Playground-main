using System;
using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Mathematics;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Owns one frame's buffers until both encoding jobs have completed.</summary>
    internal sealed class RgbdFrameEncodingJobs : IDisposable
    {
        private readonly int rgbWidth;
        private readonly int rgbHeight;
        private readonly int depthWidth;
        private readonly int depthHeight;
        private NativeArray<Color32> rgbPixels;
        private NativeArray<float> depthPixels;
        private NativeArray<byte> rgbBytes;
        private NativeArray<byte> depthBytes;
        private NativeArray<DepthRowStatistics> depthRows;
        private JobHandle rgbJob;
        private JobHandle depthJob;
        private bool rgbScheduled;
        private bool depthScheduled;
        private bool disposed;

        public RgbdFrameEncodingJobs(int rgbWidth, int rgbHeight, int depthWidth, int depthHeight)
        {
            if (rgbWidth <= 0 || rgbHeight <= 0 || depthWidth <= 0 || depthHeight <= 0)
                throw new ArgumentOutOfRangeException(nameof(rgbWidth), "Image dimensions must be positive.");
            this.rgbWidth = rgbWidth;
            this.rgbHeight = rgbHeight;
            this.depthWidth = depthWidth;
            this.depthHeight = depthHeight;
            try
            {
                rgbPixels = new NativeArray<Color32>(checked(rgbWidth * rgbHeight), Allocator.Persistent);
                depthPixels = new NativeArray<float>(checked(depthWidth * depthHeight), Allocator.Persistent);
                rgbBytes = new NativeArray<byte>(checked(rgbPixels.Length * 3), Allocator.Persistent);
                depthBytes = new NativeArray<byte>(checked(depthPixels.Length * 2), Allocator.Persistent);
                depthRows = new NativeArray<DepthRowStatistics>(depthHeight, Allocator.Persistent);
            }
            catch
            {
                Dispose();
                throw;
            }
        }

        public bool IsCompleted => rgbJob.IsCompleted && depthJob.IsCompleted;

        public void ScheduleRgb(NativeArray<Color32> pixels)
        {
            ThrowIfDisposed();
            if (rgbScheduled)
                throw new InvalidOperationException("RGB buffer still belongs to the previous frame.");
            // GPU readback data expires after its callback; jobs only read this owned copy.
            rgbPixels.CopyFrom(pixels);
            rgbJob = new EncodeRgb
            {
                Pixels = rgbPixels, Bytes = rgbBytes, Width = rgbWidth, Height = rgbHeight
            }.Schedule(rgbHeight, 1);
            rgbScheduled = true;
            JobHandle.ScheduleBatchedJobs();
        }

        public void ScheduleDepth(NativeArray<float> pixels, float minimumRange, float maximumRange)
        {
            ThrowIfDisposed();
            if (depthScheduled)
                throw new InvalidOperationException("Depth buffer still belongs to the previous frame.");
            depthPixels.CopyFrom(pixels);
            depthJob = new EncodeDepth
            {
                Pixels = depthPixels, Bytes = depthBytes, Rows = depthRows,
                Width = depthWidth, Height = depthHeight,
                MinimumRange = minimumRange, MaximumRange = maximumRange
            }.Schedule(depthHeight, 1);
            depthScheduled = true;
            JobHandle.ScheduleBatchedJobs();
        }

        public AimdkRgbdCameraPublisher.Capture ReadCompleted()
        {
            ThrowIfDisposed();
            if (!rgbScheduled || !depthScheduled || !IsCompleted)
                throw new InvalidOperationException("Both image jobs must finish before reading the frame.");
            Complete();
            var capture = new AimdkRgbdCameraPublisher.Capture
            {
                rgb = rgbBytes.ToArray(),
                depthMillimeters = depthBytes.ToArray(),
                minimumDepthMillimeters = ushort.MaxValue
            };
            for (int row = 0; row < depthRows.Length; row++)
            {
                DepthRowStatistics statistics = depthRows[row];
                capture.validDepthPixels += statistics.Count;
                capture.minimumDepthMillimeters = Math.Min(capture.minimumDepthMillimeters, statistics.Minimum);
                capture.maximumDepthMillimeters = Math.Max(capture.maximumDepthMillimeters, statistics.Maximum);
            }
            if (capture.validDepthPixels == 0)
                capture.minimumDepthMillimeters = 0;
            return capture;
        }

        public void Complete()
        {
            rgbJob.Complete();
            depthJob.Complete();
        }

        public void Reset()
        {
            ThrowIfDisposed();
            Complete();
            rgbScheduled = false;
            depthScheduled = false;
        }

        public void Dispose()
        {
            if (disposed) return;
            Complete();
            if (rgbPixels.IsCreated) rgbPixels.Dispose();
            if (depthPixels.IsCreated) depthPixels.Dispose();
            if (rgbBytes.IsCreated) rgbBytes.Dispose();
            if (depthBytes.IsCreated) depthBytes.Dispose();
            if (depthRows.IsCreated) depthRows.Dispose();
            disposed = true;
        }

        private void ThrowIfDisposed()
        {
            if (disposed) throw new ObjectDisposedException(nameof(RgbdFrameEncodingJobs));
        }

        private struct DepthRowStatistics
        {
            public int Count;
            public ushort Minimum;
            public ushort Maximum;
        }

        [BurstCompile(FloatMode = FloatMode.Strict)]
        private struct EncodeRgb : IJobParallelFor
        {
            [ReadOnly] public NativeArray<Color32> Pixels;
            // Each iteration owns a disjoint, complete output row.
            [WriteOnly, NativeDisableParallelForRestriction] public NativeArray<byte> Bytes;
            public int Width;
            public int Height;

            public void Execute(int row)
            {
                int source = (Height - 1 - row) * Width;
                int destination = row * Width * 3;
                for (int x = 0; x < Width; x++)
                {
                    Color32 pixel = Pixels[source + x];
                    Bytes[destination++] = pixel.r;
                    Bytes[destination++] = pixel.g;
                    Bytes[destination++] = pixel.b;
                }
            }
        }

        [BurstCompile(FloatMode = FloatMode.Strict)]
        private struct EncodeDepth : IJobParallelFor
        {
            [ReadOnly] public NativeArray<float> Pixels;
            [WriteOnly, NativeDisableParallelForRestriction] public NativeArray<byte> Bytes;
            [WriteOnly] public NativeArray<DepthRowStatistics> Rows;
            public int Width;
            public int Height;
            public float MinimumRange;
            public float MaximumRange;

            public void Execute(int row)
            {
                int source = (Height - 1 - row) * Width;
                int destination = row * Width * 2;
                var statistics = new DepthRowStatistics { Minimum = ushort.MaxValue };
                for (int x = 0; x < Width; x++)
                {
                    float meters = Pixels[source + x];
                    ushort millimeters = 0;
                    if (math.isfinite(meters) && meters >= MinimumRange && meters <= MaximumRange)
                    {
                        millimeters = (ushort)math.clamp((int)math.round(meters * 1000f), 1, ushort.MaxValue);
                        statistics.Count++;
                        statistics.Minimum = (ushort)math.min((int)statistics.Minimum, (int)millimeters);
                        statistics.Maximum = (ushort)math.max((int)statistics.Maximum, (int)millimeters);
                    }
                    Bytes[destination++] = (byte)(millimeters & 0xff);
                    Bytes[destination++] = (byte)(millimeters >> 8);
                }
                Rows[row] = statistics;
            }
        }
    }
}
