using System;

namespace NavigationSimulation
{
    /// <summary>Bounded PCM queue shared by ROS callbacks and Unity's audio thread.</summary>
    public sealed class AimdkAudioBuffer
    {
        readonly object gate = new object();
        readonly float[] samples;
        int head;
        int count;
        long playbackFrames, lastContentFrame;
        int generation;
        public long RenderedSamples { get; private set; }
        public double RenderedEnergy { get; private set; }
        public int LargestReadBlock { get; private set; }
        public long UnderflowSamples { get; private set; }

        public AimdkAudioBuffer(int capacity)
        {
            if (capacity < 1)
                throw new ArgumentOutOfRangeException(nameof(capacity));
            samples = new float[capacity];
        }

        public int Count { get { lock (gate) return count; } }
        public long LastContentFrame { get { lock (gate) return lastContentFrame; } }

        public int BeginPlayback()
        {
            lock (gate)
            {
                playbackFrames = lastContentFrame = 0;
                return ++generation;
            }
        }

        public void Append(float[] incoming)
        {
            lock (gate)
            {
                if (incoming.Length > samples.Length - count)
                    throw new InvalidOperationException("Audio playback buffer is full.");
                for (int index = 0; index < incoming.Length; index++)
                    samples[(head + count + index) % samples.Length] = incoming[index];
                count += incoming.Length;
            }
        }

        public void Read(float[] output)
        {
            lock (gate) { ReadBlock(output); }
        }

        internal void ReadPlayback(float[] output, int playbackGeneration)
        {
            lock (gate)
            {
                if (playbackGeneration != generation)
                {
                    Array.Clear(output, 0, output.Length);
                    return;
                }
                ReadBlock(output);
            }
        }

        void ReadBlock(float[] output)
        {
            LargestReadBlock = Math.Max(LargestReadBlock, output.Length);
            int available = Math.Min(count, output.Length);
            if (available > 0)
                lastContentFrame = playbackFrames + available;
            playbackFrames += output.Length;
            for (int index = 0; index < available; index++)
            {
                float sample = samples[(head + index) % samples.Length];
                output[index] = sample;
                RenderedEnergy += sample * sample;
            }
            Array.Clear(output, available, output.Length - available);
            head = (head + available) % samples.Length;
            count -= available;
            RenderedSamples += available;
            UnderflowSamples += output.Length - available;
        }

        public void Clear()
        {
            lock (gate) { head = 0; count = 0; generation++; }
        }
    }
}
