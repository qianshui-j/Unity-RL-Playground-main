using System;

namespace NavigationSimulation
{
    // Playback arbitration uses a caller-supplied monotonic clock, independent of physics speed.
    public sealed class FaceEmojiPlayback
    {
        public const byte Once = 1, Loop = 2;
        public const byte Idle = 0, Running = 2, Finished = 3, Stopped = 4;
        public const int MaximumGroupSize = 128;
        byte[] ids = Array.Empty<byte>();
        double startedAt, totalDuration;
        long occurrence;

        public byte CurrentId { get; private set; }
        public byte Mode { get; private set; }
        public int Priority { get; private set; }
        public byte Status { get; private set; }
        public string TraceId { get; private set; } = "";
        public double ItemElapsed { get; private set; }
        public double RemainingMilliseconds { get; private set; }
        public bool IsPlaying => Status == Running;
        public byte[] CopyIds() => (byte[])ids.Clone();

        public bool Stop()
        {
            if (!IsPlaying) return false;
            Status = Stopped;
            RemainingMilliseconds = 0;
            return true;
        }

        public bool TryPlay(byte[] requestedIds, byte mode, int priority, string traceId,
            double now, out string error)
        {
            error = "";
            if (requestedIds == null || requestedIds.Length == 0 || requestedIds.Length > MaximumGroupSize)
                error = "emotion_ids must contain 1..128 entries.";
            else if (mode != Once && mode != Loop)
                error = "mode must be 1 (once) or 2 (loop).";
            else
                foreach (byte id in requestedIds)
                    if (FaceEmojiCatalog.Find(id) == null)
                    {
                        error = "Unknown emotion_id: " + id;
                        break;
                    }
            if (error.Length != 0) return false;
            if (IsPlaying && priority < Priority)
            {
                error = $"Ignored: priority {priority} is lower than active priority {Priority}.";
                return false;
            }

            ids = (byte[])requestedIds.Clone();
            Mode = mode;
            Priority = priority;
            TraceId = traceId ?? "";
            startedAt = now;
            totalDuration = 0;
            foreach (byte id in ids) totalDuration += FaceEmojiCatalog.Find(id).Duration;
            occurrence = 0;
            CurrentId = ids[0];
            ItemElapsed = 0;
            RemainingMilliseconds = FaceEmojiCatalog.Find(CurrentId).Duration * 1000;
            Status = Running;
            return true;
        }

        public bool Advance(double now)
        {
            if (!IsPlaying) return false;
            double elapsed = Math.Max(0, now - startedAt);
            if (Mode == Once && elapsed >= totalDuration)
            {
                CurrentId = ids[ids.Length - 1];
                ItemElapsed = FaceEmojiCatalog.Find(CurrentId).Duration;
                RemainingMilliseconds = 0;
                Status = Finished;
                return true;
            }

            long cycle = Mode == Loop ? (long)Math.Floor(elapsed / totalDuration) : 0;
            double position = Mode == Loop ? elapsed % totalDuration : elapsed;
            int index = 0;
            while (index < ids.Length - 1 && position >= FaceEmojiCatalog.Find(ids[index]).Duration)
            {
                position -= FaceEmojiCatalog.Find(ids[index]).Duration;
                index++;
            }
            long nextOccurrence = cycle * ids.Length + index;
            bool changed = nextOccurrence != occurrence;
            occurrence = nextOccurrence;
            CurrentId = ids[index];
            ItemElapsed = position;
            RemainingMilliseconds = Math.Max(0, FaceEmojiCatalog.Find(CurrentId).Duration - position) * 1000;
            return changed;
        }
    }
}
