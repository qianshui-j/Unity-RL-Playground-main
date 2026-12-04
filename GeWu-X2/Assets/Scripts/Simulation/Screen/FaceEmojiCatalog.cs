using System;
using System.Collections.Generic;

namespace NavigationSimulation
{
    public static class FaceEmojiCatalog
    {
        public sealed class Clip
        {
            public readonly byte Id;
            public readonly string Name;
            public readonly double Duration;
            public string Path => "procedural://x02/emoji/" + Id;

            internal Clip(byte id, string name, double duration)
            {
                Id = id;
                Name = name;
                Duration = duration;
            }
        }

        // AimDK IDs; durations belong to these Unity animations, not the robot's videos.
        static readonly Clip[] clips =
        {
            new Clip(1, "眨眼", 1),
            new Clip(10, "平静·眼睛变化1", 3),
            new Clip(11, "平静·眼睛变化2", 3),
            new Clip(20, "平静·游戏", 3),
            new Clip(30, "卖萌·微笑", 2.5),
            new Clip(31, "卖萌·眨单眼", 2.5),
            new Clip(32, "卖萌·星星眼", 2.5),
            new Clip(33, "卖萌·脸颊", 2.5),
            new Clip(40, "闭上眼", 1),
            new Clip(50, "睁开眼", 1),
            new Clip(60, "无聊", 3),
            new Clip(70, "异常", 2),
            new Clip(80, "睡着", 4),
            new Clip(90, "快乐", 3),
            new Clip(100, "加倍开心", 3),
            new Clip(101, "狂喜", 3),
            new Clip(110, "悲伤", 3),
            new Clip(120, "同情", 3),
            new Clip(130, "疑惑", 3),
            new Clip(140, "震惊", 2.5),
            new Clip(150, "撒娇", 3),
            new Clip(160, "严肃", 3),
            new Clip(170, "思考", 3),
            new Clip(180, "愤怒", 2.5),
            new Clip(190, "加倍愤怒", 2.5),
            new Clip(200, "崇拜", 3),
            new Clip(210, "加倍崇拜", 3),
            new Clip(220, "充电", 4)
        };

        public static IReadOnlyList<Clip> Clips { get; } = Array.AsReadOnly(clips);

        public static Clip Find(byte id)
        {
            foreach (Clip clip in clips)
                if (clip.Id == id) return clip;
            return null;
        }
    }
}
