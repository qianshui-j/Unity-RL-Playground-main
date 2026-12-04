// Drawing primitives adapted from Unity-Agent-Playground EmotionController (Apache-2.0).
// AimDK ID animations and this independent raster class are specific to this simulator.
using UnityEngine;

namespace NavigationSimulation
{
    public sealed class FaceEmojiRaster
    {
        const int Scale = 4;
        public const int Width = 256, Height = 160;
        public readonly Color32[] Pixels = new Color32[Width * Height];
        static readonly Color Background = new Color(0.012f, 0.017f, 0.022f, 1f);
        static readonly Color Cyan = new Color(0.36f, 0.86f, 0.90f);
        Color foreground;

        public void Draw(byte id, double elapsed)
        {
            Color32 background = Background;
            for (int i = 0; i < Pixels.Length; ++i) Pixels[i] = background;
            foreground = Cyan;
            var clip = FaceEmojiCatalog.Find(id);
            float progress = clip == null ? 0 : Mathf.Clamp01((float)(elapsed / clip.Duration));
            float wave = Mathf.Sin(progress * Mathf.PI * 2);
            switch (id)
            {
                case 1:
                    Eyes(Mathf.Sin(progress * Mathf.PI));
                    Mouth(0, 0);
                    break;
                case 10:
                    Eyes(0, gazeX: wave * 2);
                    Mouth(0.15f, 0);
                    break;
                case 11:
                    Eyes(0.15f, gazeY: wave * 2);
                    Line(8, 34, 22, 35);
                    Line(41, 35, 55, 34);
                    Mouth(0, 0);
                    break;
                case 20:
                    Eyes(0, gazeX: wave * 3);
                    Oval(14 + wave * 3, 24, 5, 5, Background);
                    Oval(49 + wave * 3, 24, 5, 5, Background);
                    Line(9, 24, 19, 24);
                    Line(14, 20, 14, 28);
                    Mouth(0.5f, 0);
                    break;
                case 30:
                    Eyes(0.2f);
                    Mouth(0.8f, 0);
                    Cheeks();
                    break;
                case 31:
                    Arch(14, 24, 8, 2);
                    Oval(49, 24, 10, 11);
                    Mouth(0.8f, 0.15f);
                    break;
                case 32:
                    Star(14, 25, 7);
                    Star(49, 25, 7);
                    Mouth(0.7f, 0);
                    break;
                case 33:
                    Arch(14, 24, 8, 4);
                    Arch(49, 24, 8, 4);
                    Cheeks();
                    Mouth(1, 0.3f);
                    break;
                case 40:
                    Eyes(Mathf.SmoothStep(0, 1, progress));
                    Mouth(0, 0);
                    break;
                case 50:
                    Eyes(1 - Mathf.SmoothStep(0, 1, progress));
                    Mouth(0.25f, 0);
                    break;
                case 60:
                    Eyes(0.75f);
                    Line(8, 31, 22, 31);
                    Line(42, 31, 56, 31);
                    Line(24, 10, 40, 10);
                    Oval(57, 12 + wave, 3, 3);
                    break;
                case 70:
                    foreground = new Color(1, 0.63f + wave * 0.1f, 0.2f);
                    Cross(14, 24, 6);
                    Cross(49, 24, 6);
                    Line(25, 10, 29, 13);
                    Line(29, 13, 33, 9);
                    Line(33, 9, 39, 13);
                    break;
                case 80:
                    Arch(14, 24, 8, -2);
                    Arch(45, 24, 8, -2);
                    Mouth(0, 0.12f + 0.08f * wave, true);
                    Zed(53, 32 + wave, 5);
                    break;
                case 90:
                    Arch(16, 25, 8, 5);
                    Arch(47, 25, 8, 5);
                    Mouth(1, 0.1f + 0.08f * wave);
                    break;
                case 100:
                    Arch(14, 24, 9, 6);
                    Arch(49, 24, 9, 6);
                    Mouth(1.4f, 0.7f);
                    Cheeks();
                    break;
                case 101:
                    Arch(14, 24 + wave, 10, 7);
                    Arch(49, 24 + wave, 10, 7);
                    Mouth(1.2f, 1);
                    Star(31, 33, 3);
                    break;
                case 110:
                    Eyes(0.65f);
                    SadBrows();
                    Mouth(-1, 0);
                    Oval(10, 15 - progress * 5, 4, 7);
                    break;
                case 120:
                    Eyes(0.35f);
                    SadBrows();
                    Mouth(0.25f, 0);
                    break;
                case 130:
                    Eyes(0.1f, tilt: 1);
                    Line(6, 34, 22, 37);
                    Line(42, 32, 56, 32);
                    Line(25, 9, 39, 12);
                    break;
                case 140:
                    Eyes(0, big: true);
                    Oval(14, 24, 5, 6, Background);
                    Oval(49, 24, 5, 6, Background);
                    Mouth(0, 0.7f, true);
                    break;
                case 150:
                    Eyes(0, big: true, gazeY: 1.5f);
                    Oval(11, 27, 3, 3, Color.white);
                    Oval(46, 27, 3, 3, Color.white);
                    SadBrows();
                    Cheeks();
                    Mouth(0.55f, 0);
                    break;
                case 160:
                    Eyes(0.45f);
                    Line(6, 33, 23, 31);
                    Line(40, 31, 57, 33);
                    Line(23, 10, 41, 10);
                    break;
                case 170:
                    Eyes(0.35f, gazeX: 2, gazeY: 2);
                    Line(7, 34, 22, 35);
                    Line(43, 34, 57, 36);
                    Line(24, 10, 35, 10);
                    for (int i = 0; i < 3; i++) Oval(43 + i * 6, 8, 2, 2 + ((int)(progress * 3) == i ? 1 : 0));
                    break;
                case 180:
                    AngryBrows();
                    Eyes(0.85f);
                    Mouth(-0.6f, 0);
                    break;
                case 190:
                    foreground = new Color(1, 0.4f, 0.3f);
                    AngryBrows();
                    Eyes(0.9f);
                    Mouth(-0.85f, 0.6f + wave * 0.2f);
                    Line(29, 33, 35, 33);
                    Line(32, 30, 32, 37);
                    break;
                case 200:
                    Heart(16, 26);
                    Heart(47, 26);
                    Mouth(1, 0);
                    break;
                case 210:
                    foreground = new Color(1, 0.52f, 0.72f);
                    Heart(16, 26);
                    Heart(47, 26);
                    Mouth(1, 0.5f);
                    Star(32, 34, 3 + 0.5f * wave);
                    break;
                case 220:
                    Eyes(0.35f);
                    Battery(progress);
                    break;
                default:
                    float blinkTime = (float)(elapsed % 4.6);
                    Eyes(blinkTime > 4.42f ? Mathf.Sin((blinkTime - 4.42f) / 0.18f * Mathf.PI) : 0);
                    Mouth(0, 0);
                    break;
            }
        }

        void Eyes(float squint, int tilt = 0, bool big = false, float gazeX = 0, float gazeY = 0)
        {
            float width = big ? 14 : 10;
            float height = Mathf.Max(1, (big ? 12 : 11) * (1 - squint * 0.9f));
            Oval(14 + gazeX, 24 + gazeY + tilt * 2, width, height);
            Oval(49 + gazeX, 24 + gazeY, width, height);
        }

        void SadBrows()
        {
            Line(7, 29, 23, 34);
            Line(40, 34, 56, 29);
        }

        void AngryBrows()
        {
            Line(6, 35, 24, 27);
            Line(39, 27, 57, 35);
        }

        void Cheeks()
        {
            Oval(6, 16, 6, 2.5f, new Color(1, 0.55f, 0.63f));
            Oval(57, 16, 6, 2.5f, new Color(1, 0.55f, 0.63f));
        }

        void Mouth(float curve, float open, bool round = false)
        {
            if (round)
            {
                float h = 4 + open * 7;
                Oval(32, 10, 8, h);
                Oval(32, 10, 4, h - 3, Background);
                return;
            }
            float openHeight = open * (curve > 0 ? 4 : 6);
            for (int dx = -12; dx < 12; ++dx)
            {
                float t = dx / 12f, next = (dx + 1f) / 12;
                Stroke(new Vector2(32 + dx, 10 - curve * 4 * (1 - t * t) - openHeight * 0.5f),
                    new Vector2(33 + dx, 10 - curve * 4 * (1 - next * next) - openHeight * 0.5f),
                    0.8f + openHeight * 0.5f);
            }
        }

        void Arch(float x, float y, int radius, float height)
        {
            for (int dx = -radius; dx < radius; ++dx)
            {
                float t = dx / (float)radius, next = (dx + 1f) / radius;
                Stroke(new Vector2(x + dx, y + height * (1 - t * t)),
                    new Vector2(x + dx + 1, y + height * (1 - next * next)), 1);
            }
        }

        void Line(float x0, float y0, float x1, float y1)
        {
            Stroke(new Vector2(x0, y0), new Vector2(x1, y1), 1.1f);
        }

        void Cross(float x, float y, float radius)
        {
            Line(x - radius, y - radius, x + radius, y + radius);
            Line(x - radius, y + radius, x + radius, y - radius);
        }

        void Star(float x, float y, float radius)
        {
            Vector2 previous = new Vector2(x, y + radius);
            for (int i = 1; i <= 10; ++i)
            {
                float angle = i * Mathf.PI / 5;
                float r = i % 2 == 0 ? radius : radius * 0.45f;
                Vector2 next = new Vector2(x + Mathf.Sin(angle) * r, y + Mathf.Cos(angle) * r);
                Stroke(previous, next, 0.9f);
                previous = next;
            }
        }

        void Zed(float x, float y, float size)
        {
            Line(x, y, x + size, y);
            Line(x + size, y, x, y - size);
            Line(x, y - size, x + size, y - size);
        }

        void Battery(float progress)
        {
            Line(20, 5, 43, 5); Line(20, 14, 43, 14);
            Line(20, 5, 20, 14); Line(43, 5, 43, 14);
            Line(45, 8, 45, 11);
            int count = 1 + Mathf.Min(3, (int)(progress * 4));
            for (int i = 0; i < count; i++) Line(24 + i * 5, 8, 24 + i * 5, 11);
        }

        void Oval(float cx, float cy, float width, float height, Color? color = null)
        {
            if (width <= 0 || height <= 0) return;
            for (int x = Mathf.FloorToInt((cx - width / 2 - 1) * Scale); x <= (cx + width / 2 + 1) * Scale; x++)
                for (int y = Mathf.FloorToInt((cy - height / 2 - 1) * Scale); y <= (cy + height / 2 + 1) * Scale; y++)
                {
                    float dx = (x + 0.5f) / Scale - cx, dy = (y + 0.5f) / Scale - cy;
                    float distance = (Mathf.Sqrt(dx * dx * 4 / (width * width) +
                        dy * dy * 4 / (height * height)) - 1) * Mathf.Min(width, height) * 0.5f;
                    Blend(x, y, color ?? foreground, Mathf.Clamp01(0.5f - distance * Scale));
                }
        }

        void Heart(float cx, float cy)
        {
            for (int x = (int)((cx - 9) * Scale); x <= (cx + 9) * Scale; x++)
                for (int y = (int)((cy - 7) * Scale); y <= (cy + 8) * Scale; y++)
                {
                    float dx = ((x + 0.5f) / Scale - cx) / 7, dy = ((y + 0.5f) / Scale - cy) / 6;
                    float a = dx * dx + dy * dy - 1;
                    float f = a * a * a - dx * dx * dy * dy * dy;
                    float gx = 6 * dx * a * a - 2 * dx * dy * dy * dy;
                    float gy = 6 * dy * a * a - 3 * dx * dx * dy * dy;
                    float distance = f / Mathf.Max(0.01f, Mathf.Sqrt(gx * gx + gy * gy)) * 6;
                    Blend(x, y, foreground, Mathf.Clamp01(0.5f - distance * Scale));
                }
        }

        void Stroke(Vector2 a, Vector2 b, float radius)
        {
            Vector2 ab = b - a;
            for (int x = Mathf.FloorToInt((Mathf.Min(a.x, b.x) - radius - 1) * Scale);
                 x <= Mathf.CeilToInt((Mathf.Max(a.x, b.x) + radius + 1) * Scale); x++)
                for (int y = Mathf.FloorToInt((Mathf.Min(a.y, b.y) - radius - 1) * Scale);
                     y <= Mathf.CeilToInt((Mathf.Max(a.y, b.y) + radius + 1) * Scale); y++)
                {
                    Vector2 point = new Vector2((x + 0.5f) / Scale, (y + 0.5f) / Scale);
                    float t = Mathf.Clamp01(Vector2.Dot(point - a, ab) / Mathf.Max(0.0001f, ab.sqrMagnitude));
                    float distance = Vector2.Distance(point, a + ab * t) - radius;
                    Blend(x, y, foreground, Mathf.Clamp01(0.5f - distance * Scale));
                }
        }

        void Blend(int x, int y, Color color, float coverage)
        {
            if (x < 0 || x >= Width || y < 0 || y >= Height || coverage <= 0) return;
            int index = (Height - 1 - y) * Width + x;
            Pixels[index] = Color.Lerp(Pixels[index], color, coverage);
        }
    }
}
