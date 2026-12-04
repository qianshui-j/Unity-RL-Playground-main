// Adapted from Unity-Agent-Playground EmotionScreenSurface (Apache-2.0).
// See NOTICE.md in this directory for provenance and modifications.
using System.Collections.Generic;
using UnityEngine;

namespace NavigationSimulation
{
    internal static class FaceEmojiSurface
    {
        const int Columns = 24, Rows = 16;
        const float Clearance = 0.0012f;

        struct Triangle
        {
            public Vector3 A, B, C;
            public float MinX, MaxX, MinY, MaxY, Denominator;
        }

        public static Mesh Create(Transform head, Transform screen, Vector2 size)
        {
            var surface = ReadHeadSurface(head, screen);
            if (surface.Count == 0)
                throw new System.InvalidOperationException("Expression display requires readable head Visuals meshes.");
            var vertices = new Vector3[(Columns + 1) * (Rows + 1)];
            var uv = new Vector2[vertices.Length];
            var indices = new int[Columns * Rows * 6];
            const float radius = 0.014f;
            for (int row = 0; row <= Rows; row++)
            {
                float y = row / (float)Rows - 0.5f;
                float cornerY = Mathf.Max(0f, Mathf.Abs(y * size.y) - (size.y * 0.5f - radius));
                float halfWidth = size.x * 0.5f - radius +
                                  Mathf.Sqrt(Mathf.Max(0f, radius * radius - cornerY * cornerY));
                for (int column = 0; column <= Columns; column++)
                {
                    float x = (column / (float)Columns * 2f - 1f) * halfWidth / size.x;
                    int index = row * (Columns + 1) + column;
                    vertices[index] = new Vector3(x, y, FrontSurfaceDepth(surface, x, y));
                    uv[index] = new Vector2(x + 0.5f, y + 0.5f);
                    if (row == Rows || column == Columns) continue;
                    int triangle = (row * Columns + column) * 6;
                    indices[triangle] = index;
                    indices[triangle + 1] = index + Columns + 1;
                    indices[triangle + 2] = index + 1;
                    indices[triangle + 3] = index + 1;
                    indices[triangle + 4] = index + Columns + 1;
                    indices[triangle + 5] = index + Columns + 2;
                }
            }
            var mesh = new Mesh { name = "AimDK fitted expression display", vertices = vertices, uv = uv, triangles = indices };
            mesh.RecalculateNormals();
            mesh.RecalculateBounds();
            return mesh;
        }

        static List<Triangle> ReadHeadSurface(Transform head, Transform screen)
        {
            var result = new List<Triangle>();
            var visuals = head.Find("Visuals");
            if (visuals == null) return result;
            foreach (var filter in visuals.GetComponentsInChildren<MeshFilter>())
            {
                var mesh = filter.sharedMesh;
                if (mesh == null || !mesh.isReadable) continue;
                var matrix = screen.worldToLocalMatrix * filter.transform.localToWorldMatrix;
                var vertices = mesh.vertices;
                for (int i = 0; i < vertices.Length; i++) vertices[i] = matrix.MultiplyPoint3x4(vertices[i]);
                var indices = mesh.triangles;
                for (int i = 0; i < indices.Length; i += 3)
                {
                    var a = vertices[indices[i]];
                    var b = vertices[indices[i + 1]];
                    var c = vertices[indices[i + 2]];
                    float denominator = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
                    if (Mathf.Abs(denominator) < 1e-8f) continue;
                    var triangle = new Triangle
                    {
                        A = a, B = b, C = c, Denominator = denominator,
                        MinX = Mathf.Min(a.x, b.x, c.x), MaxX = Mathf.Max(a.x, b.x, c.x),
                        MinY = Mathf.Min(a.y, b.y, c.y), MaxY = Mathf.Max(a.y, b.y, c.y)
                    };
                    if (triangle.MaxX >= -0.5f && triangle.MinX <= 0.5f &&
                        triangle.MaxY >= -0.5f && triangle.MinY <= 0.5f)
                        result.Add(triangle);
                }
            }
            return result;
        }

        static float FrontSurfaceDepth(List<Triangle> surface, float x, float y)
        {
            float depth = float.PositiveInfinity;
            foreach (var t in surface)
            {
                if (x < t.MinX || x > t.MaxX || y < t.MinY || y > t.MaxY) continue;
                float a = ((t.B.y - t.C.y) * (x - t.C.x) + (t.C.x - t.B.x) * (y - t.C.y)) / t.Denominator;
                float b = ((t.C.y - t.A.y) * (x - t.C.x) + (t.A.x - t.C.x) * (y - t.C.y)) / t.Denominator;
                if (a < -0.0001f || b < -0.0001f || a + b > 1.0001f) continue;
                depth = Mathf.Min(depth, a * t.A.z + b * t.B.z + (1f - a - b) * t.C.z);
            }
            if (float.IsPositiveInfinity(depth))
                throw new System.InvalidOperationException("Expression display extends outside the head shell.");
            return depth - Clearance;
        }
    }
}
