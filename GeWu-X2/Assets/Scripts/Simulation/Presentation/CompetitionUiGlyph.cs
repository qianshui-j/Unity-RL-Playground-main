using UnityEngine;
using UnityEngine.UI;

namespace NavigationSimulation
{
    /// <summary>Offline Lucide icons; sources and license are retained with the distribution.</summary>
    [RequireComponent(typeof(CanvasRenderer))]
    public sealed class CompetitionUiGlyph : MaskableGraphic
    {
        // Atlas order is recorded in Tools/Presentation/Lucide/manifest.json.
        // Keep the existing values stable for serialized components.
        public enum Symbol
        {
            Robot, Cup, Bottle, MedicineBox, Milk, Overview, Follow, Top,
            Grasp, Play, Pause, Reset, Settings, History, Check, Close,
            Minimize, Maximize, Restore, Spinner, Fullscreen, ExitFullscreen
        }

        public Symbol symbol;
        static Texture2D atlas;
        public override Texture mainTexture
        {
            get
            {
                if (atlas == null) atlas = Resources.Load<Texture2D>("OperatorUi/LucideAtlas");
                return atlas != null ? atlas : s_WhiteTexture;
            }
        }

        protected override void OnPopulateMesh(VertexHelper mesh)
        {
            mesh.Clear();
            if (mainTexture == s_WhiteTexture) return;
            const int columns = 8, rows = 4;
            int index = (int)symbol;
            float u = index % columns / (float)columns;
            float v = 1f - (index / columns + 1f) / rows;
            Rect rect = GetPixelAdjustedRect();
            float size = Mathf.Min(rect.width, rect.height);
            Vector2 min = rect.center - Vector2.one * size * .5f;
            Vector2 max = min + Vector2.one * size;
            mesh.AddVert(new Vector3(min.x, min.y), color, new Vector2(u, v));
            mesh.AddVert(new Vector3(min.x, max.y), color, new Vector2(u, v + 1f / rows));
            mesh.AddVert(new Vector3(max.x, max.y), color, new Vector2(u + 1f / columns, v + 1f / rows));
            mesh.AddVert(new Vector3(max.x, min.y), color, new Vector2(u + 1f / columns, v));
            mesh.AddTriangle(0, 1, 2);
            mesh.AddTriangle(2, 3, 0);
        }
    }
}
