using UnityEngine;
using UnityEngine.UI;

namespace NavigationSimulation
{
    /// <summary>A horizontal color blend that preserves the image's rounded alpha mask.</summary>
    public sealed class CompetitionUiGradient : BaseMeshEffect
    {
        public Color left = Color.white;
        public Color right = Color.white;

        public override void ModifyMesh(VertexHelper mesh)
        {
            if (!IsActive())
                return;
            Rect rect = graphic.rectTransform.rect;
            UIVertex vertex = new UIVertex();
            for (int i = 0; i < mesh.currentVertCount; i++)
            {
                mesh.PopulateUIVertex(ref vertex, i);
                Color tint = Color.Lerp(left, right,
                    Mathf.InverseLerp(rect.xMin, rect.xMax, vertex.position.x));
                vertex.color = (Color)vertex.color * tint;
                mesh.SetUIVertex(vertex, i);
            }
        }
    }
}
