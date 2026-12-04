using System;
using UnityEngine;
using UnityEngine.Rendering;

namespace NavigationSimulation
{
    public sealed class FaceEmojiDisplay : MonoBehaviour
    {
        public Transform head;
        public Shader displayShader;
        readonly FaceEmojiRaster raster = new FaceEmojiRaster();
        GameObject screen;
        Mesh mesh;
        Material material;
        Texture2D texture;
        double nextFrame;
        bool initializationRequested;

        public bool Ready => screen != null && texture != null && isActiveAndEnabled;
        public string Error { get; private set; } = "";
        public long RenderCount { get; private set; }
        public int VertexCount => mesh != null ? mesh.vertexCount : 0;
        public Color32[] Pixels => raster.Pixels;
        public GameObject Screen => screen;
        public Texture2D Texture => texture;

        public bool Initialize()
        {
            initializationRequested = true;
            if (!isActiveAndEnabled)
            {
                Error = "Expression display is disabled.";
                return false;
            }
            if (Ready) return true;
            try
            {
                if (head == null || displayShader == null)
                    throw new InvalidOperationException("AimDK expression head/shader is not configured.");
                if (screen != null) return false;
                screen = new GameObject("AimdkExpressionScreen");
                screen.transform.SetParent(head, false);
                screen.transform.localPosition = new Vector3(0, 0.006f, 0.078f);
                screen.transform.localRotation = Quaternion.Euler(0, 180, 180);
                Vector3 scale = head.lossyScale;
                var size = new Vector2(0.118f, 0.074f);
                screen.transform.localScale = new Vector3(
                    size.x / Mathf.Max(Mathf.Abs(scale.x), 0.0001f),
                    size.y / Mathf.Max(Mathf.Abs(scale.y), 0.0001f),
                    1 / Mathf.Max(Mathf.Abs(scale.z), 0.0001f));
                mesh = FaceEmojiSurface.Create(head, screen.transform, size);
                screen.AddComponent<MeshFilter>().sharedMesh = mesh;
                texture = new Texture2D(FaceEmojiRaster.Width, FaceEmojiRaster.Height, TextureFormat.RGBA32, false)
                {
                    name = "AimDK procedural expression",
                    filterMode = FilterMode.Bilinear,
                    wrapMode = TextureWrapMode.Clamp
                };
                material = new Material(displayShader) { mainTexture = texture };
                MeshRenderer renderer = screen.AddComponent<MeshRenderer>();
                renderer.sharedMaterial = material;
                renderer.shadowCastingMode = ShadowCastingMode.Off;
                renderer.receiveShadows = false;
                Error = "";
                Draw(0, 0, true);
                return true;
            }
            catch (Exception error)
            {
                Error = error.Message;
                ReleaseResources();
                Debug.LogError("AimDK expression display: " + Error, this);
                return false;
            }
        }

        public void Draw(byte id, double elapsed, bool immediate = false)
        {
            if (!Ready) return;
            double now = Time.unscaledTimeAsDouble;
            if (!immediate && now < nextFrame) return;
            nextFrame = now + 1.0 / 30;
            raster.Draw(id, elapsed);
            texture.SetPixels32(raster.Pixels);
            texture.Apply(false);
            RenderCount++;
        }

        void OnEnable()
        {
            if (screen != null)
            {
                screen.SetActive(true);
                Error = "";
            }
            else if (initializationRequested) Initialize();
        }
        void OnDisable() { if (screen != null) screen.SetActive(false); }
        void OnDestroy() { ReleaseResources(); }

        void ReleaseResources()
        {
            Release(screen); Release(mesh); Release(material); Release(texture);
            screen = null; mesh = null; material = null; texture = null;
        }

        static void Release(UnityEngine.Object resource)
        {
            if (resource == null) return;
            if (Application.isPlaying) Destroy(resource);
            else DestroyImmediate(resource);
        }
    }
}
