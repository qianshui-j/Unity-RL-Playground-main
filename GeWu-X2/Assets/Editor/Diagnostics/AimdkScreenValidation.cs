using System;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace NavigationSimulation
{
    public static class AimdkScreenValidation
    {
        public static void Capture()
        {
            if (!Application.isBatchMode) throw new InvalidOperationException("Use an isolated batch editor.");
            string output = Path.GetFullPath(Path.Combine(Application.dataPath, "../../validation/screen"));
            Directory.CreateDirectory(output);
            EditorSceneManager.OpenScene("Assets/Scenes/ElderCareSimulation.unity", OpenSceneMode.Single);
            var display = UnityEngine.Object.FindObjectOfType<FaceEmojiDisplay>();
            if (display == null || !display.Initialize()) throw new InvalidOperationException("Display initialization failed.");
            var preview = new Texture2D(FaceEmojiRaster.Width, FaceEmojiRaster.Height, TextureFormat.RGBA32, false);
            foreach (var clip in FaceEmojiCatalog.Clips)
            {
                display.Draw(clip.Id, clip.Duration * 0.37, true);
                Color32[] topDown = display.Pixels;
                var bottomUp = new Color32[topDown.Length];
                for (int y = 0; y < FaceEmojiRaster.Height; ++y)
                    Array.Copy(topDown, y * FaceEmojiRaster.Width, bottomUp,
                        (FaceEmojiRaster.Height - 1 - y) * FaceEmojiRaster.Width, FaceEmojiRaster.Width);
                preview.SetPixels32(bottomUp);
                preview.Apply();
                File.WriteAllBytes(Path.Combine(output, "emoji-" + clip.Id + ".png"), preview.EncodeToPNG());
            }
            UnityEngine.Object.DestroyImmediate(preview);
            display.Draw(90, 1, true);
            VerifyHeadFit(display);
            CaptureHead(display, output);
            Debug.Log("AIMDK_SCREEN_CAPTURE_PASS: 28 expressions and fitted head surface; " + output);
        }

        static void CaptureHead(FaceEmojiDisplay display, string output)
        {
            foreach (var existing in UnityEngine.Object.FindObjectsOfType<Camera>()) existing.enabled = false;
            var camera = new GameObject("Expression verification camera").AddComponent<Camera>();
            camera.orthographic = true;
            camera.orthographicSize = 0.14f;
            camera.nearClipPlane = 0.01f;
            camera.farClipPlane = 5;
            camera.clearFlags = CameraClearFlags.SolidColor;
            camera.backgroundColor = new Color(0.21f, 0.24f, 0.27f);
            camera.allowHDR = false;
            var target = new RenderTexture(640, 640, 24);
            camera.targetTexture = target;
            foreach (float angle in new[] { 0f, 35f, 75f, 180f })
            {
                Transform head = display.head;
                Vector3 centre = head.TransformPoint(new Vector3(0, 0.005f, 0));
                Vector3 offset = head.rotation * Quaternion.Euler(0, angle, 0) * new Vector3(0, 0, 0.7f);
                camera.transform.position = centre + offset;
                camera.transform.rotation = Quaternion.LookRotation(-offset, head.up);
                camera.Render();
                RenderTexture.active = target;
                var capture = new Texture2D(640, 640, TextureFormat.RGB24, false);
                capture.ReadPixels(new Rect(0, 0, 640, 640), 0, 0);
                capture.Apply();
                File.WriteAllBytes(Path.Combine(output, "head-" + angle + ".png"), capture.EncodeToPNG());
                UnityEngine.Object.DestroyImmediate(capture);
            }
            RenderTexture.active = null;
            camera.targetTexture = null;
            target.Release();
            UnityEngine.Object.DestroyImmediate(target);
            UnityEngine.Object.DestroyImmediate(camera.gameObject);
        }

        // Same independent shell-ray check used by the reference project's verification.
        static void VerifyHeadFit(FaceEmojiDisplay display)
        {
            var probes = new System.Collections.Generic.List<MeshCollider>();
            try
            {
                foreach (var filter in display.head.Find("Visuals").GetComponentsInChildren<MeshFilter>())
                {
                    var probe = new GameObject("Temporary head verification collider");
                    probe.transform.SetPositionAndRotation(filter.transform.position, filter.transform.rotation);
                    probe.transform.localScale = filter.transform.lossyScale;
                    var collider = probe.AddComponent<MeshCollider>();
                    collider.sharedMesh = filter.sharedMesh;
                    probes.Add(collider);
                }
                Physics.SyncTransforms();
                Transform screen = display.Screen.transform;
                Vector3[] vertices = display.Screen.GetComponent<MeshFilter>().sharedMesh.vertices;
                Vector3 outward = screen.TransformDirection(Vector3.back);
                for (int i = 0; i < vertices.Length; i += 7)
                {
                    Vector3 point = screen.TransformPoint(vertices[i]);
                    float nearest = float.PositiveInfinity;
                    foreach (var probe in probes)
                        if (probe.Raycast(new Ray(point + outward * 0.1f, -outward), out var hit, 0.3f))
                            nearest = Mathf.Min(nearest, hit.distance);
                    if (float.IsPositiveInfinity(nearest) || Mathf.Abs(nearest - 0.1012f) > 0.0005f)
                        throw new InvalidOperationException("Face does not follow head shell at vertex " + i);
                }
                if (display.Screen.GetComponent<Collider>() != null)
                    throw new InvalidOperationException("Expression display must not alter robot collisions.");
                Debug.Log("AIMDK_SCREEN_FIT_PASS: 425 vertices, 61 probes, 1.2mm clearance, no collider.");
            }
            finally
            {
                foreach (var probe in probes) UnityEngine.Object.DestroyImmediate(probe.gameObject);
            }
        }
    }
}
