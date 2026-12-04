using NUnit.Framework;
using UnityEngine;
using UnityEditor.SceneManagement;
using UnityEngine.SceneManagement;

public class UpstreamTestSceneTests
{
    [Test]
    public void SelfDepthMaskKeepsOccludedObjectsInvalid()
    {
        if (!SystemInfo.SupportsRenderTextureFormat(RenderTextureFormat.RFloat))
            Assert.Ignore("RFloat graphics device is required");
        var preview = EditorSceneManager.NewPreviewScene();
        GameObject sensor = new GameObject("depth test camera");
        GameObject robot = GameObject.CreatePrimitive(PrimitiveType.Cube);
        GameObject obstacle = GameObject.CreatePrimitive(PrimitiveType.Cube);
        RenderTexture target = new RenderTexture(32, 32, 24, RenderTextureFormat.RFloat, RenderTextureReadWrite.Linear);
        Texture2D pixels = new Texture2D(32, 32, TextureFormat.RFloat, false, true);
        RenderTexture previous = RenderTexture.active;
        try
        {
            SceneManager.MoveGameObjectToScene(sensor, preview);
            SceneManager.MoveGameObjectToScene(robot, preview);
            SceneManager.MoveGameObjectToScene(obstacle, preview);
            robot.transform.position = new Vector3(0f, 0f, 2f);
            obstacle.transform.position = new Vector3(0f, 0f, 4f);
            obstacle.transform.localScale = new Vector3(3f, 3f, 1f);
            Camera camera = sensor.AddComponent<Camera>();
            camera.scene = preview;
            camera.enabled = false;
            camera.nearClipPlane = .1f;
            camera.farClipPlane = 10f;
            camera.clearFlags = CameraClearFlags.SolidColor;
            camera.backgroundColor = Color.black;
            camera.targetTexture = target;
            Shader shader = Shader.Find("ElderCare/AimdkMetricDepth");
            Assert.IsNotNull(shader);
            camera.SetReplacementShader(shader, "");
            float ReadCenter()
            {
                camera.Render();
                RenderTexture.active = target;
                pixels.ReadPixels(new Rect(0, 0, 32, 32), 0, 0);
                pixels.Apply();
                return pixels.GetPixel(16, 16).r;
            }
            Assert.That(ReadCenter(), Is.EqualTo(1.5f).Within(.02f));
            MaterialPropertyBlock block = new MaterialPropertyBlock();
            block.SetFloat("_X2SelfDepthMask", 1f);
            robot.GetComponent<Renderer>().SetPropertyBlock(block);
            Assert.That(ReadCenter(), Is.EqualTo(0f).Within(.001f),
                "An invalid robot pixel must not reveal the object behind it");
            robot.SetActive(false);
            Assert.That(ReadCenter(), Is.EqualTo(3.5f).Within(.02f));
        }
        finally
        {
            RenderTexture.active = previous;
            Object.DestroyImmediate(sensor);
            Object.DestroyImmediate(robot);
            Object.DestroyImmediate(obstacle);
            Object.DestroyImmediate(target);
            Object.DestroyImmediate(pixels);
            EditorSceneManager.ClosePreviewScene(preview);
        }
    }
}
