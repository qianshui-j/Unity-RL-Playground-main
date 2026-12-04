using System;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Captures and validates one saved-scene RGB-D frame in batch mode.</summary>
    public static class AimdkRgbdCameraValidation
    {
        private const string ScenePath = "Assets/Scenes/ElderCareSimulation.unity";
        private const string RgbOutputPath = "/tmp/x02-rgbd-rgb.png";
        private const string JpegOutputPath = "/tmp/x02-rgbd-rgb.jpg";
        private const string DepthOutputPath = "/tmp/x02-rgbd-depth.png";

        public static void ValidateSavedSceneCapture()
        {
            EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            AimdkRgbdCameraPublisher[] publishers =
                UnityEngine.Object.FindObjectsOfType<AimdkRgbdCameraPublisher>(true);
            if (publishers.Length != 1)
                throw new InvalidOperationException(
                    $"Expected one AimDK RGB-D publisher, found {publishers.Length}.");

            AimdkRgbdCameraPublisher publisher = publishers[0];
            AimdkRgbdCameraPublisher.Capture capture = publisher.CaptureFrame();
            int expectedRgbBytes = publisher.rgbWidth * publisher.rgbHeight * 3;
            int expectedDepthBytes = publisher.depthWidth * publisher.depthHeight * 2;
            if (capture.rgb == null || capture.rgb.Length != expectedRgbBytes)
                throw new InvalidOperationException("RGB capture byte count is invalid.");
            if (capture.depthMillimeters == null ||
                capture.depthMillimeters.Length != expectedDepthBytes)
                throw new InvalidOperationException("Depth capture byte count is invalid.");
            if (capture.validDepthPixels < publisher.depthWidth * publisher.depthHeight / 100)
                throw new InvalidOperationException(
                    $"Depth capture is nearly empty ({capture.validDepthPixels} valid pixels).");
            if (!HasRgbVariation(capture.rgb))
                throw new InvalidOperationException("RGB capture is visually uniform.");

            WriteRgbPreview(capture.rgb, publisher.rgbWidth, publisher.rgbHeight);
            if (capture.jpeg != null && capture.jpeg.Length > 0)
                File.WriteAllBytes(JpegOutputPath, capture.jpeg);
            WriteDepthPreview(
                capture.depthMillimeters,
                publisher.depthWidth,
                publisher.depthHeight,
                capture.minimumDepthMillimeters,
                capture.maximumDepthMillimeters);
            Debug.Log(
                $"AimDK RGB-D capture passed: rgb={publisher.rgbWidth}x{publisher.rgbHeight}, " +
                $"depth={publisher.depthWidth}x{publisher.depthHeight}, " +
                $"validDepth={capture.validDepthPixels}, " +
                $"rangeMm={capture.minimumDepthMillimeters}..{capture.maximumDepthMillimeters}, " +
                $"previews={RgbOutputPath},{JpegOutputPath},{DepthOutputPath}");
        }

        private static bool HasRgbVariation(byte[] rgb)
        {
            if (rgb.Length < 3)
                return false;
            int reference = rgb[0] + rgb[1] + rgb[2];
            int stride = Math.Max(3, rgb.Length / 2048);
            stride -= stride % 3;
            for (int index = stride; index + 2 < rgb.Length; index += stride)
            {
                int value = rgb[index] + rgb[index + 1] + rgb[index + 2];
                if (Math.Abs(value - reference) > 12)
                    return true;
            }
            return false;
        }

        private static void WriteRgbPreview(byte[] topDownRgb, int width, int height)
        {
            byte[] bottomUpRgb = FlipRows(topDownRgb, width * 3, height);
            Texture2D texture = new Texture2D(width, height, TextureFormat.RGB24, false);
            try
            {
                texture.LoadRawTextureData(bottomUpRgb);
                texture.Apply(false, false);
                File.WriteAllBytes(RgbOutputPath, texture.EncodeToPNG());
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(texture);
            }
        }

        private static void WriteDepthPreview(
            byte[] topDownDepth,
            int width,
            int height,
            ushort minimumDepth,
            ushort maximumDepth)
        {
            byte[] bottomUpRgba = new byte[width * height * 4];
            int range = Math.Max(1, maximumDepth - minimumDepth);
            for (int y = 0; y < height; y++)
            {
                int sourceRow = y * width * 2;
                int destination = (height - 1 - y) * width * 4;
                for (int x = 0; x < width; x++)
                {
                    int source = sourceRow + x * 2;
                    ushort depth = (ushort)(
                        topDownDepth[source] | (topDownDepth[source + 1] << 8));
                    byte value = depth == 0
                        ? (byte)0
                        : (byte)Mathf.Clamp(
                            255 - (depth - minimumDepth) * 255 / range, 1, 255);
                    bottomUpRgba[destination++] = value;
                    bottomUpRgba[destination++] = value;
                    bottomUpRgba[destination++] = value;
                    bottomUpRgba[destination++] = 255;
                }
            }

            Texture2D texture = new Texture2D(width, height, TextureFormat.RGBA32, false);
            try
            {
                texture.LoadRawTextureData(bottomUpRgba);
                texture.Apply(false, false);
                File.WriteAllBytes(DepthOutputPath, texture.EncodeToPNG());
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(texture);
            }
        }

        private static byte[] FlipRows(byte[] input, int rowBytes, int height)
        {
            byte[] output = new byte[input.Length];
            for (int y = 0; y < height; y++)
            {
                Buffer.BlockCopy(
                    input,
                    y * rowBytes,
                    output,
                    (height - 1 - y) * rowBytes,
                    rowBytes);
            }
            return output;
        }
    }
}
