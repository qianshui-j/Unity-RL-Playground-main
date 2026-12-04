using System;
using System.IO;
using System.Security.Cryptography;
using UnityEngine;
using X02.Robotics.ROS2ZenohConnector.ROSGeometry;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;

namespace NavigationSimulation
{
    [Serializable]
    public sealed class StoredMapDefinition
    {
        public string name;
        public long id;
        public long version;
        public int width;
        public int height;
        public float resolution;
        public Vector3 origin;
        public float originYaw;
        // ROS map <- ROS-converted Unity world, metres and radians.
        public Vector3 mapFromWorldTranslation;
        public float mapFromWorldYaw;
        public string image;
        public string imageSha256;
        public int[] cells;
    }

    /// <summary>An existing map and its fixed registration to the simulation world.</summary>
    public sealed class StoredMap
    {
        readonly StoredMapDefinition definition;
        readonly sbyte[] cells;
        readonly Quaternion originRotation;
        readonly Quaternion mapFromWorldRotation;
        public string Name => definition.name;
        public ulong Id => (ulong)definition.id;
        public ulong Version => (ulong)definition.version;
        public string ImagePath { get; }
        public int Width => definition.width;
        public int Height => definition.height;
        public float Resolution => definition.resolution;

        public StoredMap(string json, string directory)
        {
            definition = JsonUtility.FromJson<StoredMapDefinition>(json);
            ValidateDefinition();
            ImagePath = Path.GetFullPath(Path.Combine(directory, definition.image));
            string resourceDirectory = Path.GetFullPath(directory).TrimEnd(
                Path.DirectorySeparatorChar, Path.AltDirectorySeparatorChar);
            if (!string.Equals(Path.GetDirectoryName(ImagePath), resourceDirectory,
                Application.platform == RuntimePlatform.WindowsEditor ||
                Application.platform == RuntimePlatform.WindowsPlayer
                    ? StringComparison.OrdinalIgnoreCase : StringComparison.Ordinal))
                throw new InvalidDataException("Map image must be in the map resource directory.");
            cells = Array.ConvertAll(definition.cells, value => (sbyte)value);
            originRotation = Quaternion.AngleAxis(definition.originYaw * Mathf.Rad2Deg, Vector3.forward);
            mapFromWorldRotation = Quaternion.AngleAxis(
                definition.mapFromWorldYaw * Mathf.Rad2Deg, Vector3.forward);
            ValidateImage();
        }

        void ValidateDefinition()
        {
            if (definition == null || string.IsNullOrWhiteSpace(definition.name) ||
                definition.id <= 0 || definition.version <= 0 ||
                definition.width <= 0 || definition.height <= 0 ||
                (long)definition.width * definition.height > 16 * 1024 * 1024 ||
                !Finite(definition.resolution) || definition.resolution <= 0 ||
                !Finite(definition.origin) || !Finite(definition.originYaw) ||
                !Finite(definition.mapFromWorldTranslation) || !Finite(definition.mapFromWorldYaw) ||
                string.IsNullOrWhiteSpace(definition.image) ||
                string.IsNullOrWhiteSpace(definition.imageSha256) ||
                definition.cells == null ||
                definition.cells.LongLength != (long)definition.width * definition.height)
                throw new InvalidDataException("Invalid stored map metadata or cell count.");
            foreach (int value in definition.cells)
                if (value != -1 && value != 0 && value != 100)
                    throw new InvalidDataException("Map cells must be -1, 0 or 100.");
        }

        void ValidateImage()
        {
            byte[] png = File.ReadAllBytes(ImagePath);
            using (SHA256 hash = SHA256.Create())
            {
                string actual = BitConverter.ToString(hash.ComputeHash(png)).Replace("-", "").ToLowerInvariant();
                if (!string.Equals(actual, definition.imageSha256, StringComparison.OrdinalIgnoreCase))
                    throw new InvalidDataException("Map PNG checksum mismatch.");
            }
            var image = new Texture2D(2, 2, TextureFormat.RGBA32, false);
            try
            {
                if (!image.LoadImage(png) || image.width != Width || image.height != Height)
                    throw new InvalidDataException("Map PNG dimensions do not match the grid.");
                Color32[] pixels = image.GetPixels32();
                for (int index = 0; index < cells.Length; index++)
                {
                    byte expected = cells[index] < 0 ? (byte)205 : cells[index] == 0 ? (byte)254 : (byte)0;
                    Color32 pixel = pixels[index];
                    if (pixel.r != expected || pixel.g != expected || pixel.b != expected || pixel.a != 255)
                        throw new InvalidDataException("Map PNG and occupancy grid disagree at cell " + index);
                }
            }
            finally
            {
                if (Application.isPlaying) UnityEngine.Object.Destroy(image);
                else UnityEngine.Object.DestroyImmediate(image);
            }
        }

        public sbyte[] CopyCells() => (sbyte[])cells.Clone();

        public MapMetaDataMsg Metadata()
        {
            return new MapMetaDataMsg
            {
                resolution = Resolution,
                width = (uint)Width,
                height = (uint)Height,
                origin = new PoseMsg
                {
                    position = new PointMsg(definition.origin.x, definition.origin.y, definition.origin.z),
                    orientation = new QuaternionMsg(originRotation.x, originRotation.y,
                        originRotation.z, originRotation.w)
                }
            };
        }

        public PoseMsg WorldPose(Vector3 unityPosition, Quaternion unityRotation)
        {
            Vector3 position = WorldPoint(unityPosition);
            QuaternionMsg converted = unityRotation.To<FLU>();
            Quaternion rotation = mapFromWorldRotation *
                new Quaternion((float)converted.x, (float)converted.y, (float)converted.z, (float)converted.w);
            return new PoseMsg(new PointMsg(position.x, position.y, position.z),
                new QuaternionMsg(rotation.x, rotation.y, rotation.z, rotation.w));
        }

        public Vector3 WorldVector(Vector3 value) =>
            mapFromWorldRotation * new Vector3(value.z, -value.x, value.y);

        public Vector3 WorldPoint(Vector3 value) => WorldVector(value) + definition.mapFromWorldTranslation;

        // Image u right, v down, with (0,0) at the upper-left pixel centre.
        // MapMetaData.origin is the bottom-left outer corner, as in OccupancyGrid.
        public Vector3 PixelToMap(double u, double v)
        {
            return definition.origin + originRotation * new Vector3(
                (float)(u + 0.5) * Resolution, (float)(Height - v - 0.5) * Resolution, 0);
        }

        public bool IsFreePixel(double u, double v)
        {
            if (!Finite(u) || !Finite(v) || u < 0 || v < 0 || u >= Width || v >= Height)
                return false;
            int column = (int)Math.Floor(u);
            int row = Height - 1 - (int)Math.Floor(v);
            return cells[row * Width + column] == 0;
        }

        public static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
        static bool Finite(Vector3 value) => Finite(value.x) && Finite(value.y) && Finite(value.z);
    }
}
