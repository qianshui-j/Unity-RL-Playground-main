using System;
using System.Security.Cryptography;
using System.Text;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Physical scene setup for the unchanged upstream test grasp profile.</summary>
    public static class UpstreamTestScene
    {
        [Serializable]
        public sealed class Table
        {
            public float[] center;
            public float[] size;
        }

        [Serializable]
        public sealed class Configuration
        {
            public int schema_version;
            public string upstream_commit;
            public float support_raise_m;
            public float gripper_velocity;
            public float[] initial_arm_positions;
            public Table[] tables;
        }

        public static bool Requested =>
            PortableGraspSimulation.Requested ||
            Array.IndexOf(Environment.GetCommandLineArgs(), "--x2-test-grasp") >= 0;

        static Configuration configuration;
        public static string Fingerprint { get; private set; } = "";
        public static Configuration Settings
        {
            get
            {
                if (configuration == null)
                {
                    TextAsset resource = Resources.Load<TextAsset>("X2Bench/UpstreamTestScene");
                    if (resource == null) throw new InvalidOperationException("Missing X2 test scene profile");
                    configuration = JsonUtility.FromJson<Configuration>(resource.text);
                    if (PortableGraspSimulation.Requested)
                    {
                        // Workstation placement is simulation hardware calibration,
                        // separate from the robot package's fixed grasp parameters.
                        configuration.support_raise_m = 0f;
                        string[] arguments = Environment.GetCommandLineArgs();
                        int option = Array.IndexOf(arguments, "--x2-sim-table-rise");
                        if (option >= 0 && (option + 1 >= arguments.Length ||
                            !float.TryParse(arguments[option + 1], System.Globalization.NumberStyles.Float,
                                System.Globalization.CultureInfo.InvariantCulture, out configuration.support_raise_m) ||
                            !float.IsFinite(configuration.support_raise_m) || configuration.support_raise_m < 0f ||
                            configuration.support_raise_m > .2f))
                            throw new ArgumentException("--x2-sim-table-rise requires 0..0.2 metres");
                    }
                    using (SHA256 sha = SHA256.Create())
                        Fingerprint = BitConverter.ToString(sha.ComputeHash(Encoding.UTF8.GetBytes(resource.text)))
                            .Replace("-", "").ToLowerInvariant();
                    if (configuration.schema_version != 1 || configuration.initial_arm_positions.Length != 14)
                        throw new InvalidOperationException("Invalid X2 test scene profile");
                }
                return configuration;
            }
        }

        public static void InstallSupports()
        {
            if (!Requested || GameObject.Find("X2TestWorkstationSupports") != null) return;
            Configuration settings = Settings;
            X02LocomotionAgent robot = UnityEngine.Object.FindFirstObjectByType<X02LocomotionAgent>();
            if (robot == null) throw new InvalidOperationException("X2 test scene robot is missing");
            foreach (Renderer renderer in robot.GetComponentsInChildren<Renderer>(true))
            {
                MaterialPropertyBlock block = new MaterialPropertyBlock();
                renderer.GetPropertyBlock(block);
                block.SetFloat("_X2SelfDepthMask", 1f);
                renderer.SetPropertyBlock(block);
            }
            GameObject holder = new GameObject("X2TestWorkstationSupports");
            foreach (Table table in settings.tables)
            {
                if (settings.support_raise_m <= 0f) continue;
                // Map FLU -> Unity: (-y, z, x). These are ordinary visible
                // static colliders, with the same geometry in ROS validation.
                GameObject support = GameObject.CreatePrimitive(PrimitiveType.Cube);
                support.name = "X2TestTableRiser";
                support.transform.SetParent(holder.transform);
                support.transform.position = new Vector3(-table.center[1],
                    table.center[2] + table.size[2] * .5f + settings.support_raise_m * .5f,
                    table.center[0]);
                support.transform.localScale = new Vector3(table.size[1], settings.support_raise_m, table.size[0]);
                support.GetComponent<Renderer>().material.color = new Color(.62f, .57f, .47f);
            }
            // Initial placement only, before judge snapshots and episode start.
            // No transforms or constraints are applied during grasp execution.
            foreach (ElderCareTargetItem target in UnityEngine.Object.FindObjectsByType<ElderCareTargetItem>(FindObjectsSortMode.None))
            {
                target.transform.position += Vector3.up * settings.support_raise_m;
                // Place the medicine box nearer the accessible table edge,
                // while it remains fully supported. This is initial scene
                // layout, before snapshots; no object motion is injected later.
                if (PortableGraspSimulation.Requested &&
                    target.itemType == ElderCareItemType.MedicineBox)
                {
                    // Stand the thin box on its long edge so the robot's fixed
                    // grasp plane crosses its body instead of skimming its lid.
                    // Preserve the physical support height and horizontal centre.
                    Collider[] shapes = target.GetComponentsInChildren<Collider>();
                    Bounds before = CombinedBounds(shapes);
                    target.transform.rotation = Quaternion.AngleAxis(90f, Vector3.forward) * target.transform.rotation;
                    Physics.SyncTransforms();
                    Bounds after = CombinedBounds(shapes);
                    target.transform.position += new Vector3(before.center.x - after.center.x,
                        before.min.y - after.min.y, before.center.z - after.center.z - .06f);
                }
            }
            Physics.SyncTransforms();
            Debug.Log("X2 test scene installed; original grasp parameters retained: " + settings.upstream_commit);
        }
        static Bounds CombinedBounds(Collider[] shapes)
        {
            if (shapes.Length == 0) throw new InvalidOperationException("Task object has no physical shape");
            Bounds bounds = shapes[0].bounds;
            for (int i = 1; i < shapes.Length; i++) bounds.Encapsulate(shapes[i].bounds);
            return bounds;
        }
    }
}
