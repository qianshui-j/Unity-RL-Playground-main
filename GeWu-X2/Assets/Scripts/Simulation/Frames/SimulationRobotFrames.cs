using System;
using System.Collections.Generic;
using UnityEngine;
using Unity.Robotics.UrdfImporter;
using X02.Robotics.ROS2ZenohConnector.ROSGeometry;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using RosMessageTypes.BuiltinInterfaces;

namespace NavigationSimulation
{
    /// <summary>Measured robot extrinsics at image capture time; no target data.</summary>
    public sealed class SimulationRobotFrames
    {
        readonly Dictionary<string, Transform> links = new Dictionary<string, Transform>();
        readonly Dictionary<Transform, string> linkNames = new Dictionary<Transform, string>();
        readonly List<KeyValuePair<Transform, Transform>> edges = new List<KeyValuePair<Transform, Transform>>();
        readonly Dictionary<string, KeyValuePair<Transform, Transform>> cameras =
            new Dictionary<string, KeyValuePair<Transform, Transform>>();

        public SimulationRobotFrames(Transform robot)
        {
            foreach (Transform link in robot.GetComponentsInChildren<Transform>(true))
            {
                if (link.name == "base_link") continue;
                if (HasVisualsAncestor(link)) continue;
                if (link.GetComponent<UrdfLink>() == null && !IsGripperLink(link)) continue;
                string name = LinkName(link);
                if (links.ContainsKey(name))
                    throw new InvalidOperationException("Duplicate robot link: " + name + " [" +
                        PathOf(links[name]) + "] [" + PathOf(link) + "]");
                links.Add(name, link);
                linkNames.Add(link, name);
            }
            foreach (string name in new[] { "torso_link", "pelvis", "head_pitch_link" })
                if (!links.ContainsKey(name)) throw new InvalidOperationException("Missing robot frame: " + name);
            BuildTree();
        }

        static string PathOf(Transform link)
        {
            var parts = new List<string>();
            for (Transform current = link; current != null; current = current.parent)
                parts.Add(current.name + (current.GetComponent<ArticulationBody>() != null ? "(body)" : ""));
            parts.Reverse();
            return string.Join("/", parts);
        }

        static bool IsToolBase(Transform link) =>
            link.name == "L_omnipicker_base_link" || link.name == "R_omnipicker_base_link";

        static string LinkName(Transform link)
        {
            if (IsToolBase(link)) return link.name;
            for (Transform parent = link.parent; parent != null; parent = parent.parent)
            {
                if (!IsToolBase(parent)) continue;
                string side = parent.name.Substring(0, 1);
                return link.name.StartsWith(side + "_", StringComparison.Ordinal)
                    ? link.name : side + "_hand_" + link.name;
            }
            return link.name;
        }

        static bool HasVisualsAncestor(Transform link)
        {
            for (Transform parent = link.parent; parent != null; parent = parent.parent)
                if (parent.name == "Visuals") return true;
            return false;
        }

        static bool IsGripperLink(Transform link)
        {
            if (IsToolBase(link)) return true;
            for (Transform parent = link.parent; parent != null; parent = parent.parent)
            {
                if (!IsToolBase(parent)) continue;
                // Fixed mechanical segments have no ArticulationBody or UrdfLink.
                // Their scoped names distinguish them from the unscoped mesh children.
                string prefix = parent.name.Substring(0, 1) + "_hand_";
                return link.GetComponent<ArticulationBody>() != null ||
                    link.name.StartsWith(prefix, StringComparison.Ordinal) &&
                    link.name.EndsWith("_Link", StringComparison.Ordinal);
            }
            return false;
        }

        static string Frame(string link) =>
            link == "torso_link" || link == "base_link" ? link : "x2_measured/" + link;

        void BuildTree()
        {
            var neighbors = new Dictionary<Transform, List<Transform>>();
            foreach (Transform link in links.Values) neighbors.Add(link, new List<Transform>());
            foreach (Transform link in links.Values)
            {
                Transform parent = link.parent;
                while (parent != null && !neighbors.ContainsKey(parent)) parent = parent.parent;
                if (parent == null) continue;
                neighbors[parent].Add(link);
                neighbors[link].Add(parent);
            }
            var visited = new HashSet<Transform> { links["torso_link"] };
            var pending = new Queue<Transform>();
            pending.Enqueue(links["torso_link"]);
            while (pending.Count > 0)
            {
                Transform parent = pending.Dequeue();
                neighbors[parent].Sort((a, b) => string.CompareOrdinal(a.name, b.name));
                foreach (Transform child in neighbors[parent])
                {
                    if (!visited.Add(child)) continue;
                    edges.Add(new KeyValuePair<Transform, Transform>(parent, child));
                    pending.Enqueue(child);
                }
            }
            if (visited.Count != links.Count)
                throw new InvalidOperationException("Robot link hierarchy is disconnected.");
        }

        public static TransformStampedMsg Relative(Vector3 parentPosition, Quaternion parentRotation,
            Transform child, string parentFrame, string childFrame, TimeMsg stamp, bool optical = false)
        {
            Quaternion inverse = Quaternion.Inverse(parentRotation);
            Quaternion rotation = inverse * child.rotation;
            return new TransformStampedMsg
            {
                header = new HeaderMsg { stamp = stamp, frame_id = parentFrame },
                child_frame_id = childFrame,
                transform = new TransformMsg
                {
                    translation = (inverse * (child.position - parentPosition)).To<FLU>(),
                    rotation = optical ? SimulationSensorFrames.OpticalRotation(rotation) : rotation.To<FLU>()
                }
            };
        }

        public TransformStampedMsg[] CaptureBody(TimeMsg stamp)
        {
            var result = new List<TransformStampedMsg>();
            foreach (var edge in edges)
            {
                Transform parent = edge.Key, child = edge.Value;
                result.Add(Relative(parent.position, parent.rotation, child,
                    Frame(linkNames[parent]), Frame(linkNames[child]), stamp));
            }
            // The empty URDF root is an importer anchor; the official identity joint follows the moving pelvis.
            Transform pelvis = links["pelvis"];
            result.Add(Relative(pelvis.position, pelvis.rotation, pelvis,
                Frame("pelvis"), "base_link", stamp));
            foreach (var camera in cameras)
            {
                Transform parent = camera.Value.Key, optical = camera.Value.Value;
                if (parent == null || optical == null) continue;
                result.Add(Relative(parent.position, parent.rotation, optical,
                    Frame(linkNames[parent]), camera.Key, stamp, true));
            }
            return result.ToArray();
        }

        public void RegisterCamera(Transform camera, string cameraFrame)
        {
            Transform parent = camera.parent;
            while (parent != null && !linkNames.ContainsKey(parent))
                parent = parent.parent;
            if (parent == null) throw new InvalidOperationException("Optical camera is not attached to a robot link.");
            cameras[cameraFrame] = new KeyValuePair<Transform, Transform>(parent, camera);
        }
    }
}
