using System;
using System.Collections.Generic;
using UnityEngine;
using X02.Robotics.ROS2ZenohConnector;
using RosMessageTypes.Std;

namespace NavigationSimulation
{
    /// <summary>Displays contestant path and semantic marks from an explicit JSON topic.</summary>
    public sealed class CompetitionVisualizationController : MonoBehaviour
    {
        public string visualizationTopic = "/eldercare/competition/visualization";

        [Serializable]
        sealed class Point
        {
            public float x;
            public float y;
            public float z;
        }

        [Serializable]
        sealed class Visualization
        {
            public string kind;
            public string id;
            public string label;
            public string frame_id;
            public Point position;
            public Point size;
            public Point[] points;
        }

        readonly Dictionary<string, GameObject> marks = new Dictionary<string, GameObject>();
        CompetitionPracticeScorer scorer;
        LineRenderer path;
        Material lineMaterial;
        Material markMaterial;

        void Start()
        {
            scorer = GetComponent<CompetitionPracticeScorer>();
            ROSConnection.GetOrCreateInstance().Subscribe<StringMsg>(
                visualizationTopic, ReceiveVisualization);
        }

        void OnDestroy()
        {
            if (lineMaterial != null) Destroy(lineMaterial);
            if (markMaterial != null) Destroy(markMaterial);
        }

        void ReceiveVisualization(StringMsg message)
        {
            if (message == null || string.IsNullOrWhiteSpace(message.data))
                return;
            Visualization value;
            try
            {
                value = JsonUtility.FromJson<Visualization>(message.data);
            }
            catch (ArgumentException error)
            {
                Debug.LogWarning($"Invalid competition visualization: {error.Message}", this);
                return;
            }
            if (value == null)
                return;
            switch (value.kind)
            {
                case "clear":
                    ClearVisualizations();
                    break;
                case "path":
                    SetPath(value);
                    break;
                case "obstacle":
                case "table":
                    SetMark(value);
                    break;
            }
        }

        void SetPath(Visualization value)
        {
            if (value.points == null || value.points.Length < 2 || value.frame_id != "map")
                return;
            if (path == null)
            {
                GameObject host = new GameObject("ContestantPlannedPath");
                path = host.AddComponent<LineRenderer>();
                lineMaterial = new Material(Shader.Find("Sprites/Default"));
                lineMaterial.color = new Color32(0, 220, 255, 255);
                path.sharedMaterial = lineMaterial;
                path.widthMultiplier = 0.035f;
                path.useWorldSpace = true;
                path.numCapVertices = 3;
            }
            path.positionCount = value.points.Length;
            for (int i = 0; i < value.points.Length; i++)
            {
                Vector3 world = RosToUnity(value.points[i]);
                world.y += 0.035f;
                path.SetPosition(i, world);
            }
            scorer?.Record("path_visualized", "unity", "contestant path displayed");
        }

        void SetMark(Visualization value)
        {
            if (string.IsNullOrWhiteSpace(value.id) || value.position == null ||
                value.size == null || value.frame_id != "map")
                return;
            string key = value.kind + ":" + value.id;
            if (marks.TryGetValue(key, out GameObject previous))
                Destroy(previous);
            GameObject mark = GameObject.CreatePrimitive(PrimitiveType.Cube);
            mark.name = "ContestantMark_" + key;
            Destroy(mark.GetComponent<Collider>());
            mark.transform.position = RosToUnity(value.position) + Vector3.up * 0.04f;
            mark.transform.localScale = new Vector3(
                Mathf.Max(0.05f, value.size.y), 0.04f, Mathf.Max(0.05f, value.size.x));
            if (markMaterial == null)
            {
                markMaterial = new Material(Shader.Find("Sprites/Default"));
                markMaterial.color = new Color32(255, 201, 40, 120);
            }
            mark.GetComponent<Renderer>().sharedMaterial = markMaterial;
            GameObject labelObject = new GameObject("Label");
            labelObject.transform.SetParent(mark.transform, false);
            labelObject.transform.localPosition = new Vector3(0f, 1.2f, 0f);
            labelObject.transform.localRotation = Quaternion.Euler(90f, 0f, 0f);
            TextMesh label = labelObject.AddComponent<TextMesh>();
            label.text = string.IsNullOrWhiteSpace(value.label) ? value.kind : value.label;
            label.anchor = TextAnchor.MiddleCenter;
            label.alignment = TextAlignment.Center;
            label.fontSize = 40;
            label.characterSize = 0.1f;
            label.color = Color.yellow;
            marks[key] = mark;
            scorer?.Record(value.kind == "obstacle" ? "obstacle_marked" : "table_marked",
                "unity", $"displayed contestant {value.kind} mark {value.id}");
        }

        void ClearVisualizations()
        {
            if (path != null)
            {
                Destroy(path.gameObject);
                path = null;
            }
            foreach (GameObject mark in marks.Values)
                if (mark != null) Destroy(mark);
            marks.Clear();
        }

        static Vector3 RosToUnity(Point point) =>
            new Vector3(-point.y, point.z, point.x);
    }
}
