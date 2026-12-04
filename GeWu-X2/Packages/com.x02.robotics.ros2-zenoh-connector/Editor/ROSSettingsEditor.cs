using UnityEngine;
using UnityEditor;
using System.IO;
using System.Collections.Generic;
using System.Linq;
using X02.Robotics.ROS2ZenohConnector.ROSGeometry;

namespace X02.Robotics.ROS2ZenohConnector.Editor
{
    public class ROSSettingsEditor : EditorWindow
    {
        [MenuItem("Robotics/ROS Settings", false, 0)]
        public static void OpenWindow()
        {
            ROSSettingsEditor window = GetWindow<ROSSettingsEditor>(false, "ROS Settings", true);
            window.minSize = new Vector2(300, 65);
            window.maxSize = new Vector2(600, 500);
            window.Show();
        }

        GameObject prefabObj;
        X02.Robotics.ROS2ZenohConnector.ROSConnection prefab;
        GeometryCompass geometryCompassPrefab;

        [SerializeField] string[] m_TFTopics;
        UnityEditor.Editor editor;

        protected virtual void OnGUI()
        {
            if (prefab == null)
            {
                prefabObj = Resources.Load<GameObject>("ROSConnectionPrefab");
                if (prefabObj != null)
                    prefab = prefabObj.GetComponent<ROSConnection>();

                if (prefab == null)
                {
                    GameObject sceneObj = new GameObject("ROSConnection");
                    sceneObj.AddComponent<ROSConnection>();
                    if (!Directory.Exists("Assets/Resources"))
                        Directory.CreateDirectory("Assets/Resources");
                    prefabObj = PrefabUtility.SaveAsPrefabAsset(sceneObj, "Assets/Resources/ROSConnectionPrefab.prefab");
                    if (prefabObj != null)
                        prefab = prefabObj.GetComponent<ROSConnection>();
                    DestroyImmediate(sceneObj);
                }
            }

            prefab.ConnectOnStart = EditorGUILayout.Toggle("Connect on Startup", prefab.ConnectOnStart);

            EditorGUILayout.LabelField("Transport", "ROS 2 / native Zenoh");
#if !ROS2
            EditorGUILayout.HelpBox("This transport requires the ROS2 scripting define.", MessageType.Error);
            if (GUILayout.Button("Enable ROS2"))
            {
                var group = BuildPipeline.GetBuildTargetGroup(EditorUserBuildSettings.activeBuildTarget);
                List<string> defines = PlayerSettings.GetScriptingDefineSymbolsForGroup(group).Split(';').ToList();
                if (!defines.Contains("ROS2")) defines.Add("ROS2");
                PlayerSettings.SetScriptingDefineSymbolsForGroup(group, string.Join(";", defines));
            }
#endif

            EditorGUILayout.LabelField("Settings for a new ROSConnection.instance", EditorStyles.boldLabel);

            prefab.RosIPAddress = EditorGUILayout.TextField("Zenoh Address", prefab.RosIPAddress);
            prefab.RosPort = EditorGUILayout.IntField("Zenoh Port", prefab.RosPort);

            // Also set the player prefs, for users who hit play in the editor: they will expect the last-used IP address to appear in the hud
            ROSConnection.SetIPPref(prefab.RosIPAddress);
            ROSConnection.SetPortPref(prefab.RosPort);

            EditorGUILayout.Space();

            if (!ROSConnection.IPFormatIsCorrect(prefab.RosIPAddress))
            {
                EditorGUILayout.HelpBox("Zenoh address is invalid", MessageType.Warning);
            }

            EditorGUILayout.Space();

            prefab.ShowHud = EditorGUILayout.Toggle("Show HUD", prefab.ShowHud);

            EditorGUILayout.Space();

            prefab.NetworkTimeoutSeconds = EditorGUILayout.FloatField(
                new GUIContent("Service timeout (secs)",
                    "Maximum wait for a ROS service response through Zenoh."),
                prefab.NetworkTimeoutSeconds);

            EditorGUILayout.Space();

            prefab.listenForTFMessages = EditorGUILayout.Toggle("Listen for TF Messages", prefab.listenForTFMessages);

            // TODO: make the settings input update the prefab
            // EditorGUILayout.Space();
            // if (!editor) { editor = UnityEditor.Editor.CreateEditor(this); }
            // if (editor) { editor.OnInspectorGUI(); }

            if (GUI.changed)
            {
                PrefabUtility.SavePrefabAsset(prefab.gameObject);
            }

            // ROS Geometry Compass Settings
            EditorGUILayout.Space();
            EditorGUILayout.LabelField("Compass settings", EditorStyles.boldLabel);
            GeometryCompass.UnityZAxisDirection = (CardinalDirection)EditorGUILayout.EnumPopup("Unity Z Axis Direction", GeometryCompass.UnityZAxisDirection);
        }

        void OnInspectorUpdate() { Repaint(); }
    }

    [CustomEditor(typeof(ROSSettingsEditor), true)]
    public class TFTopicsEditorDrawer : UnityEditor.Editor
    {
        public override void OnInspectorGUI()
        {
            var list = serializedObject.FindProperty("m_TFTopics");
            EditorGUILayout.PropertyField(list, new GUIContent("TF Topics"), true);
        }
    }
}
