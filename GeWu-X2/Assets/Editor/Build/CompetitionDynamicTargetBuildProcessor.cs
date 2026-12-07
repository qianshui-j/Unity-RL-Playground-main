using UnityEditor;
using UnityEditor.Build;
using UnityEditor.Build.Reporting;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace NavigationSimulation
{
    // Runtime Awake cannot undo meshes already baked into a static batch.
    // Apply this to the build scene copy, including builds from Build Settings.
    public sealed class CompetitionDynamicTargetBuildProcessor : IProcessSceneWithReport
    {
        public int callbackOrder => 0;

        public void OnProcessScene(Scene scene, BuildReport report)
        {
            foreach (GameObject root in scene.GetRootGameObjects())
            {
                foreach (ElderCareTargetItem target in root.GetComponentsInChildren<ElderCareTargetItem>(true))
                foreach (Transform part in target.GetComponentsInChildren<Transform>(true))
                    GameObjectUtility.SetStaticEditorFlags(part.gameObject, 0);

                foreach (MovableObstacleItem obstacle in root.GetComponentsInChildren<MovableObstacleItem>(true))
                foreach (Transform part in obstacle.CollectHierarchyTransforms())
                    GameObjectUtility.SetStaticEditorFlags(part.gameObject, 0);
            }
        }
    }
}
