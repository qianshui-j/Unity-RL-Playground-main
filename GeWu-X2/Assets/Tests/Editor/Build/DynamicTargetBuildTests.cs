using System;
using NUnit.Framework;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

public class DynamicTargetBuildTests
{
    [Test]
    public void BuildProcessingClearsStaticFlagsOnCompleteTargetHierarchyOnly()
    {
        var scene = EditorSceneManager.NewPreviewScene();
        try
        {
            var target = new GameObject("Target");
            target.SetActive(false);
            SceneManager.MoveGameObjectToScene(target, scene);
            target.AddComponent(Type.GetType("ElderCareTargetItem, Assembly-CSharp", true));
            var visual = new GameObject("Visual");
            visual.transform.SetParent(target.transform);
            var scenery = new GameObject("Scenery");
            SceneManager.MoveGameObjectToScene(scenery, scene);
            target.isStatic = visual.isStatic = scenery.isStatic = true;
            Type processorType = Type.GetType(
                "NavigationSimulation.CompetitionDynamicTargetBuildProcessor, Assembly-CSharp-Editor", true);
            processorType.GetMethod("OnProcessScene").Invoke(
                Activator.CreateInstance(processorType), new object[] { scene, null });
            Assert.IsFalse(target.isStatic);
            Assert.IsFalse(visual.isStatic);
            Assert.IsTrue(scenery.isStatic);
        }
        finally
        {
            EditorSceneManager.ClosePreviewScene(scene);
        }
    }

    [Test]
    public void BuildProcessingClearsStaticFlagsOnMovableObstaclesAndLinkedPartsOnly()
    {
        var scene = EditorSceneManager.NewPreviewScene();
        try
        {
            var obstacle = new GameObject("TrashCan");
            var childVisual = new GameObject("Rim");
            var siblingLid = new GameObject("Lid");
            var fixedChair = new GameObject("Chair (1)");
            SceneManager.MoveGameObjectToScene(obstacle, scene);
            SceneManager.MoveGameObjectToScene(siblingLid, scene);
            SceneManager.MoveGameObjectToScene(fixedChair, scene);
            childVisual.transform.SetParent(obstacle.transform);

            Type movableType = Type.GetType("NavigationSimulation.MovableObstacleItem, Assembly-CSharp", true);
            Component item = obstacle.AddComponent(movableType);
            movableType.GetField("linkedParts").SetValue(item, new[] { siblingLid.transform });

            obstacle.isStatic = childVisual.isStatic = siblingLid.isStatic = fixedChair.isStatic = true;
            Type processorType = Type.GetType(
                "NavigationSimulation.CompetitionDynamicTargetBuildProcessor, Assembly-CSharp-Editor", true);
            processorType.GetMethod("OnProcessScene").Invoke(
                Activator.CreateInstance(processorType), new object[] { scene, null });

            Assert.IsFalse(obstacle.isStatic);
            Assert.IsFalse(childVisual.isStatic);
            Assert.IsFalse(siblingLid.isStatic);
            Assert.IsTrue(fixedChair.isStatic);
        }
        finally
        {
            EditorSceneManager.ClosePreviewScene(scene);
        }
    }
}
