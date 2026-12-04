using System.Collections.Generic;
using UnityEngine;
using UnityEngine.SceneManagement;

/// <summary>
/// The new robot import contains a second complete OmniPicker articulation
/// below each wrist's Visuals/unnamed hierarchy. Keep the physical OmniPicker
/// attached directly to wrist_roll_link and disable only the visual duplicate.
/// </summary>
public static class OmniPickerDuplicateVisualCleaner
{
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void Register()
    {
        SceneManager.sceneLoaded -= OnSceneLoaded;
        SceneManager.sceneLoaded += OnSceneLoaded;
    }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void CleanActiveScene()
    {
        Clean(SceneManager.GetActiveScene());
    }

    static void OnSceneLoaded(Scene scene, LoadSceneMode mode)
    {
        Clean(scene);
    }

    static void Clean(Scene scene)
    {
        var duplicates = new List<GameObject>();
        foreach (GameObject root in scene.GetRootGameObjects())
        foreach (Transform child in root.GetComponentsInChildren<Transform>(true))
        {
            if ((child.name == "L_omnipicker_base_link" ||
                 child.name == "R_omnipicker_base_link") &&
                HasVisualsAncestor(child))
            {
                duplicates.Add(child.gameObject);
            }
        }

        foreach (GameObject duplicate in duplicates)
        {
            string path = GetPath(duplicate.transform);
            Object.Destroy(duplicate);
            Debug.Log($"[ElderCareGripper] Destroyed runtime duplicate visual OmniPicker fallback: {path}.");
        }
    }

    static bool HasVisualsAncestor(Transform item)
    {
        for (Transform current = item.parent; current != null; current = current.parent)
        {
            if (current.name == "Visuals")
                return true;
        }
        return false;
    }

    static string GetPath(Transform item)
    {
        var parts = new List<string>();
        for (Transform current = item; current != null; current = current.parent)
            parts.Add(current.name);
        parts.Reverse();
        return string.Join("/", parts);
    }
}
