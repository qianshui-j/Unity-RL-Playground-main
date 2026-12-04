using UnityEngine;
using UnityEngine.Rendering;

namespace NavigationSimulation
{
    /// <summary>Provides neutral key and fill lighting and readable robot materials.</summary>
    public sealed class CompetitionLightingController : MonoBehaviour
    {
        [Min(0f)] public float ambientIntensity = 0.85f;
        [Min(0f)] public float keyIntensity = 0.78f;
        [Min(0f)] public float fillIntensity = 0.32f;

        void Awake()
        {
            RenderSettings.ambientMode = AmbientMode.Trilight;
            RenderSettings.ambientSkyColor = new Color(0.52f, 0.56f, 0.60f);
            RenderSettings.ambientEquatorColor = new Color(0.34f, 0.37f, 0.40f);
            RenderSettings.ambientGroundColor = new Color(0.20f, 0.22f, 0.24f);
            RenderSettings.ambientIntensity = ambientIntensity;

            ConfigureDirectional(
                "Competition Key Light", new Vector3(42f, -32f, 0f),
                new Color(1f, 0.95f, 0.88f), keyIntensity, LightShadows.Soft);
            ConfigureDirectional(
                "Competition Fill Light", new Vector3(32f, 145f, 8f),
                new Color(0.78f, 0.88f, 1f), fillIntensity, LightShadows.None);
            TuneRobotMaterials();
        }

        void TuneRobotMaterials()
        {
            foreach (Renderer renderer in GetComponentsInChildren<Renderer>(true))
            {
                Material[] materials = renderer.materials;
                foreach (Material material in materials)
                {
                    if (material == null || !material.HasProperty("_Metallic"))
                        continue;
                    string colorProperty = material.HasProperty("_BaseColor")
                        ? "_BaseColor" : material.HasProperty("_Color") ? "_Color" : null;
                    if (colorProperty == null)
                        continue;
                    Color baseColor = material.GetColor(colorProperty);
                    float luminance = 0.2126f * baseColor.r +
                        0.7152f * baseColor.g + 0.0722f * baseColor.b;
                    if (material.name.StartsWith(
                        "white", System.StringComparison.OrdinalIgnoreCase))
                    {
                        material.SetColor(colorProperty, Color.white);
                        material.SetFloat("_Metallic", 0.20f);
                        SetSmoothness(material, 0.55f);
                        continue;
                    }
                    if (luminance > 0.28f || material.GetFloat("_Metallic") < 0.55f)
                        continue;
                    material.SetColor(colorProperty, Color.Lerp(
                        baseColor, new Color(0.32f, 0.34f, 0.36f, baseColor.a), 0.42f));
                    material.SetFloat("_Metallic", 0.48f);
                    SetSmoothness(material, 0.52f);
                }
            }
        }

        static void SetSmoothness(Material material, float value)
        {
            if (material.HasProperty("_Smoothness"))
                material.SetFloat("_Smoothness", value);
            else if (material.HasProperty("_Glossiness"))
                material.SetFloat("_Glossiness", value);
        }

        static void ConfigureDirectional(
            string objectName, Vector3 eulerAngles, Color color,
            float intensity, LightShadows shadows)
        {
            GameObject lightObject = GameObject.Find(objectName);
            if (lightObject == null)
                lightObject = new GameObject(objectName);
            Light source = lightObject.GetComponent<Light>();
            if (source == null)
                source = lightObject.AddComponent<Light>();
            source.type = LightType.Directional;
            source.color = color;
            source.intensity = intensity;
            source.shadows = shadows;
            lightObject.transform.rotation = Quaternion.Euler(eulerAngles);
        }
    }
}
