using UnityEngine;

[ExecuteAlways]
public sealed class ElderCareZoneMarker : MonoBehaviour
{
    public string zoneLabel = "区域";
    public Vector2 zoneSize = new Vector2(1.5f, 1f);
    public float lineWidth = 0.045f;
    public float heightAboveFloor = 0.008f;
    public bool showFrame = true;
    public Material frameMaterial;
    public Material labelPlateMaterial;
    public Font labelFont;

    private Material _runtimeFloorTextMaterial;

    private void OnEnable()
    {
        KeepMarkerVisualOnlyAndDepthTested();
    }

    [ContextMenu("刷新区域标识")]
    public void Rebuild()
    {
        EnsureCube("边框_上");
        EnsureCube("边框_下");
        EnsureCube("边框_左");
        EnsureCube("边框_右");
        EnsureCube("文字底牌");
        EnsureText("区域名称");

        float halfX = zoneSize.x * 0.5f;
        float halfZ = zoneSize.y * 0.5f;
        SetCube("边框_上", new Vector3(0, heightAboveFloor, halfZ), new Vector3(zoneSize.x, 0.004f, lineWidth), frameMaterial, showFrame);
        SetCube("边框_下", new Vector3(0, heightAboveFloor, -halfZ), new Vector3(zoneSize.x, 0.004f, lineWidth), frameMaterial, showFrame);
        SetCube("边框_左", new Vector3(-halfX, heightAboveFloor, 0), new Vector3(lineWidth, 0.004f, zoneSize.y), frameMaterial, showFrame);
        SetCube("边框_右", new Vector3(halfX, heightAboveFloor, 0), new Vector3(lineWidth, 0.004f, zoneSize.y), frameMaterial, showFrame);

        float plateWidth = Mathf.Clamp(zoneLabel.Length * 0.18f + 0.22f, 0.65f, Mathf.Max(0.65f, zoneSize.x * 0.82f));
        SetCube("文字底牌", new Vector3(0, heightAboveFloor + 0.003f, 0), new Vector3(plateWidth, 0.004f, 0.28f), labelPlateMaterial, true);

        Transform labelTransform = transform.Find("区域名称");
        labelTransform.localPosition = new Vector3(0, heightAboveFloor + 0.009f, 0);
        labelTransform.localRotation = Quaternion.Euler(90, 0, 0);
        labelTransform.localScale = Vector3.one * 0.045f;
        TextMesh text = labelTransform.GetComponent<TextMesh>();
        text.text = zoneLabel;
        text.anchor = TextAnchor.MiddleCenter;
        text.alignment = TextAlignment.Center;
        text.fontSize = 42;
        text.characterSize = 0.1f;
        text.color = frameMaterial != null ? frameMaterial.color : Color.black;
        if (labelFont != null)
        {
            text.font = labelFont;
        }
        KeepMarkerVisualOnlyAndDepthTested();
    }

    private void OnValidate()
    {
        zoneSize.x = Mathf.Max(0.2f, zoneSize.x);
        zoneSize.y = Mathf.Max(0.2f, zoneSize.y);
        lineWidth = Mathf.Clamp(lineWidth, 0.01f, 0.15f);
        // Never rebuild automatically here. Scene/prefab overrides such as a custom
        // TextMesh font size or a hidden label plate must survive domain reloads.
        // Use the component context menu "刷新区域标识" only when a full rebuild is wanted.
    }

    private void EnsureCube(string childName)
    {
        if (transform.Find(childName) != null) return;
        GameObject child = GameObject.CreatePrimitive(PrimitiveType.Cube);
        child.name = childName;
        child.transform.SetParent(transform, false);
        Collider collider = child.GetComponent<Collider>();
        if (collider != null) DestroyImmediate(collider);
        MeshRenderer renderer = child.GetComponent<MeshRenderer>();
        renderer.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        renderer.receiveShadows = false;
    }

    private void EnsureText(string childName)
    {
        if (transform.Find(childName) != null) return;
        GameObject child = new GameObject(childName);
        child.transform.SetParent(transform, false);
        child.AddComponent<TextMesh>();
    }

    private void SetCube(string childName, Vector3 position, Vector3 scale, Material material, bool active)
    {
        Transform child = transform.Find(childName);
        child.gameObject.SetActive(active);
        child.localPosition = position;
        child.localRotation = Quaternion.identity;
        child.localScale = scale;
        child.GetComponent<MeshRenderer>().sharedMaterial = material;
    }

    private void KeepMarkerVisualOnlyAndDepthTested()
    {
        // Zone graphics are paint-like floor visuals. They must never take part
        // in robot physics, even if a prefab was made with primitive colliders.
        Collider[] colliders = GetComponentsInChildren<Collider>(true);
        foreach (Collider markerCollider in colliders)
        {
            if (Application.isPlaying)
                Destroy(markerCollider);
            else
                DestroyImmediate(markerCollider);
        }

        Transform labelTransform = transform.Find("区域名称");
        if (labelTransform == null)
            return;

        TextMesh text = labelTransform.GetComponent<TextMesh>();
        MeshRenderer renderer = labelTransform.GetComponent<MeshRenderer>();
        Font font = text != null && text.font != null ? text.font : labelFont;
        Shader floorTextShader = Shader.Find("ElderCare/FloorTextDepthTest");
        if (floorTextShader == null)
        {
            Debug.LogError("Floor text depth shader is missing from the Player build.", this);
            return;
        }
        if (renderer == null || font == null || floorTextShader == null)
            return;

        if (_runtimeFloorTextMaterial == null ||
            _runtimeFloorTextMaterial.shader != floorTextShader)
        {
            if (_runtimeFloorTextMaterial != null)
            {
                if (Application.isPlaying) Destroy(_runtimeFloorTextMaterial);
                else DestroyImmediate(_runtimeFloorTextMaterial);
            }
            _runtimeFloorTextMaterial = new Material(floorTextShader)
            {
                name = $"{name}_FloorTextMaterial",
                hideFlags = HideFlags.HideAndDontSave
            };
        }

        _runtimeFloorTextMaterial.mainTexture = font.material.mainTexture;
        _runtimeFloorTextMaterial.color = Color.white;
        renderer.sharedMaterial = _runtimeFloorTextMaterial;
        renderer.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        renderer.receiveShadows = false;
        if (Application.isPlaying)
            Debug.Log($"[FloorText] {name}: shader={renderer.sharedMaterial.shader.name}", this);
    }

    private void OnDisable()
    {
        if (_runtimeFloorTextMaterial == null)
            return;
        if (Application.isPlaying) Destroy(_runtimeFloorTextMaterial);
        else DestroyImmediate(_runtimeFloorTextMaterial);
        _runtimeFloorTextMaterial = null;
    }
}
