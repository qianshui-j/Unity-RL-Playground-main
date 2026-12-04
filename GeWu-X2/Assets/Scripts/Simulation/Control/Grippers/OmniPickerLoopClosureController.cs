using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.SceneManagement;

/// <summary>
/// Visually closes the OmniPicker four-bar linkage that URDF cannot represent
/// as a tree. The outer end remains attached to the base and the loop-link mesh
/// follows the inner pivot at wide4 (the end of wide3).
/// </summary>
[ExecuteAlways]
public sealed class OmniPickerLoopClosureController : MonoBehaviour
{
    [Serializable]
    sealed class LoopSide
    {
        public string prefix;
        public string chain;
        public Transform loopLink;
        public Transform innerPivot;
        public Transform wide3Link;
        public ArticulationBody wideJaw;
        public Transform connectorPin;

        [NonSerialized] public Transform[] movingMeshes;
        [NonSerialized] public Quaternion[] restRotationsInLoop;
        [NonSerialized] public Vector3[] restLocalScales;
        [NonSerialized] public Vector3 restDirectionInLoop;
        [NonSerialized] public Quaternion restWide3RotationInLoop;
        [NonSerialized] public float restDistance;
        [NonSerialized] public bool initialized;
    }

    [Tooltip("Complete LingxiX2_DualOmniPicker root. It is found automatically when empty.")]
    public Transform robotRoot;

    [Tooltip("Compensate the small distance change caused by the tree-form URDF approximation.")]
    public bool compensateLength = true;

    [Header("Missing link3-to-loop hinge pins")]
    [Min(0.001f)] public float connectorRadius = 0.0045f;
    [Min(0.002f)] public float connectorLength = 0.018f;

    readonly LoopSide _leftWide = new LoopSide { prefix = "L", chain = "wide" };
    readonly LoopSide _rightWide = new LoopSide { prefix = "R", chain = "wide" };
    readonly LoopSide _leftNarrow = new LoopSide { prefix = "L", chain = "narrow" };
    readonly LoopSide _rightNarrow = new LoopSide { prefix = "R", chain = "narrow" };
    float _nextBindTime;
    float _diagnosticUntil;
    float _nextDiagnosticTime;

    void OnEnable()
    {
        Bind();
    }

    void LateUpdate()
    {
        if ((!_leftWide.initialized || !_rightWide.initialized ||
             !_leftNarrow.initialized || !_rightNarrow.initialized) &&
            Time.realtimeSinceStartup >= _nextBindTime)
        {
            _nextBindTime = Time.realtimeSinceStartup + 1f;
            Bind();
        }

        ApplyClosure(_leftWide);
        ApplyClosure(_rightWide);
        ApplyClosure(_leftNarrow);
        ApplyClosure(_rightNarrow);

        if (Application.isPlaying &&
            (Input.GetKeyDown(KeyCode.B) || Input.GetKeyDown(KeyCode.N)))
        {
            _diagnosticUntil = Time.time + 1.5f;
            _nextDiagnosticTime = Time.time + 0.25f;
        }

        if (Application.isPlaying && Time.time < _diagnosticUntil && Time.time >= _nextDiagnosticTime)
        {
            _nextDiagnosticTime = Time.time + 0.25f;
            LogClosureState(_leftWide);
            LogClosureState(_rightWide);
            LogClosureState(_leftNarrow);
            LogClosureState(_rightNarrow);
        }
    }

    [ContextMenu("Rebind OmniPicker Loop Links")]
    public void Bind()
    {
        if (robotRoot == null)
            robotRoot = FindRobotRoot();
        if (robotRoot == null)
            return;

        InitializeSide(_leftWide);
        InitializeSide(_rightWide);
        InitializeSide(_leftNarrow);
        InitializeSide(_rightNarrow);
    }

    void InitializeSide(LoopSide side)
    {
        if (side.initialized)
            return;

        side.loopLink = FindDescendant(robotRoot, $"{side.prefix}_hand_{side.chain}_loop_Link");
        side.innerPivot = FindDescendant(robotRoot, $"{side.prefix}_hand_{side.chain}4_Link");
        side.wide3Link = FindDescendant(robotRoot, $"{side.prefix}_hand_{side.chain}3_Link");
        Transform jaw1Link = FindDescendant(robotRoot, $"{side.prefix}_hand_{side.chain}1_Link");
        side.wideJaw = jaw1Link != null ? jaw1Link.GetComponent<ArticulationBody>() : null;
        if (side.loopLink == null || side.innerPivot == null || side.wide3Link == null)
            return;

        List<Transform> meshes = new List<Transform>();
        foreach (Transform child in side.loopLink.GetComponentsInChildren<Transform>(true))
        {
            if (child.name != $"{side.chain}_loop_Link_0")
                continue;
            if (child.GetComponent<Renderer>() != null || child.GetComponent<Collider>() != null)
                meshes.Add(child);
        }

        if (meshes.Count == 0)
        {
            Debug.LogWarning($"[ElderCareGripper] {side.prefix} {side.chain}-loop mesh was not found.", this);
            return;
        }

        Vector3 direction = side.loopLink.InverseTransformPoint(side.innerPivot.position);
        side.restDistance = direction.magnitude;
        if (side.restDistance < 0.0001f)
            return;

        side.restDirectionInLoop = direction / side.restDistance;
        side.restWide3RotationInLoop =
            Quaternion.Inverse(side.loopLink.rotation) * side.wide3Link.rotation;
        side.movingMeshes = meshes.ToArray();
        side.restRotationsInLoop = new Quaternion[side.movingMeshes.Length];
        side.restLocalScales = new Vector3[side.movingMeshes.Length];

        for (int i = 0; i < side.movingMeshes.Length; i++)
        {
            Transform mesh = side.movingMeshes[i];
            side.restRotationsInLoop[i] = Quaternion.Inverse(side.loopLink.rotation) * mesh.rotation;
            side.restLocalScales[i] = mesh.localScale;
        }

        side.initialized = true;
        EnsureConnectorPin(side);
        Debug.Log(
            $"[ElderCareGripper] {side.prefix} OmniPicker {side.chain}-loop closure ready; " +
            $"inner pivot={side.innerPivot.name}, meshes={side.movingMeshes.Length}.",
            this);
    }

    void EnsureConnectorPin(LoopSide side)
    {
        string pinName = $"{side.prefix}_{side.chain}_loop_to_{side.chain}3_pin";
        Transform existing = FindDescendant(side.innerPivot, pinName);
        if (existing != null)
        {
            side.connectorPin = existing;
            return;
        }

        GameObject pin = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
        pin.name = pinName;
        pin.transform.SetParent(side.innerPivot, false);
        pin.transform.localPosition = Vector3.zero;
        // Unity ArticulationBody revolute axes are represented along local X.
        pin.transform.localRotation = Quaternion.Euler(0f, 0f, 90f);
        pin.transform.localScale = new Vector3(
            connectorRadius,
            connectorLength * 0.5f,
            connectorRadius);

        Collider pinCollider = pin.GetComponent<Collider>();
        if (pinCollider != null)
        {
            if (Application.isPlaying)
                Destroy(pinCollider);
            else
                DestroyImmediate(pinCollider);
        }

        Renderer pinRenderer = pin.GetComponent<Renderer>();
        Renderer wide3Renderer = side.wide3Link.GetComponentInChildren<Renderer>(true);
        if (pinRenderer != null && wide3Renderer != null)
            pinRenderer.sharedMaterial = wide3Renderer.sharedMaterial;

        side.connectorPin = pin.transform;
        Debug.Log(
            $"[ElderCareGripper] Added {side.prefix} {side.chain}3-to-{side.chain}-loop structural hinge pin.",
            this);
    }

    void ApplyClosure(LoopSide side)
    {
        if (!side.initialized || side.loopLink == null || side.innerPivot == null)
            return;

        Vector3 current = side.loopLink.InverseTransformPoint(side.innerPivot.position);
        float distance = current.magnitude;
        if (distance < 0.0001f)
            return;

        Quaternion followRotation = Quaternion.FromToRotation(
            side.restDirectionInLoop,
            current / distance);
        float lengthRatio = compensateLength ? distance / side.restDistance : 1f;

        for (int i = 0; i < side.movingMeshes.Length; i++)
        {
            Transform mesh = side.movingMeshes[i];
            if (mesh == null)
                continue;

            mesh.rotation = side.loopLink.rotation * followRotation * side.restRotationsInLoop[i];
            Vector3 scale = side.restLocalScales[i];
            scale.x *= lengthRatio;
            mesh.localScale = scale;
        }
    }

    void LogClosureState(LoopSide side)
    {
        if (!side.initialized || side.loopLink == null || side.innerPivot == null)
            return;

        Vector3 current = side.loopLink.InverseTransformPoint(side.innerPivot.position);
        float distance = current.magnitude;
        if (distance < 0.0001f)
            return;

        float angle = Vector3.Angle(side.restDirectionInLoop, current / distance);
        Quaternion currentWide3Rotation =
            Quaternion.Inverse(side.loopLink.rotation) * side.wide3Link.rotation;
        float wide3Angle = Quaternion.Angle(side.restWide3RotationInLoop, currentWide3Rotation);
        float jointDegrees = 0f;
        float driveTarget = 0f;
        if (side.wideJaw != null)
        {
            driveTarget = side.wideJaw.xDrive.target;
            if (side.wideJaw.jointPosition.dofCount > 0)
                jointDegrees = side.wideJaw.jointPosition[0] * Mathf.Rad2Deg;
        }
        Debug.Log(
            $"[ElderCareGripper] {side.prefix} {side.chain}-loop motion: " +
            $"targetPoint={angle:F2} deg, wide3={wide3Angle:F2} deg, " +
            $"joint={jointDegrees:F2} deg, driveTarget={driveTarget:F2} deg, " +
            $"lengthRatio={distance / side.restDistance:F3}.",
            this);
    }

    static Transform FindRobotRoot()
    {
        Scene scene = SceneManager.GetActiveScene();
        if (!scene.IsValid() || !scene.isLoaded)
            return null;

        foreach (GameObject root in scene.GetRootGameObjects())
        {
            if (root.name == "x2t2.5")
                return root.transform;
        }
        return null;
    }

    static Transform FindDescendant(Transform root, string exactName)
    {
        if (root == null)
            return null;
        foreach (Transform child in root.GetComponentsInChildren<Transform>(true))
        {
            if (child.name == exactName)
                return child;
        }
        return null;
    }
}
