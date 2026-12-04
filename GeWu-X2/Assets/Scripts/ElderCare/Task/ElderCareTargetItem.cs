using System.Text;
using System.Collections.Generic;
using UnityEngine;

public enum ElderCareItemType
{
    MedicineBottle,
    MedicineBox,
    Cup,
    Milk
}

/// <summary>
/// Marks a scene object as an elder-care task item. The task logic deliberately
/// reads the transform directly; no visual detector is involved in this mode.
/// </summary>
public sealed class ElderCareTargetItem : MonoBehaviour
{
    public ElderCareItemType itemType = ElderCareItemType.MedicineBottle;

    [Tooltip("Optional precise grasp point. The object transform is used when empty.")]
    public Transform graspPoint;

    [Tooltip("Its local +X (red axis) is the robot's desired forward direction at the stop pose.")]
    public Transform approachFrame;

    [Min(0.1f)] public float approachPreviewDistance = 0.30f;

    [Tooltip("Unavailable items are ignored by the locator without disabling their visuals.")]
    public bool available = true;

    [Header("Physical object from Play start")]
    [Min(0.01f)] public float physicalMass = 0.15f;

    PhysicMaterial _physicalMaterial;
    Rigidbody _physicalBody;
    Vector3 _initialUp;
    string _lastCollisionName = "none";
    float _lastCollisionTime = float.NegativeInfinity;
    bool _tipReported;
    readonly HashSet<Collider> _physicalContacts = new HashSet<Collider>();
    readonly HashSet<Collider> _supportContacts = new HashSet<Collider>();
    readonly Dictionary<Collider, double> _contactSampleSteps = new Dictionary<Collider, double>();

    public bool HasSupportContact(Collider support) =>
        support != null && _supportContacts.Contains(support);

    public bool HasPhysicalContact(Collider collider) =>
        collider != null && _physicalContacts.Contains(collider);

    // PhysX generates candidate contacts up to the sum of contact offsets
    // (20 mm in this scene). Only touching surfaces count as grip/support.
    public static bool IsPhysicalContactSeparation(float separation) => separation <= 0.001f;

    public void ClearSupportContacts()
    {
        _supportContacts.Clear();
        _physicalContacts.Clear();
        _contactSampleSteps.Clear();
    }

    void RecordContactSample(Collider other, double step, bool touching, bool supported)
    {
        // A compound target may receive several pair callbacks for the same
        // opposing jaw. Union the actual contacts within one physics step;
        // a separated lid pair must not erase a touching body pair.
        if (!_contactSampleSteps.TryGetValue(other, out double sampledStep) || sampledStep != step)
        {
            _physicalContacts.Remove(other);
            _supportContacts.Remove(other);
            _contactSampleSteps[other] = step;
        }
        if (touching) _physicalContacts.Add(other);
        if (supported) _supportContacts.Add(other);
    }

    void RecordContactExit(Collider other, double step)
    {
        // Stay/enter and exit callbacks can arrive in either order for distinct
        // local shapes. A current contact sample from another pair wins.
        if (_contactSampleSteps.TryGetValue(other, out double sampledStep) && sampledStep == step)
            return;
        _physicalContacts.Remove(other);
        _supportContacts.Remove(other);
        _contactSampleSteps.Remove(other);
    }

    void RecordSupportContact(Collision collision)
    {
        if (collision == null || collision.collider == null)
            return;
        bool touching = false;
        bool supported = false;
        for (int i = 0; i < collision.contactCount; i++)
        {
            ContactPoint contact = collision.GetContact(i);
            if (!IsPhysicalContactSeparation(contact.separation))
                continue;
            touching = true;
            supported |= Vector3.Dot(contact.normal, Vector3.up) > 0.5f;
        }
        RecordContactSample(collision.collider, Time.fixedTimeAsDouble, touching, supported);
    }

    void OnCollisionStay(Collision collision) => RecordSupportContact(collision);

    void OnCollisionExit(Collision collision)
    {
        if (collision != null && collision.collider != null)
            RecordContactExit(collision.collider, Time.fixedTimeAsDouble);
    }

    void Awake()
    {
        // Task items are moved by a live Rigidbody. Some source kitchen assets
        // (notably Cup) were authored as Static. Leaving that flag set while
        // adding a Rigidbody at runtime can let PhysX move the collider while
        // rendering continues to use the cached static transform, producing a
        // visible ghost on the table. The build scene processor clears these
        // flags before batching; this is also a runtime/editor safeguard and
        // cannot undo an already baked static batch.
        Transform[] targetHierarchy = GetComponentsInChildren<Transform>(true);
        foreach (Transform targetTransform in targetHierarchy)
            targetTransform.gameObject.isStatic = false;

        // A task item must be one rigid assembly. Some imported props retain a
        // Rigidbody on a visual child (MedicineBox/lid_box__2_). Adding the
        // task Rigidbody on the root without removing it creates two unrelated
        // physics bodies: the root/target coordinates fall through the table
        // while the visible mesh and colliders move with the child body. Remove
        // those imported child bodies before collecting colliders so every
        // shape is owned by the single root Rigidbody below.
        Rigidbody[] importedBodies = GetComponentsInChildren<Rigidbody>(true);
        foreach (Rigidbody importedBody in importedBodies)
        {
            if (importedBody.gameObject == gameObject)
                continue;
            Debug.LogWarning(
                $"[ElderCareTarget] Removing nested Rigidbody " +
                $"'{HierarchyPath(importedBody.transform)}'; target physics " +
                "must be owned by the root body.",
                this);
            DestroyImmediate(importedBody);
        }

        Collider[] colliders = GetComponentsInChildren<Collider>(true);
        if (colliders.Length == 0)
        {
            Renderer[] renderers = GetComponentsInChildren<Renderer>(true);
            if (renderers.Length > 0)
            {
                Bounds bounds = renderers[0].bounds;
                for (int i = 1; i < renderers.Length; i++)
                    bounds.Encapsulate(renderers[i].bounds);
                BoxCollider box = gameObject.AddComponent<BoxCollider>();
                box.center = transform.InverseTransformPoint(bounds.center);
                Vector3 scale = transform.lossyScale;
                box.size = new Vector3(
                    bounds.size.x / Mathf.Max(0.0001f, Mathf.Abs(scale.x)),
                    bounds.size.y / Mathf.Max(0.0001f, Mathf.Abs(scale.y)),
                    bounds.size.z / Mathf.Max(0.0001f, Mathf.Abs(scale.z)));
            }
        }

        // Finalize the collision shape before adding/enabling the dynamic
        // Rigidbody. Rebuilding a non-convex mesh at grasp start can generate
        // a depenetration impulse and topple a tall object without jaw contact.
        colliders = GetComponentsInChildren<Collider>(true);
        _physicalMaterial = new PhysicMaterial($"{name} Physical Friction")
        {
            staticFriction = 1f,
            dynamicFriction = 1f,
            bounciness = 0f,
            frictionCombine = PhysicMaterialCombine.Maximum,
            bounceCombine = PhysicMaterialCombine.Minimum
        };
        foreach (Collider targetCollider in colliders)
        {
            targetCollider.isTrigger = false;
            targetCollider.sharedMaterial = _physicalMaterial;
            if (targetCollider is MeshCollider meshCollider && !meshCollider.convex)
                meshCollider.convex = true;
        }

        Rigidbody body = GetComponent<Rigidbody>();
        if (body == null)
            body = gameObject.AddComponent<Rigidbody>();
        body.mass = physicalMass;
        body.useGravity = true;
        body.isKinematic = false;
        body.interpolation = RigidbodyInterpolation.Interpolate;
        body.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
        body.maxDepenetrationVelocity = 1f;
        body.solverIterations = NavigationSimulation.PortableGraspSimulation.Requested ? 128 : 32;
        body.solverVelocityIterations = NavigationSimulation.PortableGraspSimulation.Requested ? 32 : 16;
        _physicalBody = body;
        _initialUp = transform.up;
        Debug.Log(
            $"[ElderCareTarget] {name} gravity active from Play start; " +
            $"kinematic=False, mass={body.mass:F2} kg.",
            this);
        LogVisualPhysicsHierarchy(body, colliders);
    }

    void LogVisualPhysicsHierarchy(Rigidbody body, Collider[] colliders)
    {
        Renderer[] renderers = GetComponentsInChildren<Renderer>(true);
        StringBuilder report = new StringBuilder();
        report.Append($"[ElderCareTargetHierarchy] target={name}; body={body.name}; ");
        report.Append("renderers[");
        for (int i = 0; i < renderers.Length; i++)
        {
            if (i > 0) report.Append(" | ");
            Renderer renderer = renderers[i];
            Rigidbody attachedBody = renderer.GetComponentInParent<Rigidbody>();
            report.Append(
                $"{HierarchyPath(renderer.transform)}:" +
                $"static={renderer.gameObject.isStatic}:" +
                $"staticBatch={renderer.isPartOfStaticBatch}:" +
                $"body={(attachedBody != null ? attachedBody.name : "none")}");
        }
        report.Append("]; colliders[");
        for (int i = 0; i < colliders.Length; i++)
        {
            if (i > 0) report.Append(" | ");
            Collider collider = colliders[i];
            Rigidbody attachedBody = collider.attachedRigidbody;
            report.Append(
                $"{HierarchyPath(collider.transform)}:{collider.GetType().Name}:" +
                $"body={(attachedBody != null ? attachedBody.name : "none")}");
        }
        report.Append("];");
        Debug.Log(report.ToString(), this);

        StringBuilder nearby = new StringBuilder();
        nearby.Append($"[ElderCareNearbyVisuals] target={name}; position={transform.position}; renderers[");
        bool first = true;
        Renderer[] sceneRenderers = FindObjectsByType<Renderer>(
            FindObjectsInactive.Include,
            FindObjectsSortMode.None);
        foreach (Renderer renderer in sceneRenderers)
        {
            if (renderer == null ||
                Vector3.Distance(renderer.bounds.center, transform.position) > 0.20f)
                continue;
            if (!first) nearby.Append(" | ");
            first = false;
            Rigidbody attachedBody = renderer.GetComponentInParent<Rigidbody>();
            nearby.Append(
                $"{SceneHierarchyPath(renderer.transform)}:" +
                $"center={renderer.bounds.center}:" +
                $"size={renderer.bounds.size}:" +
                $"static={renderer.gameObject.isStatic}:" +
                $"body={(attachedBody != null ? attachedBody.name : "none")}");
        }
        nearby.Append("];");
        Debug.Log(nearby.ToString(), this);
    }

    string HierarchyPath(Transform leaf)
    {
        StringBuilder path = new StringBuilder(leaf.name);
        Transform current = leaf.parent;
        while (current != null && current != transform.parent)
        {
            path.Insert(0, current.name + "/");
            if (current == transform)
                break;
            current = current.parent;
        }
        return path.ToString();
    }

    static string SceneHierarchyPath(Transform leaf)
    {
        StringBuilder path = new StringBuilder(leaf.name);
        Transform current = leaf.parent;
        while (current != null)
        {
            path.Insert(0, current.name + "/");
            current = current.parent;
        }
        return path.ToString();
    }

    void OnCollisionEnter(Collision collision)
    {
        RecordSupportContact(collision);
        if (collision == null || collision.collider == null)
            return;
        _lastCollisionName = collision.collider.name;
        _lastCollisionTime = Time.time;
        Vector3 point = collision.contactCount > 0
            ? collision.GetContact(0).point
            : transform.position;
        Debug.Log(
            $"[ElderCareTarget] Collision: target={name}, " +
            $"other={collision.collider.name}, point={point}, " +
            $"relativeSpeed={collision.relativeVelocity.magnitude:F3} m/s, " +
            $"impulse={collision.impulse.magnitude:F3} N*s.",
            this);
    }

    void Start()
    {
        // Audit the actual scene references as well as the drawing code. This
        // catches an accidentally collidable helper GameObject assigned in a
        // binary scene even though the Gizmo itself has no physics object.
        Physics.SyncTransforms();
        StringBuilder report = new StringBuilder();
        report.Append($"[ElderCareMarkerAudit] target={name}; ");
        AppendReferenceColliders(report, "graspPoint", graspPoint);
        AppendReferenceColliders(report, "approachFrame", approachFrame);
        Vector3 direction = ApproachDirection;
        if (direction.sqrMagnitude > 0.0001f)
        {
            AppendNearbyColliders(
                report,
                "redGizmo",
                TargetPosition + direction * 0.35f,
                0.035f);
            AppendNearbyColliders(
                report,
                "yellowGizmo",
                TargetPosition - direction * approachPreviewDistance,
                0.075f);
        }
        Debug.Log(report.ToString(), this);
    }

    static void AppendReferenceColliders(
        StringBuilder report,
        string label,
        Transform reference)
    {
        if (reference == null)
        {
            report.Append($"{label}=null; ");
            return;
        }
        Collider[] colliders = reference.GetComponentsInChildren<Collider>(true);
        report.Append($"{label}={reference.name},colliders[");
        for (int i = 0; i < colliders.Length; i++)
        {
            if (i > 0) report.Append(",");
            report.Append($"{colliders[i].name}:{colliders[i].GetType().Name}:" +
                          (colliders[i].isTrigger ? "trigger" : "solid"));
        }
        report.Append("]; ");
    }

    static void AppendNearbyColliders(
        StringBuilder report,
        string label,
        Vector3 position,
        float radius)
    {
        Collider[] colliders = Physics.OverlapSphere(
            position,
            radius,
            ~0,
            QueryTriggerInteraction.Collide);
        report.Append($"{label}={position},nearby[");
        for (int i = 0; i < colliders.Length; i++)
        {
            if (i > 0) report.Append(",");
            report.Append($"{colliders[i].name}:{colliders[i].GetType().Name}:" +
                          (colliders[i].isTrigger ? "trigger" : "solid"));
        }
        report.Append("]; ");
    }

    void FixedUpdate()
    {
        if (_tipReported || _physicalBody == null)
            return;
        float tilt = Vector3.Angle(_initialUp, transform.up);
        if (tilt < 3f)
            return;
        _tipReported = true;
        float collisionAge = float.IsNegativeInfinity(_lastCollisionTime)
            ? -1f
            : Time.time - _lastCollisionTime;
        Debug.LogWarning(
            $"[ElderCareTarget] First tip detected: target={name}, tilt={tilt:F1} deg, " +
            $"position={transform.position}, velocity={_physicalBody.velocity}, " +
            $"angularVelocity={_physicalBody.angularVelocity}, " +
            $"lastCollision={_lastCollisionName}, collisionAge={collisionAge:F3} s, " +
            $"worldCenterOfMass={_physicalBody.worldCenterOfMass}.",
            this);
    }

    public Vector3 TargetPosition => graspPoint != null ? graspPoint.position : transform.position;

    public Vector3 ApproachDirection
    {
        get
        {
            if (approachFrame == null)
                return Vector3.zero;

            Vector3 direction = Vector3.ProjectOnPlane(approachFrame.right, Vector3.up);
            return direction.sqrMagnitude > 0.0001f ? direction.normalized : Vector3.zero;
        }
    }

    void OnDrawGizmos()
    {
        // These are editor-only planning aids. Hiding them in Play mode avoids
        // mistaking their magnified orbital motion for a physical collider.
        if (Application.isPlaying)
            return;
        if (approachFrame == null)
            return;

        Vector3 target = TargetPosition;
        Vector3 direction = ApproachDirection;
        if (direction.sqrMagnitude < 0.0001f)
            return;

        Gizmos.color = Color.red;
        Gizmos.DrawLine(target, target + direction * 0.35f);
        Gizmos.DrawSphere(target + direction * 0.35f, 0.025f);

        Gizmos.color = Color.yellow;
        Gizmos.DrawWireSphere(target - direction * approachPreviewDistance, 0.07f);
        Gizmos.DrawLine(target - direction * approachPreviewDistance, target);
    }
}
