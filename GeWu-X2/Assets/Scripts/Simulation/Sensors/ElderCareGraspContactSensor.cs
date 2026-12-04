using UnityEngine;

/// <summary>
/// Runtime contact probe attached to each physical jaw collider. A grasp is
/// valid only when the selected target is touching both opposing jaw sides.
/// </summary>
public sealed class ElderCareGraspContactSensor : MonoBehaviour
{
    Transform _targetRoot;
    Transform _robotRoot;
    int _lastTargetContactFrame = -1000;
    int _lastUnexpectedContactFrame = -1000;
    bool _firstTargetContactLogged;
    bool _firstUnexpectedContactLogged;
    Collider _unexpectedCollider;

    public bool IsTouchingTarget => Time.frameCount - _lastTargetContactFrame <= 2;
    public bool IsTouchingUnexpectedObject =>
        Time.frameCount - _lastUnexpectedContactFrame <= 2;
    public Collider UnexpectedCollider => IsTouchingUnexpectedObject
        ? _unexpectedCollider
        : null;

    public void SetTarget(Transform targetRoot, Transform robotRoot)
    {
        _targetRoot = targetRoot;
        _robotRoot = robotRoot;
        _lastTargetContactFrame = -1000;
        _lastUnexpectedContactFrame = -1000;
        _unexpectedCollider = null;
        _firstTargetContactLogged = false;
        _firstUnexpectedContactLogged = false;
    }

    void OnCollisionEnter(Collision collision)
    {
        Observe(collision.collider);
        if (!_firstTargetContactLogged && IsTarget(collision.collider))
        {
            _firstTargetContactLogged = true;
            Vector3 point = collision.contactCount > 0
                ? collision.GetContact(0).point
                : transform.position;
            Debug.LogWarning(
                $"[ElderCareGraspContact] First target contact: jaw={name}, " +
                $"target={_targetRoot.name}, point={point}, " +
                $"relativeSpeed={collision.relativeVelocity.magnitude:F3} m/s.",
                this);
        }
        if (!_firstUnexpectedContactLogged && IsUnexpectedObject(collision.collider))
        {
            _firstUnexpectedContactLogged = true;
            Vector3 point = collision.contactCount > 0
                ? collision.GetContact(0).point
                : transform.position;
            // This is a recoverable controller event. Logging it as an error
            // activates Unity's Error Pause before FixedUpdate can issue the
            // planned obstacle retreat.
            Debug.LogWarning(
                $"[ElderCareGraspContact] Unexpected obstacle contact: jaw={name}, " +
                $"other={collision.collider.name}, point={point}, " +
                $"relativeSpeed={collision.relativeVelocity.magnitude:F3} m/s.",
                this);
        }
    }
    void OnCollisionStay(Collision collision) => Observe(collision.collider);
    void OnTriggerEnter(Collider other) => Observe(other);
    void OnTriggerStay(Collider other) => Observe(other);

    void Observe(Collider other)
    {
        if (IsTarget(other))
            _lastTargetContactFrame = Time.frameCount;
        else if (IsUnexpectedObject(other))
        {
            _lastUnexpectedContactFrame = Time.frameCount;
            _unexpectedCollider = other;
        }
    }

    bool IsTarget(Collider other)
    {
        if (_targetRoot == null || other == null)
            return false;
        Transform otherTransform = other.transform;
        return otherTransform == _targetRoot || otherTransform.IsChildOf(_targetRoot);
    }

    bool IsUnexpectedObject(Collider other)
    {
        if (other == null || IsTarget(other))
            return false;
        Transform otherTransform = other.transform;
        if (_robotRoot != null &&
            (otherTransform == _robotRoot || otherTransform.IsChildOf(_robotRoot)))
            return false;
        return true;
    }
}
