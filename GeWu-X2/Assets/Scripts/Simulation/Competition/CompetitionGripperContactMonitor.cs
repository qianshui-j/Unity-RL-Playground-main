using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Reports real gripper/environment contacts to the independent judge.</summary>
    public sealed class CompetitionGripperContactMonitor : MonoBehaviour
    {
        public CompetitionRuntimeController runtime;
        public Transform robotRoot;

        void OnCollisionEnter(Collision collision) => EvaluateCollision(collision);
        void OnCollisionStay(Collision collision) => EvaluateCollision(collision);

        void EvaluateCollision(Collision collision)
        {
            if (runtime == null || runtime.State != CompetitionRuntimeController.RuntimeState.Running ||
                collision == null || collision.collider == null ||
                (robotRoot != null && collision.collider.transform.IsChildOf(robotRoot)) ||
                collision.collider.GetComponentInParent<ElderCareTargetItem>(true) != null)
                return;
            float separation = float.PositiveInfinity;
            for (int i = 0; i < collision.contactCount; i++)
                separation = Mathf.Min(separation, collision.GetContact(i).separation);
            if (!ElderCareTargetItem.IsPhysicalContactSeparation(separation))
                return;
            Debug.Log($"[GripperEnvironmentContact] {name} -> {collision.collider.name}: " +
                $"separation={separation:F6} m, impulse={collision.impulse.magnitude:F6} N*s", this);
            EvaluateContact(collision.collider);
        }

        public void EvaluateContact(Collider other)
        {
            if (runtime == null || runtime.State != CompetitionRuntimeController.RuntimeState.Running ||
                other == null || other.isTrigger ||
                (robotRoot != null && other.transform.IsChildOf(robotRoot)) ||
                other.GetComponentInParent<ElderCareTargetItem>(true) != null)
                return;
            runtime.RecordGripperEnvironmentContact($"夹爪碰撞环境：{name} → {other.name}");
        }
    }
}
