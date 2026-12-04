using UnityEngine;
using UnityEngine.Scripting.APIUpdating;

namespace NavigationSimulation
{
    [MovedFrom(true, "Unity.MLAgentsExamples", "Assembly-CSharp", "CameraFollow")]
    public class RobotCameraFollow : MonoBehaviour
    {
        [Tooltip("The target to follow")] public Transform target;

        [Tooltip("The time it takes to move to the new position")]
        public float smoothingTime;

        private Vector3 offset;
        private Vector3 cameraVelocity;

        void Start()
        {
            offset = gameObject.transform.position - target.position;
        }

        void FixedUpdate()
        {
            var newPosition = new Vector3(target.position.x + offset.x, transform.position.y,
                target.position.z + offset.z);

            gameObject.transform.position =
                Vector3.SmoothDamp(transform.position, newPosition, ref cameraVelocity, smoothingTime, Mathf.Infinity,
                    Time.fixedDeltaTime);
        }
    }
}
