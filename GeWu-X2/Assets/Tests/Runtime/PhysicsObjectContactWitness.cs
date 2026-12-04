using System.Collections.Generic;
using UnityEngine;

namespace ElderCare.InterfaceValidation
{
    /// <summary>Independent collision callbacks for the test object, never injected contact evidence.</summary>
    public sealed class PhysicsObjectContactWitness : MonoBehaviour
    {
        readonly Dictionary<Collider, float> contacts = new Dictionary<Collider, float>();

        void OnCollisionEnter(Collision collision) => Observe(collision);
        void OnCollisionStay(Collision collision) => Observe(collision);
        void OnCollisionExit(Collision collision) => contacts.Remove(collision.collider);

        void Observe(Collision collision) { contacts[collision.collider] = Time.fixedTime; }

        public int ContactsUnder(Transform root)
        {
            int count = 0;
            foreach (var contact in contacts)
                if (contact.Key != null && contact.Key.transform.IsChildOf(root) &&
                    Time.fixedTime - contact.Value <= Time.fixedDeltaTime * 1.01f) count++;
            return count;
        }

        void OnDisable() { contacts.Clear(); }
    }
}
