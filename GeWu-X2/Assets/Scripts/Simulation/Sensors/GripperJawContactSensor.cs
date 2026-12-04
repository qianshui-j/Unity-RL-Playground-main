using System;
using System.Collections.Generic;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Local PhysX contacts; no target lookup, grasp decision or applied forces.</summary>
    public sealed class GripperJawContactSensor : MonoBehaviour
    {
        [Serializable]
        public sealed class ContactSample
        {
            public double[] point_m;
            public double[] normal;
            public float separation_m;
            public float surface_gap_m;
            public float single_seed_gap_m;
            // Retained for comparison with the diagnostic probe recording.
            public float surface_gap_probe_m;
        }

        [Serializable]
        public sealed class JawSample
        {
            public string jaw_link;
            public bool available;
            public double physics_time;
            public ContactSample[] contacts;
            public double[] net_collision_impulse_ns;
            public bool contacts_truncated;
        }

        public Transform robotRoot;
        public Transform contactFrame;
        public Collider sensingCollider;
        public Collider[] sensingColliders;
        readonly List<ContactSample> contacts = new List<ContactSample>();
        readonly Dictionary<(Collider, Collider), (float single, float gap)> pairGaps =
            new Dictionary<(Collider, Collider), (float single, float gap)>();
        readonly Dictionary<(Collider, Collider), Vector3> contactSeeds =
            new Dictionary<(Collider, Collider), Vector3>();
        readonly Dictionary<(Collider, Collider), Vector3> contactNormals =
            new Dictionary<(Collider, Collider), Vector3>();
        double sampledFixedTime = -1;
        Vector3 netImpulse;
        bool truncated;

        internal bool Available => isActiveAndEnabled && (contactFrame == null || contactFrame.gameObject.activeInHierarchy) &&
            (sensingColliders != null && sensingColliders.Length > 0
                ? Array.TrueForAll(sensingColliders, collider => collider != null && collider.enabled &&
                    collider.gameObject.activeInHierarchy && !collider.isTrigger)
                : sensingCollider != null && sensingCollider.enabled &&
                    sensingCollider.gameObject.activeInHierarchy && !sensingCollider.isTrigger);

        void OnCollisionEnter(Collision collision) => Observe(collision);
        void OnCollisionStay(Collision collision) => Observe(collision);

        public void Clear()
        {
            sampledFixedTime = -1;
            contacts.Clear();
            pairGaps.Clear();
            contactSeeds.Clear();
            contactNormals.Clear();
            netImpulse = Vector3.zero;
            truncated = false;
        }

        void Observe(Collision collision)
        {
            if (robotRoot != null && collision.transform.IsChildOf(robotRoot))
                return;
            bool relevant = false;
            for (int index = 0; index < collision.contactCount; index++)
                relevant |= Senses(collision.GetContact(index).thisCollider);
            if (!relevant) return;
            if (sampledFixedTime != Time.fixedTimeAsDouble)
            {
                Clear();
                sampledFixedTime = Time.fixedTimeAsDouble;
            }
            Transform frame = contactFrame != null ? contactFrame : transform;
            netImpulse += frame.InverseTransformDirection(collision.impulse);
            for (int index = 0; index < collision.contactCount; index++)
            {
                ContactPoint contact = collision.GetContact(index);
                if (!Senses(contact.thisCollider)) continue;
                if (contacts.Count >= 16)
                {
                    truncated = true;
                    break;
                }
                // Surface distance belongs to the collider pair, not each
                // manifold point. Reuse it only within this physics step;
                // otherwise compound meshes repeat hundreds of projections
                // for every point and stall the actual hardware command loop.
                var pair = (contact.thisCollider, contact.otherCollider);
                if (!pairGaps.TryGetValue(pair, out var measured))
                {
                    float single = MeasureProjectionGap(pair.Item1, pair.Item2, contact.point);
                    float surface = single <= .001f ? single
                        : ProbeSurfaceGap(pair.Item1, pair.Item2, contact.point);
                    measured = (single, surface);
                    pairGaps.Add(pair, measured);
                    contactSeeds.Add(pair, contact.point);
                    contactNormals.Add(pair, frame.InverseTransformDirection(contact.normal));
                }
                float singleSeedGap = measured.single;
                float gap = measured.gap;
                contacts.Add(new ContactSample
                {
                    point_m = Flu(frame.InverseTransformPoint(contact.point)),
                    normal = Flu(frame.InverseTransformDirection(contact.normal)),
                    separation_m = contact.separation,
                    surface_gap_m = gap,
                    single_seed_gap_m = singleSeedGap,
                    surface_gap_probe_m = gap
                });
            }
        }

        internal static string PadName(bool right, bool narrow) =>
            (right ? "R" : "L") + "_hand_" + (narrow ? "narrow" : "wide") + "3_Link";

        internal static GripperJawContactSensor Bind(Transform pad, Transform robot)
        {
            if (pad == null) return null;
            Collider[] colliders = pad.GetComponentsInChildren<Collider>();
            if (colliders.Length == 0 || Array.Exists(colliders,
                collider => !collider.enabled || collider.isTrigger)) return null;
            ArticulationBody body = colliders[0].GetComponentInParent<ArticulationBody>();
            GameObject receiver = body != null ? body.gameObject : colliders[0].gameObject;
            GripperJawContactSensor sensor = null;
            foreach (var candidate in receiver.GetComponents<GripperJawContactSensor>())
                if (candidate.contactFrame == pad) { sensor = candidate; break; }
            if (sensor == null) sensor = receiver.AddComponent<GripperJawContactSensor>();
            sensor.robotRoot = robot;
            sensor.contactFrame = pad;
            sensor.sensingCollider = colliders[0];
            sensor.sensingColliders = colliders;
            return sensor;
        }

        internal Rigidbody OpposingBody(GripperJawContactSensor other, Rigidbody preferred)
        {
            if (other == null || truncated || other.truncated) return null;
            foreach (var first in contactSeeds.Keys)
            {
                if (!CurrentContact(first, out Rigidbody body, out Vector3 normal) ||
                    preferred != null && body != preferred) continue;
                foreach (var second in other.contactSeeds.Keys)
                {
                    if (second.Item2 == null || second.Item2.attachedRigidbody != body ||
                        !other.CurrentContact(second, out _, out Vector3 opposite)) continue;
                    if (Vector3.Dot(normal.normalized, opposite.normalized) < -.5f) return body;
                }
            }
            return null;
        }

        bool CurrentContact((Collider, Collider) pair, out Rigidbody body, out Vector3 normal)
        {
            body = pair.Item2 != null ? pair.Item2.attachedRigidbody : null;
            normal = Vector3.zero;
            if (body == null || !TryGetContactSeed(pair.Item1, pair.Item2, out Vector3 seed) ||
                !contactNormals.TryGetValue(pair, out Vector3 localNormal)) return false;
            if (Physics.ComputePenetration(pair.Item1, pair.Item1.transform.position,
                pair.Item1.transform.rotation, pair.Item2, pair.Item2.transform.position,
                pair.Item2.transform.rotation, out _, out float depth) && depth > .005f) return false;
            if (MeasureSurfaceGap(pair.Item1, pair.Item2, seed) > .001f) return false;
            normal = (contactFrame != null ? contactFrame : transform).TransformDirection(localNormal);
            return true;
        }

        public bool Senses(Collider collider)
        {
            if (sensingColliders != null && sensingColliders.Length > 0)
                return Array.IndexOf(sensingColliders, collider) >= 0;
            return collider != null && collider == sensingCollider;
        }

        internal bool TryGetContactSeed(Collider jaw, Collider other, out Vector3 seed)
        {
            seed = Vector3.zero;
            // FixedUpdate precedes collision callbacks: its observation belongs
            // to the preceding step. Only the seed survives that boundary;
            // the caller must measure distance again at the current poses.
            return isActiveAndEnabled && jaw != null && other != null &&
                jaw.enabled && other.enabled && !jaw.isTrigger && !other.isTrigger &&
                Senses(jaw) && ContactTimeIsFresh(Time.fixedTimeAsDouble,
                    sampledFixedTime, Time.fixedDeltaTime) &&
                contactSeeds.TryGetValue((jaw, other), out seed);
        }

        internal static bool ContactTimeIsFresh(double now, double sampled, float step)
        {
            // A float clock at 30000 s quantizes a fresh 5 ms tick to 5.859 ms.
            // Keep both timestamps and subtraction in double precision.
            double age = now - sampled;
            return !double.IsNaN(age) && !double.IsInfinity(age) && sampled >= 0 &&
                step > 0 && !float.IsInfinity(step) && age >= 0 && age <= step * 1.01;
        }

        public static float MeasureSurfaceGap(Collider first, Collider second, Vector3 seed)
        {
            float gap = MeasureProjectionGap(first, second, seed);
            return gap <= .001f ? gap : ProbeSurfaceGap(first, second, seed);
        }

        static float MeasureProjectionGap(Collider first, Collider second, Vector3 seed)
        {
            // PhysX contact points are approximate, including speculative
            // contacts. Even this seed needs converged convex projections.
            float gap = float.PositiveInfinity;
            for (int iteration = 0; iteration < 128; iteration++)
            {
                Vector3 a = first.ClosestPoint(seed);
                Vector3 b = second.ClosestPoint(a);
                gap = Vector3.Distance(a, b);
                if (gap < 1e-7f || (b - seed).sqrMagnitude < 1e-14f) break;
                seed = b;
            }
            return gap;
        }

        public static float ProbeSurfaceGap(Collider first, Collider second, Vector3 seed)
        {
            if (Physics.ComputePenetration(first, first.transform.position, first.transform.rotation,
                second, second.transform.position, second.transform.rotation, out _, out _))
                return 0f;
            // Each candidate is a distance between points on the two convex
            // solids: taking their minimum remains an upper bound on the true
            // gap. Near-parallel faces may converge too slowly from a contact
            // manifold vertex, even with 128 alternating projections.
            return Mathf.Min(MeasureProjectionGap(first, second, seed),
                MeasureProjectionGap(first, second, first.bounds.center),
                MeasureProjectionGap(first, second, second.bounds.center));
        }

        static double[] Flu(Vector3 vector) => new[] { (double)vector.z, -vector.x, vector.y };

        public JawSample Read()
        {
            bool current = sampledFixedTime == Time.fixedTimeAsDouble;
            return new JawSample
            {
                jaw_link = contactFrame != null ? contactFrame.name : name,
                available = Available,
                physics_time = Time.fixedTimeAsDouble,
                contacts = current ? contacts.ToArray() : Array.Empty<ContactSample>(),
                net_collision_impulse_ns = Flu(current ? netImpulse : Vector3.zero),
                contacts_truncated = current && truncated
            };
        }
    }
}
