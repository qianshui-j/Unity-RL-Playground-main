using System;
using UnityEngine;
using X02.Robotics.ROS2ZenohConnector;
using RosMessageTypes.Std;

namespace NavigationSimulation
{
    public sealed class GripperContactTelemetry : MonoBehaviour
    {
        [Serializable]
        sealed class ContactState
        {
            public int schema_version = 1;
            public uint episode_id;
            public int stamp_sec;
            public uint stamp_nanosec;
            public string frame_convention = "jaw_local_flu";
            public string measurement = "physx_contacts_and_net_collision_impulse";
            public GripperJawContactSensor.JawSample[] jaws;
        }

        ROSConnection ros;
        CompetitionRuntimeController runtime;
        readonly GripperJawContactSensor[] sensors = new GripperJawContactSensor[4];
        float nextPublish;

        void Start()
        {
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<StringMsg>("/x2_sim/sensors/gripper_contacts", 2);
            runtime = GetComponent<CompetitionRuntimeController>();
        }

        bool Bind()
        {
            if (Array.TrueForAll(sensors, sensor => sensor != null)) return true;
            // The existing scene hosts this controller outside the articulation hierarchy.
            OmniHandGripperController grippers = FindFirstObjectByType<OmniHandGripperController>();
            if (grippers == null || !grippers.leftHand.HasOmniPicker || !grippers.rightHand.HasOmniPicker)
                return false;
            Transform robot = grippers.robotRoot != null ? grippers.robotRoot : transform;
            Transform[] links = robot.GetComponentsInChildren<Transform>(true);
            for (int i = 0; i < sensors.Length; i++)
            {
                if (sensors[i] != null) continue;
                string name = GripperJawContactSensor.PadName(i >= 2, i % 2 == 0);
                Transform pad = Array.Find(links, link => link.name == name);
                sensors[i] = GripperJawContactSensor.Bind(pad, robot);
                if (sensors[i] == null) return false;
            }
            return true;
        }

        public void Clear()
        {
            foreach (GripperJawContactSensor sensor in sensors)
                if (sensor != null) sensor.Clear();
        }

        public bool HasOpposingPhysicalContact(bool right)
        {
            int offset = right ? 2 : 0;
            if (sensors[offset] == null || sensors[offset + 1] == null) return false;
            var narrow = sensors[offset].Read();
            var wide = sensors[offset + 1].Read();
            if (!narrow.available || !wide.available || narrow.contacts_truncated || wide.contacts_truncated)
                return false;
            foreach (var a in narrow.contacts)
            foreach (var b in wide.contacts)
            {
                if (a.separation_m < -0.005f || b.separation_m < -0.005f ||
                    a.separation_m > 0.001f || b.separation_m > 0.001f ||
                    a.surface_gap_m > 0.001f || b.surface_gap_m > 0.001f) continue;
                Vector3 an = sensors[offset].contactFrame.TransformDirection(
                    new Vector3(-(float)a.normal[1], (float)a.normal[2], (float)a.normal[0]));
                Vector3 bn = sensors[offset + 1].contactFrame.TransformDirection(
                    new Vector3(-(float)b.normal[1], (float)b.normal[2], (float)b.normal[0]));
                if (Vector3.Dot(an.normalized, bn.normalized) < -0.5f) return true;
            }
            return false;
        }

        void Update()
        {
            if (ros == null || Time.time < nextPublish) return;
            nextPublish = Time.time + 0.02f;
            bool bound = Bind();
            var stamp = RosTime.Now();
            var state = new ContactState
            {
                episode_id = runtime != null ? runtime.EpisodeId : 0,
                stamp_sec = stamp.sec,
                stamp_nanosec = stamp.nanosec,
                jaws = new GripperJawContactSensor.JawSample[4]
            };
            for (int i = 0; i < sensors.Length; i++)
                state.jaws[i] = bound ? sensors[i].Read() : new GripperJawContactSensor.JawSample
                {
                    available = false,
                    jaw_link = new[] { "left_narrow", "left_wide", "right_narrow", "right_wide" }[i],
                    contacts = Array.Empty<GripperJawContactSensor.ContactSample>(),
                    net_collision_impulse_ns = Array.Empty<double>()
                };
            ros.Publish("/x2_sim/sensors/gripper_contacts", new StringMsg(JsonUtility.ToJson(state)));
        }
    }
}
