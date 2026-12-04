using System;
using System.IO;
using System.Reflection;
using UnityEngine;

namespace ElderCare.InterfaceValidation
{
    /// <summary>Test-only environment controls; hand actuation stays on the production ROS HAL.</summary>
    public sealed class AimdkGripperPhysicsBench : MonoBehaviour
    {
        public MonoBehaviour handController;
        public Transform[] gripperBases;
        public Transform[] padFrames;
        public Rigidbody[] objects;
        public Rigidbody[] supports;
        public Transform catchFloor;
        const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;
        string directory, commandPath;
        int completedRequest;
        bool operationSuccess;
        string operation = "boot", error = "";
        double nextWrite;
        StreamWriter observations;
        readonly Vector3[] supportGoals = new Vector3[2];
        Collider[][] gripperShapes;
        PhysicMaterial[][] originalMaterials;

        [Serializable]
        sealed class FixtureCommand
        {
            public int request_id;
            public string operation;
            public string side = "both";
            public float value;
        }

        [Serializable]
        sealed class SideState
        {
            public string side;
            public bool object_active, has_grip, dropped;
            public int object_id, observed_body_id, hand_type, state, gripper_contacts, support_contacts, floor_contacts;
            public float opening, velocity, effort, support_y;
            public Vector3 object_position, object_velocity, gripper_base_position;
            public int[] contacts = new int[2];
            public bool[] sensors_available = new bool[2];
            public float[] minimum_gap = { -1f, -1f };
        }

        [Serializable]
        sealed class FixtureState
        {
            public string fixture = "scene_omnipicker_physx";
            public int completed_request;
            public string operation, error;
            public bool operation_success;
            public double physics_time, real_time;
            public float time_scale;
            public bool anchor_immovable;
            public Vector3 articulation_root_position;
            public SideState[] sides;
        }

        void Start()
        {
            Time.fixedDeltaTime = .005f;
            Time.timeScale = 1f;
            Application.runInBackground = true;
            Application.targetFrameRate = 60;
            // Configure the fixture anchor once, before its first physics step.
            GetComponent<ArticulationBody>().immovable = true;
            directory = Path.GetFullPath(Argument("--gripper-bench-output",
                Path.Combine(Application.persistentDataPath, "aimdk-gripper-bench")));
            Directory.CreateDirectory(directory);
            commandPath = Path.Combine(directory, "command.json");
            observations = new StreamWriter(Path.Combine(directory, "physics.jsonl"), false);
            observations.AutoFlush = true;
            gripperShapes = new Collider[2][];
            originalMaterials = new PhysicMaterial[2][];
            for (int side = 0; side < 2; side++)
            {
                gripperShapes[side] = gripperBases[side].GetComponentsInChildren<Collider>();
                originalMaterials[side] = new PhysicMaterial[gripperShapes[side].Length];
                for (int index = 0; index < gripperShapes[side].Length; index++)
                {
                    PhysicMaterial source = gripperShapes[side][index].sharedMaterial;
                    originalMaterials[side][index] = source != null
                        ? new PhysicMaterial(source.name + " fixture copy")
                        {
                            staticFriction = source.staticFriction, dynamicFriction = source.dynamicFriction,
                            frictionCombine = source.frictionCombine, bounciness = source.bounciness,
                            bounceCombine = source.bounceCombine
                        }
                        : new PhysicMaterial("Default fixture friction");
                    gripperShapes[side][index].sharedMaterial = originalMaterials[side][index];
                }
                supportGoals[side] = supports[side].position;
                objects[side].gameObject.SetActive(false);
                supports[side].gameObject.SetActive(false);
            }
            WriteState();
        }

        static string Argument(string name, string fallback)
        {
            string[] args = Environment.GetCommandLineArgs();
            for (int index = 0; index + 1 < args.Length; index++)
                if (args[index] == name) return args[index + 1];
            return fallback;
        }

        void Update()
        {
            if (File.Exists(commandPath))
            {
                // The client replaces the complete command file atomically.
                FixtureCommand command = JsonUtility.FromJson<FixtureCommand>(File.ReadAllText(commandPath));
                if (command != null && command.request_id > completedRequest)
                {
                    completedRequest = command.request_id;
                    operation = command.operation;
                    operationSuccess = false;
                    error = "";
                    try { Apply(command); operationSuccess = true; }
                    catch (Exception exception) { error = exception.GetBaseException().Message; }
                    WriteState();
                }
            }
            if (Time.realtimeSinceStartupAsDouble >= nextWrite)
            {
                nextWrite = Time.realtimeSinceStartupAsDouble + .05;
                WriteState();
            }
        }

        void FixedUpdate()
        {
            for (int side = 0; side < 2; side++)
                if (supports[side].gameObject.activeInHierarchy)
                    supports[side].MovePosition(Vector3.MoveTowards(
                        supports[side].position, supportGoals[side], .3f * Time.fixedDeltaTime));
        }

        void Apply(FixtureCommand command)
        {
            if (command.side != "left" && command.side != "right" && command.side != "both")
                throw new ArgumentException("Fixture side must be left, right or both.");
            if (command.operation == "time_scale")
            {
                if (command.value != 0 && command.value != 1)
                    throw new ArgumentException("Fixture time scale must be zero or one.");
                Time.timeScale = command.value;
                return;
            }
            if (command.operation == "reset")
            {
                Time.timeScale = 1;
                handController.GetType().GetMethod("ResetArmPose").Invoke(handController, null);
            }
            Array sensors = (Array)handController.GetType().GetField("handContactSensors", Private)
                .GetValue(handController);
            for (int side = 0; side < 2; side++)
            {
                if (command.side != "both" && command.side != (side == 0 ? "left" : "right")) continue;
                switch (command.operation)
                {
                    case "empty":
                    case "reset":
                        objects[side].gameObject.SetActive(false);
                        supports[side].gameObject.SetActive(false);
                        RestoreFriction(side);
                        for (int jaw = side * 2; jaw < side * 2 + 2; jaw++)
                            if (sensors.GetValue(jaw) is Behaviour sensor) sensor.enabled = true;
                        break;
                    case "arrange":
                        float opening = (float)handController.GetType().GetMethod("MeasuredHandOpening", Private)
                            .Invoke(handController, new object[] { side == 1 });
                        if (opening < .9f)
                            throw new InvalidOperationException("Arrange requires the actual hand to be open first.");
                        // Arrangement occurs before closing and is never used to maintain a grasp.
                        Vector3 centre = gripperBases[side].TransformPoint(new Vector3(0, .125f, 0));
                        objects[side].gameObject.SetActive(true);
                        objects[side].position = centre;
                        objects[side].rotation = Quaternion.identity;
                        objects[side].velocity = objects[side].angularVelocity = Vector3.zero;
                        supports[side].gameObject.SetActive(true);
                        supports[side].position = centre - Vector3.up * .0275f;
                        supportGoals[side] = supports[side].position;
                        RestoreFriction(side);
                        break;
                    case "lower_support":
                        supportGoals[side] = supports[side].position - Vector3.up * .15f;
                        break;
                    case "slippery":
                        foreach (Collider shape in gripperShapes[side])
                            shape.sharedMaterial = new PhysicMaterial("Zero-friction test condition")
                            {
                                staticFriction = 0, dynamicFriction = 0,
                                frictionCombine = PhysicMaterialCombine.Minimum
                            };
                        objects[side].GetComponent<Collider>().sharedMaterial =
                            new PhysicMaterial("Zero-friction object")
                            {
                                staticFriction = 0, dynamicFriction = 0,
                                frictionCombine = PhysicMaterialCombine.Minimum
                            };
                        break;
                    case "disable_sensor":
                    case "enable_sensor":
                        for (int jaw = side * 2; jaw < side * 2 + 2; jaw++)
                        {
                            var sensor = sensors.GetValue(jaw) as Behaviour;
                            if (sensor == null) throw new InvalidOperationException("Fixture sensor is not bound.");
                            sensor.enabled = command.operation == "enable_sensor";
                        }
                        break;
                    default:
                        throw new ArgumentException("Unknown fixture operation: " + command.operation);
                }
            }
        }

        void RestoreFriction(int side)
        {
            for (int index = 0; index < gripperShapes[side].Length; index++)
                gripperShapes[side][index].sharedMaterial = originalMaterials[side][index];
            objects[side].GetComponent<Collider>().sharedMaterial = originalMaterials[side][0];
        }

        static object Field(object value, string name) => value.GetType().GetField(name).GetValue(value);

        void WriteState()
        {
            Type type = handController.GetType();
            Array grips = (Array)type.GetField("handGrips", Private).GetValue(handController);
            Array sensors = (Array)type.GetField("handContactSensors", Private).GetValue(handController);
            object sample = type.GetField("handSample", Private).GetValue(handController);
            var state = new FixtureState
            {
                completed_request = completedRequest, operation = operation,
                operation_success = operationSuccess, error = error,
                physics_time = Time.fixedTimeAsDouble, real_time = Time.realtimeSinceStartupAsDouble,
                time_scale = Time.timeScale, sides = new SideState[2],
                anchor_immovable = GetComponent<ArticulationBody>().immovable,
                articulation_root_position = transform.position
            };
            for (int side = 0; side < 2; side++)
            {
                object grip = grips.GetValue(side);
                var heldBody = grip.GetType().GetProperty("Body").GetValue(grip) as Rigidbody;
                var detail = new SideState
                {
                    side = side == 0 ? "left" : "right",
                    object_active = objects[side].gameObject.activeInHierarchy,
                    object_id = objects[side].GetInstanceID(),
                    observed_body_id = heldBody != null ? heldBody.GetInstanceID() : 0,
                    object_position = objects[side].position,
                    object_velocity = objects[side].velocity,
                    gripper_base_position = gripperBases[side].position,
                    support_y = supports[side].position.y,
                    has_grip = (bool)grip.GetType().GetProperty("HasGrip").GetValue(grip),
                    dropped = (bool)grip.GetType().GetProperty("Dropped").GetValue(grip)
                };
                var witness = objects[side].GetComponent<PhysicsObjectContactWitness>();
                detail.gripper_contacts = witness.ContactsUnder(gripperBases[side]);
                detail.support_contacts = witness.ContactsUnder(supports[side].transform);
                detail.floor_contacts = witness.ContactsUnder(catchFloor);
                if (sample != null)
                {
                    string prefix = side == 0 ? "left" : "right";
                    detail.hand_type = Convert.ToInt32(Field(Field(sample, prefix + "_hand_type"), "value"));
                    var values = (Array)Field(sample, prefix + "_hands");
                    if (values.Length > 0)
                    {
                        object value = values.GetValue(0);
                        detail.opening = Convert.ToSingle(Field(value, "position"));
                        detail.velocity = Convert.ToSingle(Field(value, "velocity"));
                        detail.effort = Convert.ToSingle(Field(value, "effort"));
                        detail.state = Convert.ToInt32(Field(value, "state"));
                    }
                }
                for (int jaw = 0; jaw < 2; jaw++)
                {
                    object sensor = sensors.GetValue(side * 2 + jaw);
                    if (sensor == null) continue;
                    object observed = sensor.GetType().GetMethod("Read").Invoke(sensor, null);
                    detail.sensors_available[jaw] = (bool)Field(observed, "available");
                    var contacts = (Array)Field(observed, "contacts");
                    detail.contacts[jaw] = contacts.Length;
                    foreach (object contact in contacts)
                    {
                        float gap = (float)Field(contact, "surface_gap_m");
                        if (detail.minimum_gap[jaw] < 0 || gap < detail.minimum_gap[jaw])
                            detail.minimum_gap[jaw] = gap;
                    }
                }
                state.sides[side] = detail;
            }
            string json = JsonUtility.ToJson(state);
            File.WriteAllText(Path.Combine(directory, "state.json"), json);
            observations?.WriteLine(json);
        }

        void OnDestroy()
        {
            observations?.Dispose();
            Time.timeScale = 1f;
        }
    }
}
