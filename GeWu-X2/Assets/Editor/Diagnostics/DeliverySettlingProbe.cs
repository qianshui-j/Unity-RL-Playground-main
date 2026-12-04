using System;
using System.Collections.Generic;
using System.IO;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace NavigationSimulation
{
    // Offline contact diagnosis. Uses the scene's actual cup mesh in an isolated
    // physics scene; it cannot move the Player or count as task validation.
    public static class DeliverySettlingProbe
    {
        struct CupGeometry
        {
            public Mesh mesh;
            public Vector3 scale;
            public Quaternion rotation;
        }

        [Serializable]
        public class Sample
        {
            public float tiltDegrees;
            public float yawDegrees;
            public float dropHeight;
            public float contactOffset;
            public float maximumSpeed;
            public float finalAngularSpeed;
            public float maximumLateAngularSpeed;
            public float longestStableSeconds;
            public float finalTiltDegrees;
            public bool sleeping;
        }

        [Serializable]
        public class Report
        {
            public string scope = "Isolated cup/tray contact only; no robot, grasp or delivery validation";
            public float physicsStep = .01f;
            public double elapsedWallSeconds;
            public List<Sample> samples = new List<Sample>();
        }

        public static void Run()
        {
            if (!Application.isBatchMode)
                throw new InvalidOperationException("Run this destructive temporary-scene probe in a batch Editor only");
            string output = "/tmp/x2-delivery-settling.json";
            string[] args = Environment.GetCommandLineArgs();
            for (int i = 0; i + 1 < args.Length; i++)
                if (args[i] == "--settling-probe-output")
                    output = args[i + 1];
            Scene source = EditorSceneManager.OpenScene("Assets/Scenes/ElderCareSimulation.unity");
            MeshCollider cup = null;
            foreach (GameObject root in source.GetRootGameObjects())
                foreach (MeshCollider candidate in root.GetComponentsInChildren<MeshCollider>(true))
                    if (candidate.name == "Cup")
                        cup = candidate;
            if (cup == null)
                throw new InvalidOperationException("Scene cup mesh collider is unavailable");
            var geometry = new CupGeometry { mesh = cup.sharedMesh,
                scale = cup.transform.lossyScale, rotation = cup.transform.rotation };
            float originalOffset = cup.contactOffset;
            var report = new Report();
            var timer = System.Diagnostics.Stopwatch.StartNew();
            foreach (float offset in new[] { originalOffset, .001f })
                foreach (float tilt in new[] { 0f, 9f })
                    foreach (float yaw in new[] { 0f, 45f, 90f })
                        foreach (float drop in new[] { .003f, .023f })
                            report.samples.Add(Simulate(geometry, offset, tilt, yaw, drop));
            report.elapsedWallSeconds = timer.Elapsed.TotalSeconds;
            File.WriteAllText(output, JsonUtility.ToJson(report, true) + "\n");
            Debug.Log($"Recorded {report.samples.Count} isolated settling cases to {output}");
        }

        static Sample Simulate(CupGeometry source, float offset, float tilt, float yaw, float drop)
        {
            SimulationMode previousMode = Physics.simulationMode;
            Physics.simulationMode = SimulationMode.Script;
            Scene scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            GameObject item = new GameObject("Cup probe");
            GameObject tray = new GameObject("Tray probe");
            var material = new PhysicMaterial("Target friction")
            {
                staticFriction = 1f,
                dynamicFriction = 1f,
                bounciness = 0f,
                frictionCombine = PhysicMaterialCombine.Maximum,
                bounceCombine = PhysicMaterialCombine.Minimum
            };
            try
            {
                SceneManager.MoveGameObjectToScene(item, scene);
                SceneManager.MoveGameObjectToScene(tray, scene);
                item.transform.localScale = source.scale;
                item.transform.rotation = Quaternion.Euler(tilt, yaw, 0f) * source.rotation;
                MeshCollider mesh = item.AddComponent<MeshCollider>();
                mesh.sharedMesh = source.mesh;
                mesh.convex = true;
                mesh.contactOffset = offset;
                mesh.sharedMaterial = material;
                BoxCollider support = tray.AddComponent<BoxCollider>();
                support.size = new Vector3(.24f, .08f, .15f);
                support.center = Vector3.down * .04f;
                Physics.SyncTransforms();
                item.transform.position = new Vector3(-mesh.bounds.center.x, drop - mesh.bounds.min.y, -mesh.bounds.center.z);
                Rigidbody body = item.AddComponent<Rigidbody>();
                body.mass = .15f;
                body.useGravity = true;
                body.interpolation = RigidbodyInterpolation.Interpolate;
                body.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
                body.maxDepenetrationVelocity = 1f;
                body.solverIterations = 32;
                body.solverVelocityIterations = 16;
                Physics.SyncTransforms();
                PhysicsScene physics = scene.GetPhysicsScene();
                var result = new Sample { tiltDegrees = tilt, yawDegrees = yaw, dropHeight = drop, contactOffset = offset };
                float stable = 0f;
                Vector3 localUp = Quaternion.Inverse(source.rotation) * Vector3.up;
                for (int step = 0; step < 1200; step++)
                {
                    physics.Simulate(.01f);
                    result.maximumSpeed = Mathf.Max(result.maximumSpeed, body.velocity.magnitude);
                    float angular = body.angularVelocity.magnitude;
                    if (step >= 200)
                    {
                        result.maximumLateAngularSpeed = Mathf.Max(result.maximumLateAngularSpeed, angular);
                        stable = angular <= .20f && body.velocity.magnitude <= .10f ? stable + .01f : 0f;
                        result.longestStableSeconds = Mathf.Max(result.longestStableSeconds, stable);
                    }
                }
                if (result.maximumSpeed < .01f)
                    throw new InvalidOperationException("Probe did not observe gravity-driven motion");
                result.finalAngularSpeed = body.angularVelocity.magnitude;
                result.finalTiltDegrees = Vector3.Angle(body.rotation * localUp, Vector3.up);
                result.sleeping = body.IsSleeping();
                return result;
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(item);
                UnityEngine.Object.DestroyImmediate(tray);
                UnityEngine.Object.DestroyImmediate(material);
                Physics.simulationMode = previousMode;
            }
        }
    }
}
