using UnityEngine;
using UnityEngine.EventSystems;
using System.Collections.Generic;

namespace NavigationSimulation
{
    /// <summary>Presentation camera only; never changes ROS sensor cameras or robot control.</summary>
    public sealed class CompetitionCameraController : MonoBehaviour
    {
        public CompetitionRuntimeController runtime;
        Camera sceneCamera;
        Transform robot;
        Vector3 overviewFocus;
        Vector3 overviewAngles;
        Bounds arenaBounds;
        Bounds topViewBounds;
        static readonly Quaternion DefaultTopViewRotation = Quaternion.Euler(90f, 0f, 0f);
        Vector2 orbit;
        Vector3 focusOffset;
        Vector2 previousPointer;
        Vector4 frameInsets = new Vector4(280f, 320f, 110f, 64f);
        [SerializeField] float graspYawDegrees = 270f;
        [SerializeField, Min(0.5f)] float graspDistance = 1.15f;
        Rect originalRect;
        bool originalOrthographic;
        float originalSize;
        RobotCameraFollow originalFollow;
        Color originalBackground;
        CameraClearFlags originalClearFlags;
        bool followWasEnabled;
        float zoom = 1f;
        bool dragging;
        bool panning;
        int dragButton = -1;
        int mode;
        public int CurrentMode => mode;
        public bool InputEnabled { get; set; } = true;
        readonly List<Renderer> floorTextRenderers = new List<Renderer>();

        void Start()
        {
            sceneCamera = Camera.main;
            if (sceneCamera == null)
                return;
            X02LocomotionAgent agent = GetComponentInChildren<X02LocomotionAgent>(true);
            if (agent == null)
                agent = FindFirstObjectByType<X02LocomotionAgent>();
            ArticulationBody body = agent != null ? agent.GetComponentInChildren<ArticulationBody>() : null;
            robot = body != null ? body.transform : (agent != null ? agent.transform : transform);
            originalRect = sceneCamera.rect;
            originalBackground = sceneCamera.backgroundColor;
            originalClearFlags = sceneCamera.clearFlags;
            sceneCamera.backgroundColor = new Color32(221, 231, 249, 255);
            sceneCamera.clearFlags = CameraClearFlags.SolidColor;
            originalOrthographic = sceneCamera.orthographic;
            originalSize = sceneCamera.orthographicSize;
            originalFollow = sceneCamera.GetComponent<RobotCameraFollow>();
            if (originalFollow != null)
            {
                followWasEnabled = originalFollow.enabled;
                originalFollow.enabled = false;
            }
            // Keep a fixed arena view spanning task landmarks, not the oversized ground mesh.
            overviewAngles = sceneCamera.transform.eulerAngles;
            overviewAngles.x = 50f;
            arenaBounds = new Bounds(robot.position, Vector3.zero);
            if (agent != null)
                foreach (Renderer renderer in agent.GetComponentsInChildren<Renderer>())
                    arenaBounds.Encapsulate(renderer.bounds);
            foreach (ElderCareTargetItem target in FindObjectsByType<ElderCareTargetItem>(FindObjectsSortMode.None))
            {
                arenaBounds.Encapsulate(target.transform.position);
                foreach (Renderer renderer in target.GetComponentsInChildren<Renderer>())
                    arenaBounds.Encapsulate(renderer.bounds);
            }
            if (runtime != null && runtime.deliveryCenter != null)
                arenaBounds.Encapsulate(runtime.deliveryCenter.position);
            // Models in this scene do not necessarily use metre-scale presentation geometry.
            // Relative padding avoids dwarfing the arena with a fixed multi-metre margin.
            float padding = Mathf.Max(arenaBounds.size.x, arenaBounds.size.z) * 0.08f;
            arenaBounds.Expand(new Vector3(padding, padding * 0.5f, padding));
            // Present the room's long axis horizontally in the wide central viewport.
            overviewAngles.y = arenaBounds.size.z > arenaBounds.size.x ? 70f : 20f;
            overviewFocus = arenaBounds.center;
            overviewFocus.y = Mathf.Lerp(arenaBounds.min.y, arenaBounds.center.y, 0.65f);
            topViewBounds = MeasureTopViewBounds(gameObject.scene.GetRootGameObjects(), arenaBounds);
            DiscoverFloorTextRenderers();
            SetMode(System.Array.IndexOf(System.Environment.GetCommandLineArgs(), "--grasp-view") >= 0 ? 3 : mode);
        }

        /// <param name="left">Insets in the UI's 1600 by 900 reference coordinates.</param>
        public void SetViewportInsets(float left, float right, float bottom, float top)
        {
            frameInsets = new Vector4(left, right, bottom, top);
        }

        public void SetMode(int value)
        {
            mode = Mathf.Clamp(value, 0, 3);
            orbit = Vector2.zero;
            focusOffset = Vector3.zero;
            zoom = 1f;
            dragging = false;
            panning = false;
            dragButton = -1;
            UpdateFloorTextVisibility();
            if (sceneCamera != null)
                sceneCamera.orthographic = mode == 2;
        }

        void LateUpdate()
        {
            if (sceneCamera == null || robot == null)
                return;
            if (mode == 3)
                UpdateFloorTextVisibility();
            float scale = Mathf.Sqrt(Screen.width / 1600f * Screen.height / 900f);
            float left = frameInsets.x * scale / Screen.width;
            float right = frameInsets.y * scale / Screen.width;
            float bottom = frameInsets.z * scale / Screen.height;
            float top = frameInsets.w * scale / Screen.height;
            sceneCamera.rect = new Rect(left, bottom, Mathf.Max(0.1f, 1f - left - right),
                Mathf.Max(0.1f, 1f - bottom - top));
            HandlePointer();
            Vector3 focus = mode == 0 ? overviewFocus : mode == 2 ? topViewBounds.center : robot.position;
            if (mode == 3 && runtime != null && runtime.ActiveTarget != null)
                focus = runtime.ActiveTarget.transform.position;
            focus += focusOffset;
            float pitch = mode == 0 ? overviewAngles.x : (mode == 2 ? 90f : 24f);
            float yaw = mode == 0 ? overviewAngles.y
                : (mode == 1 ? robot.eulerAngles.y + 25f : graspYawDegrees);
            pitch = mode == 2 ? 90f : Mathf.Clamp(pitch + orbit.y, 5f, 85f);
            // Euler orientation has a defined top-view up vector, including at exactly 90 degrees.
            Quaternion rotation = mode == 2
                ? Quaternion.AngleAxis(orbit.x, Vector3.up) * DefaultTopViewRotation
                : Quaternion.Euler(pitch, yaw + orbit.x, 0f);
            float distance = mode == 0 ? ArenaViewDistance(rotation) * 1.08f
                : mode == 2 ? Mathf.Max(3.2f, topViewBounds.size.magnitude)
                : (mode == 3 ? graspDistance : 3.2f);
            Vector3 position = focus - rotation * Vector3.forward * distance * (mode == 2 ? 1f : zoom);
            if (mode == 2)
                sceneCamera.orthographicSize = FittedOrthographicSize(topViewBounds, rotation,
                    sceneCamera.pixelRect.width / Mathf.Max(1f, sceneCamera.pixelRect.height)) * zoom;
            float blend = 1f - Mathf.Exp(-8f * Time.unscaledDeltaTime);
            sceneCamera.transform.SetPositionAndRotation(
                Vector3.Lerp(sceneCamera.transform.position, position, blend),
                Quaternion.Slerp(sceneCamera.transform.rotation, rotation, blend));
        }

        static Bounds MeasureTopViewBounds(GameObject[] roots, Bounds landmarks)
        {
            // The root plane is the complete arena. The similarly named plane
            // under santa is only the delivery surface and must not drive this view.
            Bounds bounds = landmarks;
            foreach (GameObject root in roots)
                if (root.name == "plane" && root.TryGetComponent(out BoxCollider floor))
                {
                    bounds = floor.bounds;
                    break;
                }
            foreach (GameObject root in roots)
                if ((root.name == "wall" || root.name.StartsWith("wall (", System.StringComparison.Ordinal)) &&
                    root.TryGetComponent(out BoxCollider wall))
                    bounds.Encapsulate(wall.bounds);
            bounds.Encapsulate(new Vector3(bounds.center.x, landmarks.max.y, bounds.center.z));
            return bounds;
        }

        static float FittedOrthographicSize(Bounds bounds, Quaternion rotation, float aspect)
        {
            Quaternion inverse = Quaternion.Inverse(rotation);
            float size = .01f;
            for (int x = -1; x <= 1; x += 2)
                for (int y = -1; y <= 1; y += 2)
                    for (int z = -1; z <= 1; z += 2)
                    {
                        Vector3 corner = inverse * Vector3.Scale(bounds.extents, new Vector3(x, y, z));
                        size = Mathf.Max(size, Mathf.Abs(corner.y),
                            Mathf.Abs(corner.x) / Mathf.Max(.01f, aspect));
                    }
            return size * 1.06f;
        }

        float ArenaViewDistance(Quaternion rotation)
        {
            float verticalTan = Mathf.Tan(sceneCamera.fieldOfView * Mathf.Deg2Rad * 0.5f);
            float horizontalTan = verticalTan * sceneCamera.pixelRect.width / sceneCamera.pixelRect.height;
            Quaternion inverse = Quaternion.Inverse(rotation);
            float distance = sceneCamera.nearClipPlane * 2f;
            Vector3 extents = arenaBounds.extents;
            for (int x = -1; x <= 1; x += 2)
                for (int y = -1; y <= 1; y += 2)
                    for (int z = -1; z <= 1; z += 2)
                    {
                        Vector3 corner = inverse * (Vector3.Scale(extents, new Vector3(x, y, z)) +
                            arenaBounds.center - overviewFocus);
                        distance = Mathf.Max(distance, Mathf.Abs(corner.x) * 1.06f / horizontalTan - corner.z,
                            Mathf.Abs(corner.y) * 1.06f / verticalTan - corner.z);
                    }
            return distance;
        }

        void DiscoverFloorTextRenderers()
        {
            foreach (ElderCareZoneMarker marker in FindObjectsByType<ElderCareZoneMarker>(
                FindObjectsInactive.Include, FindObjectsSortMode.None))
            {
                Transform label = marker.transform.Find("区域名称");
                Renderer renderer = label != null ? label.GetComponent<Renderer>() : null;
                if (renderer != null && !floorTextRenderers.Contains(renderer))
                    floorTextRenderers.Add(renderer);
            }
        }

        void UpdateFloorTextVisibility()
        {
            DiscoverFloorTextRenderers();
            foreach (Renderer renderer in floorTextRenderers)
                if (renderer != null)
                    renderer.enabled = mode != 3;
        }

        void HandlePointer()
        {
            if (!InputEnabled)
            {
                dragging = panning = false;
                dragButton = -1;
                return;
            }
            Vector2 pointer = Input.mousePosition;
            bool inside = sceneCamera.pixelRect.Contains(pointer);
            bool overUi = EventSystem.current != null && EventSystem.current.IsPointerOverGameObject();
            int pressedButton = Input.GetMouseButtonDown(0) ? 0
                : Input.GetMouseButtonDown(1) ? 1
                : Input.GetMouseButtonDown(2) ? 2 : -1;
            if (pressedButton >= 0 && inside && !overUi)
            {
                dragging = true;
                dragButton = pressedButton;
                panning = pressedButton == 1 || pressedButton == 2;
                previousPointer = pointer;
            }
            if (dragButton < 0 || !Input.GetMouseButton(dragButton) || !inside)
            {
                dragging = false;
                panning = false;
                dragButton = -1;
            }
            if (dragging)
            {
                Vector2 delta = pointer - previousPointer;
                if (panning)
                {
                    float distance = mode == 0 ? ArenaViewDistance(sceneCamera.transform.rotation)
                        : (mode == 3 ? graspDistance : 3.2f);
                    float worldPerPixel = sceneCamera.orthographic
                        ? 2f * sceneCamera.orthographicSize / Mathf.Max(1f, sceneCamera.pixelHeight)
                        : 2f * distance * zoom * Mathf.Tan(sceneCamera.fieldOfView * Mathf.Deg2Rad * 0.5f) /
                          Mathf.Max(1f, sceneCamera.pixelHeight);
                    Vector3 movement = (-sceneCamera.transform.right * delta.x -
                        sceneCamera.transform.up * delta.y) * worldPerPixel;
                    focusOffset += movement;
                    float maximumOffset = Mathf.Max(arenaBounds.size.x, arenaBounds.size.z);
                    focusOffset = Vector3.ClampMagnitude(focusOffset, maximumOffset);
                }
                else
                {
                    orbit += new Vector2(delta.x, -delta.y) * 0.25f;
                }
                previousPointer = pointer;
            }
            if (inside && !overUi)
                zoom = Mathf.Clamp(zoom * Mathf.Exp(-Input.mouseScrollDelta.y * 0.12f), 0.35f, 2.5f);
        }

        void OnDestroy()
        {
            if (sceneCamera != null)
            {
                sceneCamera.rect = originalRect;
                sceneCamera.backgroundColor = originalBackground;
                sceneCamera.clearFlags = originalClearFlags;
                sceneCamera.orthographic = originalOrthographic;
                sceneCamera.orthographicSize = originalSize;
            }
            if (originalFollow != null)
                originalFollow.enabled = followWasEnabled;
            foreach (Renderer renderer in floorTextRenderers)
                if (renderer != null)
                    renderer.enabled = true;
        }
    }
}
