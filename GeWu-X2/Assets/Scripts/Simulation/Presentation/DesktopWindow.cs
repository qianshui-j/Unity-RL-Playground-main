using System;
using System.Collections;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Owns the Player window; presentation never emulates maximize with fullscreen.</summary>
    public sealed class DesktopWindow : MonoBehaviour
    {
        public const int DefaultWidth = 1920;
        public const int DefaultHeight = 1080;
        public static DesktopWindow Instance { get; private set; }
        DesktopWindowNative native;
        float nextCheck;
        int sizeRequest;
        public bool Available => native != null && native.Available;
        public bool IsMaximized => Available && native.IsMaximized;

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
        static void Install()
        {
            if (Application.isBatchMode || Application.isEditor ||
                Array.IndexOf(Environment.GetCommandLineArgs(), "-parentHWND") >= 0)
                return;
            if (Instance == null)
                new GameObject("DesktopWindow").AddComponent<DesktopWindow>();
        }

        void Awake()
        {
            if (Instance != null) { Destroy(gameObject); return; }
            Instance = this;
            DontDestroyOnLoad(gameObject);
            native = new DesktopWindowNative();
            native.Refresh();
        }

        IEnumerator Start()
        {
            if (!Screen.fullScreen && !HasExplicitSize(Environment.GetCommandLineArgs()))
                yield return ResizeWindow(new Vector2Int(DefaultWidth, DefaultHeight), ++sizeRequest);
        }

        public void SetWindowSize(int width, int height)
        {
            StartCoroutine(ResizeWindow(new Vector2Int(width, height), ++sizeRequest));
        }

        IEnumerator ResizeWindow(Vector2Int requested, int request)
        {
            var display = Screen.mainWindowDisplayInfo;
            RectInt work = display.workArea;
            if (work.width <= 0 || work.height <= 0)
                work = new RectInt(0, 0,
                    Mathf.Max(1, display.width > 0 ? display.width : Screen.currentResolution.width),
                    Mathf.Max(1, display.height > 0 ? display.height : Screen.currentResolution.height));
            Vector2Int size = FitWindowSize(requested, new Vector2Int(work.width, work.height));
            if (IsMaximized) native.ToggleMaximize();
            Screen.SetResolution(size.x, size.y, FullScreenMode.Windowed);
            yield return null;
            if (request != sizeRequest) yield break;
            native?.Refresh();
            var position = new Vector2Int(work.x + (work.width - size.x) / 2,
                work.y + (work.height - size.y) / 2);
            yield return Screen.MoveMainWindowTo(in display, position);
        }

        public static Vector2Int FitWindowSize(Vector2Int requested, Vector2Int available)
        {
            requested.x = Mathf.Max(1, requested.x);
            requested.y = Mathf.Max(1, requested.y);
            available.x = Mathf.Max(1, available.x);
            available.y = Mathf.Max(1, available.y);
            int width = available.x - Mathf.Min(64, available.x / 10);
            int height = available.y - Mathf.Min(64, available.y / 10);
            float scale = Mathf.Min(1f, (float)width / requested.x, (float)height / requested.y);
            return new Vector2Int(Mathf.Max(1, Mathf.FloorToInt(requested.x * scale)),
                Mathf.Max(1, Mathf.FloorToInt(requested.y * scale)));
        }

        public static bool HasExplicitSize(string[] arguments)
        {
            foreach (string value in arguments)
            foreach (string name in new[] { "-screen-width", "-screen-height", "-parentHWND" })
                if (value.Equals(name, StringComparison.OrdinalIgnoreCase) ||
                    value.StartsWith(name + "=", StringComparison.OrdinalIgnoreCase))
                    return true;
            return false;
        }

        void Update()
        {
            if (native != null && native.CloseRequested)
            {
                Close();
                return;
            }
            native?.UpdateDrag();
            if (Time.unscaledTime < nextCheck) return;
            nextCheck = Time.unscaledTime + 0.5f;
            native?.Refresh();
        }

        public void Minimize() { if (Available) native.Minimize(); }
        public void ToggleMaximize()
        {
            if (Screen.fullScreen) { Screen.fullScreen = false; return; }
            if (Available) native.ToggleMaximize();
        }
        public void BeginDrag() { if (Available && !Screen.fullScreen) native.BeginDrag(); }
        public void Close()
        {
            if (Application.isEditor) return;
            ReleaseNativeWindow();
            Application.Quit();
        }

        // Remove reverse-P/Invoke callbacks before Unity starts shutting down Mono.
        // OnDestroy can run too late during an asynchronous scene-load exit.
        void OnApplicationQuit() => ReleaseNativeWindow();

        void ReleaseNativeWindow()
        {
            native?.Dispose();
            native = null;
        }

        void OnDestroy()
        {
            if (Instance != this) return;
            ReleaseNativeWindow();
            Instance = null;
        }
    }
}
