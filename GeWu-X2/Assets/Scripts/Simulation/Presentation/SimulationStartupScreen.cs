using System;
using System.Collections;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.UI;

namespace NavigationSimulation
{
    /// <summary>Loads the heavy simulation asynchronously and reports local readiness, never ROS readiness.</summary>
    public sealed class SimulationStartupScreen : MonoBehaviour
    {
        public static bool IsVisible { get; private set; }
        static SimulationStartupScreen instance;
        public const string SimulationScene = "ElderCareSimulation";
        public string sceneName = SimulationScene;
        Text phase, percentage, detail;
        RectTransform fill;
        CanvasGroup group;
        Button enter;
        bool loading;
        bool initialized;
        float startedAt;
        int lastPercentage = -1;
        RectTransform spinner, logoRect;
        bool terminalError, loadingPriorityChanged;
        UnityEngine.ThreadPriority previousLoadingPriority;
        static readonly Color Ink = new Color32(34, 52, 80, 255);
        static readonly Color Muted = new Color32(87, 108, 140, 255);

        void Awake()
        {
            if (instance != null && instance != this)
            {
                enabled = false;
                Destroy(gameObject);
                return;
            }
            instance = this;
            IsVisible = true;
            DontDestroyOnLoad(gameObject);
            DesktopTitleBar.Ensure();
            BuildScreen();
            SceneManager.sceneLoaded += OnSceneLoaded;
        }

        IEnumerator Start()
        {
            // Render the lightweight screen before scheduling the large scene.
            yield return null;
            if (!Application.isBatchMode)
                yield return new WaitForEndOfFrame();
            Debug.Log("[Startup] Loading screen visible.");
            yield return LoadSimulation();
        }

        IEnumerator LoadSimulation()
        {
            if (loading) yield break;
            loading = true;
            startedAt = Time.realtimeSinceStartup;
            if (!Application.CanStreamedLevelBeLoaded(sceneName))
            {
                ShowError("无法加载仿真场景", "请确认便携目录完整，然后重新启动应用。");
                yield break;
            }
            AsyncOperation operation = null;
            string error = null;
            previousLoadingPriority = Application.backgroundLoadingPriority;
            Application.backgroundLoadingPriority = UnityEngine.ThreadPriority.Low;
            loadingPriorityChanged = true;
            try { operation = SceneManager.LoadSceneAsync(sceneName, LoadSceneMode.Single); }
            catch (Exception exception) { error = exception.Message; }
            if (operation == null)
            {
                RestoreLoadingPriority();
                ShowError("场景加载失败", error ?? "未能创建加载任务。请查看 Logs/Player.log。");
                yield break;
            }
            operation.allowSceneActivation = false;
            while (operation.progress < .9f)
            {
                SetProgress(operation.progress / .9f * .85f, "正在加载仿真场景",
                    Time.realtimeSinceStartup - startedAt > 60f
                        ? "资源加载时间较长，可通过右上角关闭后重新启动。"
                        : "准备机器人、房间与护理物品");
                yield return null;
            }
            SetProgress(.88f, "正在初始化工作台", "连接本地设备与相机");
            yield return null;
            operation.allowSceneActivation = true;
            while (!operation.isDone) yield return null;
            RestoreLoadingPriority();

            CompetitionRuntimeController runtime = FindFirstObjectByType<CompetitionRuntimeController>();
            AimdkRgbdCameraPublisher sensor = FindFirstObjectByType<AimdkRgbdCameraPublisher>();
            if (runtime == null)
            {
                ShowError("仿真初始化失败", "缺少本地任务控制器。请查看 Logs/Player.log。");
                enter.gameObject.SetActive(true);
                yield break;
            }
            SetProgress(.94f, "正在恢复机器人站姿", "站稳后自动进入工作台 · 无需等待 ROS 算法");
            while (!CanEnterWorkspace(runtime.State, sensor != null && sensor.HasPreviewFrame))
            {
                if (sensor == null) sensor = FindFirstObjectByType<AimdkRgbdCameraPublisher>();
                if (runtime.State == CompetitionRuntimeController.RuntimeState.Failed ||
                    Time.realtimeSinceStartup - startedAt > 30f)
                {
                    phase.text = "准备过程需要检查";
                    detail.text = "可以进入工作台查看状态，或终止并重置机器人。";
                    enter.gameObject.SetActive(true);
                }
                yield return null;
            }
            SetProgress(1f, "工作台已就绪", "正在进入护理任务仿真");
            Debug.Log("[Startup] Local simulation ready; opening workspace.");
            yield return Dismiss();
        }

        public static bool CanEnterWorkspace(CompetitionRuntimeController.RuntimeState state, bool cameraReady) =>
            cameraReady && (state == CompetitionRuntimeController.RuntimeState.Ready ||
                state == CompetitionRuntimeController.RuntimeState.Running ||
                state == CompetitionRuntimeController.RuntimeState.Paused);

        void Update()
        {
            bool active = !terminalError && !enter.gameObject.activeSelf;
            spinner.gameObject.SetActive(active);
            if (!active) { logoRect.localScale = Vector3.one; return; }
            spinner.localRotation = Quaternion.Euler(0, 0, -Time.unscaledTime * 240f);
            logoRect.localScale = Vector3.one * (1f + .015f * Mathf.Sin(Time.unscaledTime * 2.5f));
        }

        void OnSceneLoaded(Scene scene, LoadSceneMode mode)
        {
            if (initialized || scene.name != sceneName) return;
            initialized = true;
            // AfterSceneLoad attributes run only for the initial scene. Reuse their
            // idempotent installers before Start runs on this asynchronously loaded scene.
            OmniHandGripperController.EnsureControllerExists();
            CompetitionRuntimeController.EnsureCompetitionRuntime();
            AimdkMotionController.Install();
            SimulationClockPublisher.EnsurePublisherExists();
            SimulationPerformanceRecorder.Install();
        }

        IEnumerator Dismiss()
        {
            enter.interactable = false;
            float since = Time.unscaledTime;
            while (Time.unscaledTime - since < .18f)
            {
                group.alpha = 1f - (Time.unscaledTime - since) / .18f;
                yield return null;
            }
            Destroy(gameObject);
        }

        void ShowError(string title, string message)
        {
            terminalError = true;
            phase.text = title;
            phase.color = new Color32(177, 50, 73, 255);
            detail.text = message;
            percentage.text = "!";
            Debug.LogError("[Startup] " + title + ": " + message);
        }

        void SetProgress(float progress, string title, string message)
        {
            int percent = Mathf.RoundToInt(Mathf.Clamp01(progress) * 100);
            if (percent != lastPercentage)
            {
                lastPercentage = percent;
                percentage.text = percent + "%";
                fill.anchorMax = new Vector2(progress, 1);
            }
            if (phase.text != title) phase.text = title;
            if (detail.text != message) detail.text = message;
        }

        void BuildScreen()
        {
            var canvas = gameObject.AddComponent<Canvas>();
            canvas.renderMode = RenderMode.ScreenSpaceOverlay;
            canvas.sortingOrder = 500;
            DesktopTitleBar.ConfigureScale(gameObject.AddComponent<CanvasScaler>());
            gameObject.AddComponent<GraphicRaycaster>();
            group = gameObject.AddComponent<CanvasGroup>();
            RectTransform background = DesktopTitleBar.Panel("StartupBackground", transform,
                Vector2.zero, Vector2.one, Vector2.zero, new Vector2(0, -DesktopTitleBar.Height),
                Color.white);
            var gradient = background.gameObject.AddComponent<CompetitionUiGradient>();
            gradient.left = new Color32(241, 248, 255, 255);
            gradient.right = new Color32(231, 238, 252, 255);
            var center = new GameObject("StartupContent", typeof(RectTransform));
            center.transform.SetParent(background, false);
            DesktopTitleBar.Position(center.GetComponent<RectTransform>(), new Vector2(.5f,.5f),
                Vector2.zero, new Vector2(720, 540));
            var logo = new GameObject("StartupLogo", typeof(RectTransform), typeof(RawImage));
            logo.transform.SetParent(center.transform, false);
            logo.GetComponent<RawImage>().texture = Resources.Load<Texture2D>("OperatorUi/GongxunAppIcon");
            logo.GetComponent<RawImage>().raycastTarget = false;
            DesktopTitleBar.Position(logo.GetComponent<RectTransform>(), new Vector2(.5f,.5f),
                new Vector2(0, 140), new Vector2(160,160));
            logoRect = logo.GetComponent<RectTransform>();
            PlaceLabel(center.transform, "Title", "灵犀 X2 护理任务仿真", 30, 16, Ink);
            PlaceLabel(center.transform, "Subtitle", "工训 · 机器人实践工作台", 16, -28, Muted);
            phase = PlaceLabel(center.transform, "Phase", "正在准备启动", 18, -94, Ink);
            var activity = new GameObject("LoadingSpinner", typeof(RectTransform), typeof(CompetitionUiGlyph));
            activity.transform.SetParent(center.transform, false);
            var glyph = activity.GetComponent<CompetitionUiGlyph>();
            glyph.symbol = CompetitionUiGlyph.Symbol.Spinner;
            glyph.color = new Color32(51,119,213,255);
            glyph.raycastTarget = false;
            spinner = activity.GetComponent<RectTransform>();
            DesktopTitleBar.Position(spinner, new Vector2(.5f,.5f), new Vector2(-144,-94), new Vector2(26,26));
            RectTransform track = DesktopTitleBar.Panel("ProgressTrack", center.transform,
                new Vector2(.5f,.5f), new Vector2(.5f,.5f),
                new Vector2(-250,-137), new Vector2(250,-131), new Color32(211,223,241,255));
            fill = DesktopTitleBar.Panel("ProgressFill", track, Vector2.zero, new Vector2(0,1),
                Vector2.zero, Vector2.zero, new Color32(51,119,213,255));
            percentage = PlaceLabel(center.transform, "Percentage", "0%", 13, -164, Muted);
            detail = PlaceLabel(center.transform, "Detail", "正在创建本地工作台", 14, -200, Muted);
            RectTransform button = DesktopTitleBar.Panel("EnterWorkspace", center.transform,
                new Vector2(.5f,.5f), new Vector2(.5f,.5f),
                new Vector2(-105,-264), new Vector2(105,-224), new Color32(221,233,252,255));
            enter = button.gameObject.AddComponent<AnimatedUiButton>();
            DesktopTitleBar.Label("Label", button, "进入工作台检查", 15, Ink);
            enter.onClick.AddListener(() => { StopAllCoroutines(); StartCoroutine(Dismiss()); });
            enter.gameObject.SetActive(false);
        }

        static Text PlaceLabel(Transform parent, string name, string text, int size, float y, Color color)
        {
            Text label = DesktopTitleBar.Label(name, parent, text, size, color);
            DesktopTitleBar.Position(label.rectTransform, new Vector2(.5f,.5f),
                new Vector2(0,y), new Vector2(700,42));
            return label;
        }

        void OnDestroy()
        {
            if (instance != this) return;
            SceneManager.sceneLoaded -= OnSceneLoaded;
            IsVisible = false;
            instance = null;
            RestoreLoadingPriority();
        }

        void RestoreLoadingPriority()
        {
            if (!loadingPriorityChanged) return;
            Application.backgroundLoadingPriority = previousLoadingPriority;
            loadingPriorityChanged = false;
        }
    }
}
