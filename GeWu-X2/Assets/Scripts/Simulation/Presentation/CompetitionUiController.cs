using System;
using System.Collections.Generic;
using System.Globalization;
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.UI;
using X02.Robotics.ROS2ZenohConnector;
using RosMessageTypes.Std;

namespace NavigationSimulation
{
    /// <summary>Local simulator controls and sensor previews.</summary>
    public sealed class CompetitionUiController : MonoBehaviour
    {
        public Font uiFont;

        static readonly Color Frame = new Color32(242, 246, 252, 255);
        static readonly Color Surface = Color.white;
        static readonly Color SurfaceRaised = new Color32(237, 242, 251, 255);
        static readonly Color Border = new Color32(215, 225, 241, 255);
        static readonly Color TextPrimary = new Color32(36, 54, 83, 255);
        static readonly Color TextMuted = new Color32(82, 103, 134, 255);
        static readonly Color Accent = new Color32(43, 101, 190, 255);
        static readonly Color AccentSurface = new Color32(231, 238, 253, 255);
        static readonly Color Green = new Color32(31, 129, 102, 255);
        static readonly Color Amber = new Color32(139, 91, 17, 255);
        static readonly Color Red = new Color32(188, 67, 85, 255);
        static readonly Color HeaderRaised = new Color32(230, 238, 251, 255);
        static readonly Color HeaderMuted = new Color32(82, 103, 134, 255);

        const float HeaderHeight = DesktopTitleBar.Height;
        const float LeftInset = 324f;
        const float RightInset = 340f;
        const float CollapsedFooter = 72f;
        const float ViewToolbarHeight = 64f;
        const float SceneTopInset = 142f;

        ROSConnection ros;
        CompetitionRuntimeController runtime;
        CompetitionPracticeScorer scorer;
        AimdkRgbdCameraPublisher rgbd;
        CompetitionWebSocketServer operatorServer;
        RawImage rgbPreview;
        RawImage depthPreview;
        AspectRatioFitter rgbAspect;
        AspectRatioFitter depthAspect;
        Material depthPreviewMaterial;
        int selectedTarget;
        readonly List<string> events = new List<string>();
        string lastEventKey = string.Empty;

        Text bridgeStatusText;
        Image bridgeStatusDot;
        Text operatorStatusText;
        Image operatorStatusDot;
        Text episodeText;
        Text timerText;
        Text resultHintText;
        Text judgeText;
        Text practiceScoreText;
        Text eventText;
        Text pauseButtonText;
        Button[] targetButtons;
        Button startButton;
        Button pauseButton;
        Button resetButton;
        InputField seedInput;
        uint presentedSeed = 42;
        RectTransform settingsPanel;
        InputField ipInput;
        InputField portInput;
        CompetitionCameraController cameraController;
        RectTransform leftPanel;
        RectTransform rightPanel;
        RectTransform eventPanel;
        RectTransform viewToolbar;
        bool panelsVisible = true;
        bool eventsExpanded;
        Text panelToggleText;
        Text eventToggleText;
        Text taskHintText;
        Text selectionText;
        Text timeLimitText;
        Text sceneModeText;
        Text eventTitleText;
        Image judgeIndicator;
        CompetitionUiGlyph[] targetGlyphs;
        Outline[] targetOutlines;
        Text[] targetLabels;
        Text[] targetSelectionMarks;
        Button[] viewButtons;
        CompetitionUiGlyph[] viewGlyphs;
        ScrollRect eventScroll;
        RectTransform eventViewport;
        RectTransform sceneHeader;
        RectTransform sceneHint;
        RectTransform leftGutter;
        RectTransform rightGutter;
        RectTransform footerBackground;
        RectTransform sceneTopFrame;
        RectTransform sceneBottomFrame;
        CompetitionUiGlyph startGlyph;
        CompetitionUiGradient startGradient;
        Canvas interfaceCanvas;
        Texture2D roundedTexture;
        Sprite roundedSprite;
        Font regularFont;
        int lastViewMode = -1;
        int lastScreenWidth;
        int lastScreenHeight;
        float nextPresentationUpdate;
        Text startLabel;
        Image startImage;
        CanvasGroup pauseGroup, resetGroup;
        Text settingsFeedback;
        CanvasGroup workspaceGroup;
        Text windowSizeHint;
        Text eventHelp;
        bool eventLayoutDirty;
        float panelsAnimation = 1f, historyAnimation, settingsAnimation;
        bool settingsOpen;
        CanvasGroup leftGroup, rightGroup, settingsGroup, historyGroup;
        RectTransform settingsCard;
        bool HistoryShown => eventsExpanded || historyAnimation > .001f;
        CanvasGroup summaryGroup;
        Text eventSummary;
        bool eventContentDirty = true, scrollToLatest = true;
        GameObject workspaceSelection;
        bool settingsFocusPending, returnKeyboardFocus;

        void Awake()
        {
            DesktopTitleBar.Ensure();
            runtime = GetComponent<CompetitionRuntimeController>();
            scorer = GetComponent<CompetitionPracticeScorer>();
            ros = ROSConnection.GetOrCreateInstance();
            ros.ShowHud = false;
            regularFont = Resources.Load<Font>("OperatorUi/NotoSansCJKsc-Regular");
            BuildInterface();
            DesktopTitleBar.UseWorkspaceBackground();
            workspaceGroup.interactable = !SimulationStartupScreen.IsVisible;
            rgbAspect = rgbPreview.GetComponent<AspectRatioFitter>();
            depthAspect = depthPreview.GetComponent<AspectRatioFitter>();
        }

        void Start()
        {
            if (scorer == null)
                scorer = GetComponent<CompetitionPracticeScorer>();
            rgbd = GetComponent<AimdkRgbdCameraPublisher>();
            operatorServer = GetComponent<CompetitionWebSocketServer>();
            if (operatorServer == null)
                operatorServer = gameObject.AddComponent<CompetitionWebSocketServer>();
            cameraController = gameObject.GetComponent<CompetitionCameraController>();
            if (cameraController == null)
                cameraController = gameObject.AddComponent<CompetitionCameraController>();
            cameraController.runtime = runtime;
            RefreshLayout();
            AddEvent("界面已就绪，等待仿真站姿稳定");
        }

        void Update()
        {
            if (SimulationStartupScreen.IsVisible) return;
            bool workspaceEnabled = !settingsOpen && settingsAnimation <= .001f;
            if (workspaceGroup.interactable != workspaceEnabled)
                workspaceGroup.interactable = workspaceEnabled;
            if (Screen.width != lastScreenWidth || Screen.height != lastScreenHeight)
                RefreshLayout();
            if (Input.GetKeyDown(KeyCode.F1))
                ToggleSettings();
            if (Input.GetKeyDown(KeyCode.Escape) && settingsOpen)
                SetSettingsVisible(false);
            bool workspaceKeys = !settingsOpen && settingsAnimation <= .001f;
            if (workspaceKeys && Input.GetKeyDown(KeyCode.F2))
            {
                panelsVisible = !panelsVisible;
                RefreshLayout();
            }
            if (workspaceKeys && Input.GetKeyDown(KeyCode.F3))
            {
                ToggleHistory();
            }
            if (workspaceKeys && Input.GetKeyDown(KeyCode.F5)) cameraController?.SetMode(0);
            if (workspaceKeys && Input.GetKeyDown(KeyCode.F6)) cameraController?.SetMode(1);
            if (workspaceKeys && Input.GetKeyDown(KeyCode.F7)) cameraController?.SetMode(2);
            if (workspaceKeys && Input.GetKeyDown(KeyCode.F8)) cameraController?.SetMode(3);
            AnimateInterface();
            if (Time.unscaledTime < nextPresentationUpdate) return;
            nextPresentationUpdate = Time.unscaledTime + .1f;
            RefreshPresentation();
        }

        void RefreshPresentation()
        {
            if (runtime != null && seedInput != null && !seedInput.isFocused &&
                runtime.Seed != presentedSeed)
            {
                seedInput.SetTextWithoutNotify(runtime.Seed.ToString(CultureInfo.InvariantCulture));
                presentedSeed = runtime.Seed;
            }
            bool bridgeConnected = ros != null && ros.HasConnectionThread &&
                !ros.HasConnectionError;
            SetStatus(bridgeStatusDot, bridgeStatusText, bridgeConnected,
                bridgeConnected ? "桥接 已连接" : "桥接 未连接");
            bool operatorListening = operatorServer != null && operatorServer.IsListening;
            SetStatus(operatorStatusDot, operatorStatusText, operatorListening,
                operatorListening ? "接口 已监听" : "接口 未监听");

            if (runtime != null)
            {
                if ((runtime.State == CompetitionRuntimeController.RuntimeState.Running ||
                     runtime.State == CompetitionRuntimeController.RuntimeState.Paused) &&
                    runtime.ActiveTargetIndex >= 0 && runtime.ActiveTargetIndex != selectedTarget)
                    SelectTarget(runtime.ActiveTargetIndex);
                episodeText.text = $"本局  #{runtime.EpisodeId:D3}";
                float displayedTime = scorer != null && scorer.Active && scorer.OfficialMode
                    ? scorer.ElapsedSeconds : runtime.ElapsedTimeSeconds;
                timerText.text = FormatTime(displayedTime);
                resultHintText.text = "仿真状态";
                judgeText.text = runtime.DeliveryCompleted
                    ? "递送完成\n目标已释放并稳定送达" : JudgeLabel(runtime.State, runtime.Detail);
                Color resultColor = runtime.State == CompetitionRuntimeController.RuntimeState.Failed
                    ? Red : runtime.DeliveryCompleted ? Green
                    : runtime.State == CompetitionRuntimeController.RuntimeState.Paused
                    ? Amber : TextMuted;
                judgeIndicator.color = resultColor;
                judgeText.color = resultColor == TextMuted ? TextPrimary : resultColor;
                timeLimitText.text = $"本局上限  {FormatTime(runtime.episodeTimeoutSeconds).Substring(0, 5)}";
            }
            if (practiceScoreText != null)
                practiceScoreText.text = scorer == null
                    ? "--"
                    : $"{scorer.Total}";

            bool allReady = runtime != null &&
                runtime.State == CompetitionRuntimeController.RuntimeState.Ready;
            bool idle = allReady;
            startButton.interactable = allReady;
            foreach (Button targetButton in targetButtons)
                targetButton.interactable = idle;
            seedInput.interactable = idle;
            pauseButton.interactable = runtime != null &&
                (runtime.State == CompetitionRuntimeController.RuntimeState.Running ||
                 runtime.State == CompetitionRuntimeController.RuntimeState.Paused);
            resetButton.interactable = runtime != null &&
                CanRequestReset(runtime.State);
            startGradient.enabled = startButton.interactable;
            startImage.color = startButton.interactable ? Color.white : SurfaceRaised;
            startLabel.color = startButton.interactable ? Color.white : TextMuted;
            startGlyph.color = startButton.interactable ? Color.white : TextMuted;
            pauseGroup.alpha = pauseButton.interactable ? 1f : 0.5f;
            resetGroup.alpha = resetButton.interactable ? 1f : 0.5f;
            pauseButtonText.text = runtime != null &&
                runtime.State == CompetitionRuntimeController.RuntimeState.Paused
                    ? "继续" : runtime != null && runtime.PauseRequested ? "取消暂停" : "暂停";
            taskHintText.text = runtime == null ? "等待仿真初始化"
                : runtime.DeliveryCompleted ? "任务已完成，可重置开始下一轮"
                : runtime.State == CompetitionRuntimeController.RuntimeState.Resetting ? "正在重置并恢复站姿"
                : runtime.State == CompetitionRuntimeController.RuntimeState.Paused
                    ? "任务已暂停，可继续执行"
                : runtime.PauseRequested ? "等待动作结束与物理停稳后暂停"
                : runtime.State == CompetitionRuntimeController.RuntimeState.Running ? "仿真运行中，右侧显示相机画面"
                : allReady ? "仿真已就绪，可以开始任务" : "请重置后开始下一轮";
            taskHintText.color = allReady ? Green : TextMuted;
            RefreshViewSelection();
            RefreshSensorPreviews();
            if (settingsPanel.gameObject.activeSelf)
                windowSizeHint.text = $"当前窗口  {Screen.width} × {Screen.height}";

            string eventKey = runtime == null
                ? string.Empty : runtime.State + runtime.Detail;
            if (eventKey != lastEventKey)
            {
                lastEventKey = eventKey;
                string detail = runtime != null ? TranslateDetail(runtime.Detail) : "等待状态";
                AddEvent(detail);
            }
        }

        void AnimateInterface()
        {
            float previousPanels = panelsAnimation, previousHistory = historyAnimation;
            float step = Time.unscaledDeltaTime / .18f;
            panelsAnimation = Mathf.MoveTowards(panelsAnimation, panelsVisible ? 1f : 0f, step);
            historyAnimation = Mathf.MoveTowards(historyAnimation, eventsExpanded ? 1f : 0f, step);
            if (panelsAnimation != previousPanels || historyAnimation != previousHistory)
                RefreshLayout();
            if (!settingsPanel.gameObject.activeSelf) return;
            settingsAnimation = Mathf.MoveTowards(settingsAnimation, settingsOpen ? 1f : 0f,
                Time.unscaledDeltaTime / (settingsOpen ? .16f : .12f));
            float reveal = Mathf.SmoothStep(0, 1, settingsAnimation);
            settingsGroup.alpha = reveal;
            settingsCard.localScale = Vector3.one * Mathf.Lerp(.98f, 1f, reveal);
            settingsGroup.interactable = settingsOpen && settingsAnimation >= .99f;
            if (settingsGroup.interactable && settingsFocusPending)
            {
                settingsFocusPending = false;
                EventSystem.current?.SetSelectedGameObject(ipInput.gameObject);
            }
            if (!settingsOpen && settingsAnimation == 0f)
            {
                settingsGroup.blocksRaycasts = false;
                settingsPanel.gameObject.SetActive(false);
                workspaceGroup.interactable = true;
                if (cameraController != null) cameraController.InputEnabled = true;
                if (EventSystem.current != null && workspaceSelection != null &&
                    workspaceSelection.activeInHierarchy)
                {
                    Selectable selected = workspaceSelection.GetComponent<Selectable>();
                    if (selected != null && selected.IsInteractable())
                    {
                        BaseEventData data = returnKeyboardFocus
                            ? new BaseEventData(EventSystem.current)
                            : new PointerEventData(EventSystem.current);
                        EventSystem.current.SetSelectedGameObject(workspaceSelection, data);
                    }
                }
            }
        }

        void LateUpdate()
        {
            if (!eventLayoutDirty) return;
            eventLayoutDirty = false;
            // CanvasScaler has now applied the final window size for this frame.
            RefreshEventText();
        }

        void SendCommand(string command)
        {
            if (runtime == null)
                return;
            uint seed = 42;
            if (seedInput != null)
                uint.TryParse(seedInput.text, NumberStyles.Integer,
                    CultureInfo.InvariantCulture, out seed);
            TriggerResponse result = runtime.ExecuteOperatorCommand(command, selectedTarget, seed);
            AddEvent(result.success ? CommandLabel(command) : result.message);
            RefreshPresentation();
        }

        void HandleSeedInputCommitted(string raw)
        {
            if (runtime == null || runtime.State != CompetitionRuntimeController.RuntimeState.Ready)
                return;
            if (!uint.TryParse(raw, NumberStyles.Integer, CultureInfo.InvariantCulture, out uint seed))
            {
                seedInput.SetTextWithoutNotify(runtime.Seed.ToString(CultureInfo.InvariantCulture));
                presentedSeed = runtime.Seed;
                return;
            }
            if (seed == runtime.Seed)
                return;
            TriggerResponse result = runtime.ExecuteOperatorCommand("set_seed", selectedTarget, seed);
            presentedSeed = runtime.Seed;
            if (result.success)
            {
                lastEventKey = runtime.State + runtime.Detail;
                string layoutNote = runtime.Seed == 42u
                    ? "默认基线布局"
                    : runtime.ObstacleLayoutValid
                        ? $"家具布局可达（第 {runtime.ObstacleLayoutAttempts} 次预检通过）"
                        : "家具布局预检未通过，已回退基线";
                AddEvent($"种子 {runtime.Seed} 已应用 · {layoutNote}");
            }
            else
            {
                AddEvent(result.message);
            }
            RefreshPresentation();
        }

        void SelectTarget(int index)
        {
            selectedTarget = Mathf.Clamp(index, 0, targetButtons.Length - 1);
            for (int i = 0; i < targetButtons.Length; i++)
            {
                bool selected = i == selectedTarget;
                targetButtons[i].GetComponent<Image>().color =
                    selected ? AccentSurface : SurfaceRaised;
                targetOutlines[i].effectColor = selected ? Accent : Border;
                targetGlyphs[i].color = selected ? Accent : TextMuted;
                targetLabels[i].color = selected ? Accent : TextPrimary;
                targetSelectionMarks[i].text = selected ? "已选" : $"0{i + 1}";
                targetSelectionMarks[i].color = selected ? Accent : TextMuted;
            }
            selectionText.text = $"当前目标  /  {TargetLabel(selectedTarget)}";
            AddEvent($"已选择 {TargetLabel(selectedTarget)}");
        }

        void TogglePause()
        {
            SendCommand(runtime != null &&
                (runtime.PauseRequested || runtime.State == CompetitionRuntimeController.RuntimeState.Paused)
                    ? "resume" : "pause");
        }

        static bool CanRequestReset(CompetitionRuntimeController.RuntimeState state) =>
            state != CompetitionRuntimeController.RuntimeState.Resetting;

        void Reconnect()
        {
            if (ros == null || !int.TryParse(portInput.text, out int port) ||
                port <= 0 || port > 65535 || string.IsNullOrWhiteSpace(ipInput.text))
            {
                settingsFeedback.text = "请输入有效的桥接地址和端口（1–65535）";
                return;
            }
            ros.Disconnect();
            ros.Connect(ipInput.text.Trim(), port);
            SetSettingsVisible(false);
            AddEvent($"正在连接 {ipInput.text.Trim()}:{port}");
        }

        void ToggleSettings()
        {
            SetSettingsVisible(!settingsOpen);
        }

        void SetSettingsVisible(bool visible)
        {
            if (visible && !settingsPanel.gameObject.activeSelf)
                workspaceSelection = EventSystem.current != null
                    ? EventSystem.current.currentSelectedGameObject : null;
            settingsOpen = visible;
            EventSystem.current?.SetSelectedGameObject(null);
            workspaceGroup.interactable = false;
            if (cameraController != null) cameraController.InputEnabled = false;
            if (visible && ros != null)
            {
                ipInput.text = ros.RosIPAddress;
                portInput.text = ros.RosPort.ToString();
                settingsFeedback.text = "";
            }
            if (visible)
            {
                foreach (ScrollRect scroll in workspaceGroup.GetComponentsInChildren<ScrollRect>(true))
                {
                    scroll.StopMovement();
                    if (EventSystem.current == null) continue;
                    var pointer = new PointerEventData(EventSystem.current);
                    scroll.OnEndDrag(pointer);
                    scroll.verticalScrollbar?.OnPointerUp(pointer);
                    scroll.horizontalScrollbar?.OnPointerUp(pointer);
                }
                windowSizeHint.text = $"当前窗口  {Screen.width} × {Screen.height}";
                settingsPanel.gameObject.SetActive(true);
                settingsGroup.blocksRaycasts = true;
                settingsFocusPending = true;
            }
            else returnKeyboardFocus = !Input.GetMouseButtonUp(0);
            settingsGroup.interactable = false;
        }

        void ToggleHistory()
        {
            eventsExpanded = !eventsExpanded;
            if (eventsExpanded) scrollToLatest = true;
            RefreshLayout();
        }

        void BuildInterface()
        {
            interfaceCanvas = CreateCanvas();
            var workspace = new GameObject("WorkspaceContent", typeof(RectTransform), typeof(CanvasGroup));
            workspace.transform.SetParent(interfaceCanvas.transform, false);
            var workspaceRect = workspace.GetComponent<RectTransform>();
            workspaceRect.anchorMin = Vector2.zero;
            workspaceRect.anchorMax = Vector2.one;
            workspaceRect.offsetMin = workspaceRect.offsetMax = Vector2.zero;
            workspaceGroup = workspace.GetComponent<CanvasGroup>();
            Transform root = workspace.transform;
            leftGutter = CreatePanel("LeftGutter", root, Vector2.zero, new Vector2(0, 1),
                new Vector2(0, 0), new Vector2(LeftInset, -HeaderHeight), Frame);
            rightGutter = CreatePanel("RightGutter", root, new Vector2(1, 0), Vector2.one,
                new Vector2(-RightInset, 0), new Vector2(0, -HeaderHeight), Frame);
            CreatePanel("LeftEdge", root, Vector2.zero, new Vector2(0, 1),
                Vector2.zero, new Vector2(18, -HeaderHeight), Frame);
            CreatePanel("RightEdge", root, new Vector2(1, 0), Vector2.one,
                new Vector2(-18, 0), new Vector2(0, -HeaderHeight), Frame);
            RectTransform top = CreatePanel("TopBar", root,
                new Vector2(0, 1), Vector2.one, new Vector2(0, -HeaderHeight), Vector2.zero,
                DesktopTitleBar.BackgroundColor);
            CreatePanel("HeaderRule", top, Vector2.zero, new Vector2(1, 0),
                Vector2.zero, new Vector2(0, 1), new Color32(179, 197, 226, 255));
            CreateStatusChip(top, "Bridge", -588, out bridgeStatusDot, out bridgeStatusText);
            CreateStatusChip(top, "Operator", -448, out operatorStatusDot, out operatorStatusText);
            bridgeStatusText.text = "桥接 连接中";
            operatorStatusText.text = "接口 启动中";
            Button settings = CreateButton("Settings", top, "设置", HeaderRaised, ToggleSettings);
            settings.GetComponentInChildren<Text>().color = TextPrimary;
            Place(settings.GetComponent<RectTransform>(), new Vector2(1, 0.5f),
                new Vector2(1, 0.5f), new Vector2(-252, 0), new Vector2(92, 36));
            PlaceButtonIcon(settings, CompetitionUiGlyph.Symbol.Settings, TextMuted, 18);
            Button panelToggle = CreateButton("TogglePanels", top, "收起侧栏", HeaderRaised, () =>
            {
                panelsVisible = !panelsVisible;
                RefreshLayout();
            });
            panelToggleText = panelToggle.GetComponentInChildren<Text>();
            panelToggleText.color = TextPrimary;
            Place(panelToggle.GetComponent<RectTransform>(), new Vector2(1, 0.5f),
                new Vector2(1, 0.5f), new Vector2(-654, 0), new Vector2(104, 36));

            leftPanel = CreatePanel("TaskPanel", root, Vector2.zero, new Vector2(0, 1),
                new Vector2(18, 112), new Vector2(306, -100), Surface, true);
            rightPanel = CreatePanel("StatusPanel", root, new Vector2(1, 0), Vector2.one,
                new Vector2(-322, 112), new Vector2(-18, -100), Surface, true);
            leftGroup = leftPanel.gameObject.AddComponent<CanvasGroup>();
            rightGroup = rightPanel.gameObject.AddComponent<CanvasGroup>();
            AddCardOutline(leftPanel, Border);
            AddCardOutline(rightPanel, Border);
            AddCardShadow(leftPanel);
            AddCardShadow(rightPanel);
            RectTransform left = CreateScrollContent(leftPanel, "TaskContent", 420);
            ScrollRect taskScroll = leftPanel.GetComponent<ScrollRect>();
            taskScroll.viewport.offsetMin = new Vector2(10, 238);
            taskScroll.verticalScrollbar.GetComponent<RectTransform>().offsetMin = new Vector2(-7, 238);
            RectTransform actions = CreatePanel("TaskActions", leftPanel, Vector2.zero, new Vector2(1, 0),
                new Vector2(10, 10), new Vector2(-10, 230), Surface);
            RectTransform right = CreateScrollContent(rightPanel, "StatusContent", 664);
            CreateText("TaskHeader", left, "任务控制", 19, FontStyle.Bold,
                TextAnchor.MiddleLeft, new Vector2(12, -12), new Vector2(-12, 30), true);
            taskHintText = CreateText("TaskHint", left, "等待仿真初始化", 12, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(12, -48), new Vector2(-12, 30), true, TextMuted);
            CreateText("TargetHint", left, "选择护理物品", 13, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(12, -86), new Vector2(-12, 24), true, TextMuted);
            targetButtons = new Button[4];
            targetGlyphs = new CompetitionUiGlyph[4];
            targetOutlines = new Outline[4];
            targetLabels = new Text[4];
            targetSelectionMarks = new Text[4];
            CompetitionUiGlyph.Symbol[] symbols =
            {
                CompetitionUiGlyph.Symbol.Cup, CompetitionUiGlyph.Symbol.Bottle,
                CompetitionUiGlyph.Symbol.MedicineBox, CompetitionUiGlyph.Symbol.Milk
            };
            for (int i = 0; i < targetButtons.Length; i++)
            {
                int captured = i;
                Button button = CreateButton($"Target{i}", left, "", SurfaceRaised,
                    () => SelectTarget(captured));
                PlaceColumns(button.GetComponent<RectTransform>(), 118 + i / 2 * 106,
                    94, i % 2, 2, 12, 10);
                targetButtons[i] = button;
                targetOutlines[i] = AddCardOutline(button.GetComponent<RectTransform>(), Border);
                targetGlyphs[i] = CreateGlyph("ObjectIcon", button.transform, symbols[i], TextMuted,
                    new Vector2(0, 1), new Vector2(30, -30), new Vector2(32, 32));
                targetLabels[i] = CreateText("ObjectName", button.transform, TargetLabel(i), 15,
                    FontStyle.Bold, TextAnchor.MiddleLeft,
                    new Vector2(14, -59), new Vector2(-10, 26), true);
                targetSelectionMarks[i] = CreateText("Selection", button.transform, $"0{i + 1}", 10,
                    FontStyle.Normal, TextAnchor.UpperRight,
                    new Vector2(54, -15), new Vector2(-12, 20), true, TextMuted);
            }
            CreateText("SeedHint", left, "随机种子", 13, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(12, -338), new Vector2(94, 38), true, TextMuted);
            seedInput = CreateInput("SeedInput", left, "42");
            seedInput.contentType = InputField.ContentType.IntegerNumber;
            seedInput.characterLimit = 10;
            seedInput.onEndEdit.AddListener(HandleSeedInputCommitted);
            PlaceTop(seedInput.GetComponent<RectTransform>(), 338, 40, 128, 12);
            CreateText("SeedHelp", left, "回车即时应用，42 为基线布局", 11, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(12, -386), new Vector2(-12, 22), true, TextMuted);
            CreateDivider(actions, 0, 12);
            selectionText = CreateText("SelectedTarget", actions, "当前目标  /  水杯", 13,
                FontStyle.Normal, TextAnchor.MiddleLeft,
                new Vector2(12, -8), new Vector2(-12, 24), true, Accent);
            startButton = CreateButton("Start", actions, "开始任务", Color.white, () => SendCommand("start"));
            startLabel = startButton.GetComponentInChildren<Text>();
            startImage = startButton.GetComponent<Image>();
            startGradient = AddPrimaryGradient(startButton);
            PlaceTop(startButton.GetComponent<RectTransform>(), 40, 48, 12, 12);
            startButton.GetComponentInChildren<Text>().color = Color.white;
            startButton.GetComponentInChildren<Text>().fontSize = 16;
            startGlyph = PlaceButtonIcon(startButton, CompetitionUiGlyph.Symbol.Play, Color.white, 24);
            pauseButton = CreateButton("Pause", actions, "暂停", SurfaceRaised, TogglePause);
            pauseGroup = pauseButton.GetComponent<CanvasGroup>();
            PlaceTop(pauseButton.GetComponent<RectTransform>(), 100, 40, 12, 12);
            pauseButtonText = pauseButton.GetComponentInChildren<Text>();
            pauseButtonText.color = Amber;
            PlaceButtonIcon(pauseButton, CompetitionUiGlyph.Symbol.Pause, Amber, 18);
            resetButton = CreateButton("Reset", actions, "终止并重置", SurfaceRaised,
                () => SendCommand("reset"));
            resetGroup = resetButton.GetComponent<CanvasGroup>();
            resetButton.GetComponentInChildren<Text>().color = Red;
            PlaceTop(resetButton.GetComponent<RectTransform>(), 152, 40, 12, 12);
            PlaceButtonIcon(resetButton, CompetitionUiGlyph.Symbol.Reset, Red, 20);
            CreateText("TaskKeys", actions, "F2 隐藏侧栏   ·   F3 事件记录", 11, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(12, -202), new Vector2(-12, 18), true, TextMuted);

            CreateText("StatusHeader", right, "RGB-D 实时画面", 19, FontStyle.Bold,
                TextAnchor.MiddleLeft, new Vector2(12, -12), new Vector2(-12, 30), true);
            CreateText("StatusHint", right, "头部相机 · RGB / 深度", 12, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(12, -48), new Vector2(-12, 24), true, TextMuted);
            rgbPreview = CreateSensorPreview("RgbPreview", right, 80, 116);
            depthPreview = CreateSensorPreview("DepthPreview", right, 208, 116);
            Shader depthShader = Resources.Load<Shader>("OperatorUi/DepthPreview");
            if (depthShader != null)
            {
                depthPreviewMaterial = new Material(depthShader);
                depthPreview.material = depthPreviewMaterial;
            }
            RectTransform timeCard = CreatePanel("TimeCard", right,
                new Vector2(0, 1), new Vector2(1, 1),
                new Vector2(12, -463), new Vector2(-12, -336), Frame, true);
            CreateText("TimerHint", timeCard, "任务计时", 12, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(16, -10), new Vector2(-16, 25), true, TextMuted);
            episodeText = CreateText("Episode", timeCard, "本局  #001", 11, FontStyle.Normal,
                TextAnchor.MiddleRight, new Vector2(112, -10), new Vector2(-16, 25), true, TextMuted);
            timerText = CreateText("Timer", timeCard, "00:00.0", 38, FontStyle.Bold,
                TextAnchor.MiddleLeft, new Vector2(14, -38), new Vector2(-14, 57), true);
            timeLimitText = CreateText("TimeLimit", timeCard, "本局上限  --:--", 11, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(16, -96), new Vector2(-16, 22), true, TextMuted);
            RectTransform scoreCard = CreatePanel("ScoreCard", right,
                new Vector2(0, 1), new Vector2(1, 1),
                new Vector2(12, -531), new Vector2(-12, -475), SurfaceRaised, true);
            CreateText("ScoreHint", scoreCard, "实时得分", 13, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(16, 0), new Vector2(-96, 0), false, TextMuted);
            practiceScoreText = CreateText("PracticeScore", scoreCard, "0", 25, FontStyle.Bold,
                TextAnchor.MiddleRight, new Vector2(132, 0), new Vector2(-18, 0), false, Amber);
            RectTransform resultCard = CreatePanel("ResultCard", right,
                new Vector2(0, 1), new Vector2(1, 1),
                new Vector2(12, -646), new Vector2(-12, -543), Frame, true);
            RectTransform resultDot = CreatePanel("ResultDot", resultCard,
                new Vector2(0, 1), new Vector2(0, 1),
                new Vector2(16, -26), new Vector2(23, -19), TextMuted, true);
            judgeIndicator = resultDot.GetComponent<Image>();
            resultHintText = CreateText("JudgeHint", resultCard, "裁判结果", 12, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(31, -10), new Vector2(-16, 25), true, TextMuted);
            judgeText = CreateText("Judge", resultCard, "等待任务", 14, FontStyle.Bold,
                TextAnchor.UpperLeft, new Vector2(16, -43), new Vector2(-16, 53), true);

            sceneTopFrame = CreatePanel("SceneTopFrame", root,
                new Vector2(0, 1), Vector2.one,
                new Vector2(LeftInset, -158), new Vector2(-RightInset, -HeaderHeight), Frame);
            sceneBottomFrame = CreatePanel("SceneBottomFrame", root,
                Vector2.zero, new Vector2(1, 0),
                new Vector2(LeftInset, 94), new Vector2(-RightInset, 172), Frame);
            sceneHeader = CreatePanel("SceneHeader", root, new Vector2(0, 1), Vector2.one,
                new Vector2(LeftInset + 14, -133), new Vector2(-RightInset - 14, -98), Color.clear);
            sceneHeader.GetComponent<Image>().raycastTarget = false;
            sceneModeText = CreateText("SceneMode", sceneHeader, "场景预览  /  全景", 15, FontStyle.Bold,
                TextAnchor.MiddleLeft, Vector2.zero, new Vector2(-180, 0));
            CreateText("SceneLive", sceneHeader, "护理递送 · 实时仿真", 11, FontStyle.Normal,
                TextAnchor.MiddleRight, new Vector2(200, 0), Vector2.zero, false, TextMuted);
            sceneHint = CreatePanel("SceneHint", root, new Vector2(0, 1), Vector2.one,
                new Vector2(LeftInset + 14, -152), new Vector2(-RightInset - 14, -132), Color.clear);
            sceneHint.GetComponent<Image>().raycastTarget = false;
            CreateText("CameraHint", sceneHint, "拖动旋转  ·  右键平移  ·  滚轮缩放", 11,
                FontStyle.Normal, TextAnchor.MiddleLeft, Vector2.zero, Vector2.zero, false, TextMuted);
            viewToolbar = CreatePanel("ViewToolbar", root,
                new Vector2(0.5f, 0), new Vector2(0.5f, 0),
                new Vector2(-268, 110), new Vector2(248, 158), Surface, true);
            AddCardOutline(viewToolbar, Border);
            string[] viewLabels = { "全景", "跟随", "俯视", "抓取" };
            CompetitionUiGlyph.Symbol[] viewSymbols =
            {
                CompetitionUiGlyph.Symbol.Overview, CompetitionUiGlyph.Symbol.Follow,
                CompetitionUiGlyph.Symbol.Top, CompetitionUiGlyph.Symbol.Grasp
            };
            viewButtons = new Button[4];
            viewGlyphs = new CompetitionUiGlyph[4];
            for (int i = 0; i < viewLabels.Length; i++)
            {
                int mode = i;
                Button button = CreateButton($"View{i}", viewToolbar, $"{viewLabels[i]}  F{i + 5}",
                    Surface, () => cameraController?.SetMode(mode));
                Place(button.GetComponent<RectTransform>(), new Vector2(0, 0.5f),
                    new Vector2(0, 0.5f), new Vector2(69 + i * 126, 0), new Vector2(120, 36));
                button.GetComponentInChildren<Text>().fontSize = 12;
                viewButtons[i] = button;
                viewGlyphs[i] = PlaceButtonIcon(button, viewSymbols[i], TextMuted, 18);
            }

            footerBackground = CreatePanel("FooterBackground", root, Vector2.zero, new Vector2(1, 0),
                Vector2.zero, new Vector2(0, 94), Frame);
            // The toolbar stays above the footer when the history expands.
            viewToolbar.SetAsLastSibling();
            eventPanel = CreatePanel("EventBar", root, Vector2.zero, new Vector2(1, 0),
                new Vector2(18, 14), new Vector2(-18, 82), Surface, true);
            AddCardOutline(eventPanel, Border);
            CreateGlyph("HistoryIcon", eventPanel, CompetitionUiGlyph.Symbol.History, TextMuted,
                new Vector2(0, 1), new Vector2(26, -23), new Vector2(20, 20));
            eventTitleText = CreateText("EventTitle", eventPanel, "事件记录", 12, FontStyle.Bold,
                TextAnchor.MiddleLeft, new Vector2(47, -8), new Vector2(116, 30), true, TextMuted);
            eventHelp = CreateText("HistoryHelp", eventPanel, "滚轮查看历史记录 · 最新记录在底部", 12,
                FontStyle.Normal, TextAnchor.MiddleLeft, new Vector2(180, -8),
                new Vector2(-140, 30), true, TextMuted);
            Button eventToggle = CreateButton("ExpandEvents", eventPanel, "展开  F3", SurfaceRaised, ToggleHistory);
            eventToggleText = eventToggle.GetComponentInChildren<Text>();
            eventToggleText.fontSize = 12;
            Place(eventToggle.GetComponent<RectTransform>(), new Vector2(1, 1),
                new Vector2(1, 1), new Vector2(-64, -23), new Vector2(94, 30));
            RectTransform summary = CreatePanel("EventSummaryViewport", eventPanel, Vector2.zero, Vector2.one,
                new Vector2(173, 8), new Vector2(-138, -8), Color.clear);
            summary.gameObject.AddComponent<RectMask2D>();
            summaryGroup = summary.gameObject.AddComponent<CanvasGroup>();
            summaryGroup.blocksRaycasts = false;
            eventSummary = CreateText("EventSummary", summary, "", 13, FontStyle.Normal,
                TextAnchor.MiddleLeft, Vector2.zero, Vector2.zero, false, TextPrimary);
            eventSummary.supportRichText = true;
            eventSummary.horizontalOverflow = HorizontalWrapMode.Overflow;
            eventViewport = CreatePanel("EventViewport", eventPanel, Vector2.zero, Vector2.one,
                new Vector2(173, 16), new Vector2(-138, -17), Color.clear);
            eventViewport.gameObject.AddComponent<RectMask2D>();
            historyGroup = eventViewport.gameObject.AddComponent<CanvasGroup>();
            eventViewport.GetComponent<Image>().raycastTarget = true;
            eventText = CreateText("Events", eventViewport, "", 13, FontStyle.Normal,
                TextAnchor.UpperLeft, Vector2.zero, Vector2.zero, false, TextPrimary);
            eventText.supportRichText = true;
            eventText.lineSpacing = 1.35f;
            RectTransform eventContent = eventText.rectTransform;
            eventContent.anchorMin = new Vector2(0, 1);
            eventContent.anchorMax = Vector2.one;
            eventContent.pivot = new Vector2(0.5f, 1);
            eventContent.anchoredPosition = Vector2.zero;
            eventContent.sizeDelta = Vector2.zero;
            eventScroll = eventViewport.gameObject.AddComponent<ScrollRect>();
            eventScroll.viewport = eventViewport;
            eventScroll.content = eventContent;
            eventScroll.horizontal = false;
            eventScroll.movementType = ScrollRect.MovementType.Clamped;
            eventScroll.scrollSensitivity = 28;

            BuildSettings(interfaceCanvas.transform);
            SelectTarget(0);
            RefreshLayout();
        }

        void RefreshLayout()
        {
            lastScreenWidth = Screen.width;
            lastScreenHeight = Screen.height;
            float panels = Mathf.SmoothStep(0, 1, panelsAnimation);
            Vector2 historyReveal = HistoryReveal(historyAnimation);
            float historyWidth = historyReveal.x, history = historyReveal.y;
            float leftInset = Mathf.Lerp(18, LeftInset, panels);
            float rightInset = Mathf.Lerp(18, RightInset, panels);
            float bottom = Mathf.Lerp(CollapsedFooter, 240f, history);
            bool showPanels = panelsAnimation > .001f;
            leftPanel.gameObject.SetActive(showPanels);
            rightPanel.gameObject.SetActive(showPanels);
            leftGutter.gameObject.SetActive(showPanels);
            rightGutter.gameObject.SetActive(showPanels);
            leftGroup.alpha = rightGroup.alpha = panels;
            leftGroup.interactable = rightGroup.interactable = panelsVisible && panelsAnimation >= .99f;
            leftGroup.blocksRaycasts = rightGroup.blocksRaycasts = leftGroup.interactable;
            leftGutter.offsetMax = new Vector2(leftInset, -HeaderHeight);
            rightGutter.offsetMin = new Vector2(-rightInset, 0);
            footerBackground.offsetMin = new Vector2(historyWidth * panels * LeftInset, 0);
            footerBackground.offsetMax = new Vector2(-historyWidth * panels * RightInset, bottom);
            sceneTopFrame.offsetMin = new Vector2(leftInset, -SceneTopInset);
            sceneTopFrame.offsetMax = new Vector2(-rightInset, -HeaderHeight);
            sceneBottomFrame.offsetMin = new Vector2(leftInset, bottom);
            sceneBottomFrame.offsetMax = new Vector2(-rightInset, bottom + ViewToolbarHeight);
            // Once history has cleared the sides, extend both panels into the
            // vacated footer space. Reverse in the opposite order when closing.
            float panelBottom = Mathf.Lerp(CollapsedFooter + 18, 14, history);
            float leftSlide = LeftInset * (1f - panels), rightSlide = RightInset * (1f - panels);
            leftPanel.offsetMin = new Vector2(18 - leftSlide, panelBottom);
            leftPanel.offsetMax = new Vector2(306 - leftSlide, -100);
            rightPanel.offsetMin = new Vector2(-322 + rightSlide, panelBottom);
            rightPanel.offsetMax = new Vector2(-18 + rightSlide, -100);
            eventPanel.offsetMin = new Vector2(18 + historyWidth * panels * (LeftInset - 4), 14);
            eventPanel.offsetMax = new Vector2(-18 - historyWidth * panels * (RightInset - 4), bottom - 12);
            float center = (leftInset - rightInset) * .5f;
            viewToolbar.offsetMin = new Vector2(center - 258, bottom + 8);
            viewToolbar.offsetMax = new Vector2(center + 258, bottom + 56);
            sceneHeader.offsetMin = new Vector2(leftInset + 14, -120);
            sceneHeader.offsetMax = new Vector2(-rightInset - 14, -90);
            sceneHint.offsetMin = new Vector2(leftInset + 14, -140);
            sceneHint.offsetMax = new Vector2(-rightInset - 14, -120);
            panelToggleText.text = panelsVisible ? "收起侧栏" : "展开侧栏";
            eventToggleText.text = eventsExpanded ? "收起  F3" : "展开  F3";
            bool showHistory = HistoryShown;
            eventHelp.gameObject.SetActive(showHistory);
            eventHelp.canvasRenderer.SetAlpha(history);
            summaryGroup.alpha = 1f - historyWidth;
            summaryGroup.gameObject.SetActive(historyWidth < .999f);
            historyGroup.alpha = Mathf.Clamp01(history * 2f);
            historyGroup.blocksRaycasts = eventsExpanded && historyAnimation >= .99f;
            eventViewport.gameObject.SetActive(showHistory);
            float historyTop = Mathf.Min(50, Mathf.Max(0, bottom - 40));
            eventViewport.offsetMin = new Vector2(24, 14);
            eventViewport.offsetMax = new Vector2(-24, -historyTop);
            eventScroll.vertical = showHistory;
            eventLayoutDirty = true;
            cameraController?.SetViewportInsets(leftInset, rightInset, bottom + ViewToolbarHeight, SceneTopInset);
        }

        static Vector2 HistoryReveal(float progress)
        {
            // Contract horizontally while still below the sidebars, then grow vertically.
            return new Vector2(Mathf.SmoothStep(0, 1, Mathf.Clamp01(progress / .35f)),
                Mathf.SmoothStep(0, 1, Mathf.Clamp01((progress - .35f) / .65f)));
        }

        void RefreshViewSelection()
        {
            int mode = cameraController != null ? cameraController.CurrentMode : 0;
            if (mode == lastViewMode)
                return;
            lastViewMode = mode;
            string[] labels = { "全景", "跟随", "俯视", "抓取" };
            sceneModeText.text = $"场景预览  /  {labels[mode]}视角";
            for (int i = 0; i < viewButtons.Length; i++)
            {
                bool selected = i == mode;
                viewButtons[i].GetComponent<Image>().color = selected ? AccentSurface : Surface;
                viewButtons[i].GetComponentInChildren<Text>().color = selected ? Accent : TextMuted;
                viewGlyphs[i].color = selected ? Accent : TextMuted;
            }
        }

        void BuildSettings(Transform parent)
        {
            settingsPanel = CreatePanel("SettingsOverlay", parent, Vector2.zero, Vector2.one,
                Vector2.zero, Vector2.zero, new Color32(33, 53, 88, 112));
            Button dismiss = settingsPanel.gameObject.AddComponent<Button>();
            dismiss.transition = Selectable.Transition.None;
            dismiss.navigation = new Navigation { mode = Navigation.Mode.None };
            dismiss.onClick.AddListener(() => SetSettingsVisible(false));
            RectTransform card = CreatePanel("SettingsPanel", settingsPanel,
                new Vector2(0.5f, 0.5f), new Vector2(0.5f, 0.5f),
                new Vector2(-242, -278), new Vector2(242, 278), Surface, true);
            settingsCard = card;
            settingsGroup = settingsPanel.gameObject.AddComponent<CanvasGroup>();
            settingsGroup.alpha = 0;
            settingsGroup.interactable = settingsGroup.blocksRaycasts = false;
            AddCardOutline(card, Border);
            AddCardShadow(card);
            // Consume clicks on the card so only the surrounding dimmer dismisses it.
            // A non-selectable event sink avoids disabled-button tint leaking into
            // the card while its parent CanvasGroup is fading in.
            card.gameObject.AddComponent<EventTrigger>();
            CreateGlyph("SettingsIcon", card, CompetitionUiGlyph.Symbol.Settings, Accent,
                new Vector2(0, 1), new Vector2(38, -43), new Vector2(27, 27));
            CreateText("SettingsTitle", card, "连接与显示", 21, FontStyle.Bold,
                TextAnchor.MiddleLeft, new Vector2(62, -24), new Vector2(-65, 34), true);
            CreateText("SettingsSubtitle", card, "桥接连接不代表 ROS 算法已就绪", 12, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(24, -64), new Vector2(-24, 23), true, TextMuted);
            Button close = CreateButton("CloseSettings", card, "", SurfaceRaised,
                () => SetSettingsVisible(false));
            Place(close.GetComponent<RectTransform>(), Vector2.one, Vector2.one,
                new Vector2(-36, -40), new Vector2(32, 32));
            CreateGlyph("Close", close.transform, CompetitionUiGlyph.Symbol.Close, TextMuted,
                new Vector2(0.5f, 0.5f), Vector2.zero, new Vector2(19, 19));
            CreateText("IpLabel", card, "Zenoh 桥接地址", 12, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(24, -104), new Vector2(-24, 22), true, TextMuted);
            ipInput = CreateInput("IpInput", card, ros != null ? ros.RosIPAddress : "127.0.0.1");
            PlaceTop(ipInput.GetComponent<RectTransform>(), 132, 42, 24, 24);
            CreateText("PortLabel", card, "端口", 12, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(24, -190), new Vector2(-24, 22), true, TextMuted);
            portInput = CreateInput("PortInput", card, ros != null ? ros.RosPort.ToString() : "7447");
            portInput.contentType = InputField.ContentType.IntegerNumber;
            portInput.characterLimit = 5;
            PlaceTop(portInput.GetComponent<RectTransform>(), 218, 42, 24, 24);
            settingsFeedback = CreateText("ConnectionFeedback", card, "", 12, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(24, -261), new Vector2(-24, 18), true, Red);
            Button reconnect = CreateButton("Reconnect", card, "重新连接", Color.white, Reconnect);
            AddPrimaryGradient(reconnect);
            reconnect.GetComponentInChildren<Text>().color = Color.white;
            PlaceTop(reconnect.GetComponent<RectTransform>(), 280, 44, 24, 24);
            CreateDivider(card, 346, 24);
            CreateText("DisplayLabel", card, "显示设置", 13, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(24, -363), new Vector2(-24, 24), true, TextMuted);
            Button smallWindow = CreateButton("Window720", card, "1280 × 720", SurfaceRaised,
                () => SetWindowSize(1280, 720));
            PlaceColumns(smallWindow.GetComponent<RectTransform>(), 397, 40, 0, 3, 24, 10);
            Button largeWindow = CreateButton("Window900", card, "1600 × 900", SurfaceRaised,
                () => SetWindowSize(1600, 900));
            PlaceColumns(largeWindow.GetComponent<RectTransform>(), 397, 40, 1, 3, 24, 10);
            Button fullHdWindow = CreateButton("Window1080", card, "1920 × 1080", SurfaceRaised,
                () => SetWindowSize(1920, 1080));
            PlaceColumns(fullHdWindow.GetComponent<RectTransform>(), 397, 40, 2, 3, 24, 10);
            Button recommended = CreateButton("RecommendedWindow", card, "推荐窗口", SurfaceRaised,
                () => SetWindowSize(DesktopWindow.DefaultWidth, DesktopWindow.DefaultHeight));
            PlaceColumns(recommended.GetComponent<RectTransform>(), 451, 40, 0, 2, 24, 12);
            Button fullscreen = CreateButton("Fullscreen", card, "切换全屏", SurfaceRaised,
                () => Screen.fullScreen = !Screen.fullScreen);
            PlaceButtonIcon(fullscreen, CompetitionUiGlyph.Symbol.Fullscreen, TextMuted, 18);
            PlaceColumns(fullscreen.GetComponent<RectTransform>(), 451, 40, 1, 2, 24, 12);
            windowSizeHint = CreateText("WindowSizeHint", card, "", 12, FontStyle.Normal,
                TextAnchor.MiddleCenter, new Vector2(24, -492), new Vector2(-24, 20), true, TextMuted);
            CreateText("SettingsKeys", card, "F1 设置 · Esc 关闭 · 双击标题最大化", 11, FontStyle.Normal,
                TextAnchor.MiddleCenter, new Vector2(24, -516), new Vector2(-24, 22), true, TextMuted);
            settingsPanel.gameObject.SetActive(false);
        }

        static void SetWindowSize(int width, int height)
        {
            if (DesktopWindow.Instance != null) DesktopWindow.Instance.SetWindowSize(width, height);
            else Screen.SetResolution(width, height, FullScreenMode.Windowed);
        }

        Canvas CreateCanvas()
        {
            GameObject canvasObject = new GameObject("CompetitionUI", typeof(RectTransform),
                typeof(Canvas), typeof(CanvasScaler), typeof(GraphicRaycaster));
            Canvas canvas = canvasObject.GetComponent<Canvas>();
            canvas.renderMode = RenderMode.ScreenSpaceOverlay;
            canvas.sortingOrder = 100;
            CanvasScaler scaler = canvasObject.GetComponent<CanvasScaler>();
            scaler.uiScaleMode = CanvasScaler.ScaleMode.ScaleWithScreenSize;
            scaler.referenceResolution = new Vector2(1600, 900);
            scaler.matchWidthOrHeight = 0.5f;
            if (FindFirstObjectByType<EventSystem>() == null)
                new GameObject("EventSystem", typeof(EventSystem), typeof(StandaloneInputModule));
            return canvas;
        }

        RectTransform CreatePanel(string name, Transform parent, Vector2 anchorMin,
            Vector2 anchorMax, Vector2 offsetMin, Vector2 offsetMax, Color color, bool rounded = false)
        {
            GameObject item = new GameObject(name, typeof(RectTransform), typeof(Image));
            item.transform.SetParent(parent, false);
            RectTransform rect = item.GetComponent<RectTransform>();
            rect.anchorMin = anchorMin;
            rect.anchorMax = anchorMax;
            rect.offsetMin = offsetMin;
            rect.offsetMax = offsetMax;
            Image image = item.GetComponent<Image>();
            image.color = color;
            if (rounded)
                ApplyRoundedImage(image);
            return rect;
        }

        void ApplyRoundedImage(Image image)
        {
            if (roundedSprite == null)
            {
                roundedSprite = RoundedUiSurface.CreateSprite();
                roundedTexture = roundedSprite.texture;
            }
            image.sprite = roundedSprite;
            image.type = Image.Type.Sliced;
        }

        Outline AddCardOutline(RectTransform card, Color color)
        {
            Outline outline = card.gameObject.AddComponent<Outline>();
            outline.effectColor = color;
            outline.effectDistance = new Vector2(0.75f, -0.75f);
            outline.useGraphicAlpha = true;
            return outline;
        }

        static void AddCardShadow(RectTransform card)
        {
            Shadow shadow = card.gameObject.AddComponent<Shadow>();
            shadow.effectColor = new Color32(36, 64, 111, 12);
            shadow.effectDistance = new Vector2(0, -3);
            shadow.useGraphicAlpha = true;
        }

        CompetitionUiGradient AddPrimaryGradient(Button button)
        {
            CompetitionUiGradient gradient = button.gameObject.AddComponent<CompetitionUiGradient>();
            gradient.left = new Color32(39, 132, 198, 255);
            gradient.right = new Color32(89, 96, 183, 255);
            return gradient;
        }

        void CreateDivider(Transform parent, float top, float padding)
        {
            RectTransform divider = CreatePanel("Divider", parent,
                new Vector2(0, 1), new Vector2(1, 1),
                new Vector2(padding, -top - 1), new Vector2(-padding, -top), Border);
            divider.GetComponent<Image>().raycastTarget = false;
        }

        RectTransform CreateScrollContent(RectTransform parent, string name, float height)
        {
            RectTransform viewport = CreatePanel(name + "Viewport", parent,
                Vector2.zero, Vector2.one, new Vector2(10, 10), new Vector2(-10, -10), Color.clear);
            viewport.gameObject.AddComponent<RectMask2D>();
            GameObject item = new GameObject(name, typeof(RectTransform));
            item.transform.SetParent(viewport, false);
            RectTransform content = item.GetComponent<RectTransform>();
            content.anchorMin = new Vector2(0, 1);
            content.anchorMax = Vector2.one;
            content.pivot = new Vector2(0.5f, 1);
            content.sizeDelta = new Vector2(0, height);
            content.anchoredPosition = Vector2.zero;
            ScrollRect scroll = parent.gameObject.AddComponent<ScrollRect>();
            scroll.viewport = viewport;
            scroll.content = content;
            scroll.horizontal = false;
            scroll.movementType = ScrollRect.MovementType.Clamped;
            scroll.scrollSensitivity = 30;
            RectTransform track = CreatePanel(name + "Scrollbar", parent,
                new Vector2(1, 0), Vector2.one,
                new Vector2(-7, 18), new Vector2(-3, -18), Color.clear);
            RectTransform handle = CreatePanel("Handle", track, Vector2.zero, Vector2.one,
                Vector2.zero, Vector2.zero, Border, true);
            Scrollbar scrollbar = track.gameObject.AddComponent<Scrollbar>();
            scrollbar.direction = Scrollbar.Direction.BottomToTop;
            scrollbar.handleRect = handle;
            scrollbar.targetGraphic = handle.GetComponent<Image>();
            scroll.verticalScrollbar = scrollbar;
            scroll.verticalScrollbarVisibility = ScrollRect.ScrollbarVisibility.AutoHide;
            return content;
        }

        CompetitionUiGlyph CreateGlyph(string name, Transform parent, CompetitionUiGlyph.Symbol symbol,
            Color color, Vector2 anchor, Vector2 position, Vector2 size)
        {
            GameObject item = new GameObject(name, typeof(RectTransform), typeof(CompetitionUiGlyph));
            item.transform.SetParent(parent, false);
            CompetitionUiGlyph glyph = item.GetComponent<CompetitionUiGlyph>();
            glyph.symbol = symbol;
            glyph.color = color;
            glyph.raycastTarget = false;
            Place(item.GetComponent<RectTransform>(), anchor, anchor, position, size);
            return glyph;
        }

        CompetitionUiGlyph PlaceButtonIcon(Button button, CompetitionUiGlyph.Symbol symbol,
            Color color, float size)
        {
            Text label = button.GetComponentInChildren<Text>();
            label.rectTransform.offsetMin = new Vector2(33, 2);
            label.rectTransform.offsetMax = new Vector2(-8, -2);
            if (size <= 20)
                label.fontSize = Mathf.Min(label.fontSize, 13);
            return CreateGlyph("Icon", button.transform, symbol, color,
                new Vector2(0, 0.5f), new Vector2(20, 0), new Vector2(size, size));
        }

        static void PlaceColumns(RectTransform rect, float top, float height, int column,
            int columns, float padding, float gap)
        {
            rect.anchorMin = new Vector2(column / (float)columns, 1);
            rect.anchorMax = new Vector2((column + 1f) / columns, 1);
            rect.pivot = new Vector2(0.5f, 1);
            rect.offsetMin = new Vector2(column == 0 ? padding : gap * 0.5f, -top - height);
            rect.offsetMax = new Vector2(-(column == columns - 1 ? padding : gap * 0.5f), -top);
        }

        void OnDestroy()
        {
            if (depthPreviewMaterial != null)
                Destroy(depthPreviewMaterial);
            if (interfaceCanvas != null)
                Destroy(interfaceCanvas.gameObject);
            if (roundedSprite != null)
                Destroy(roundedSprite);
            if (roundedTexture != null)
                Destroy(roundedTexture);
        }

        Text CreateText(string name, Transform parent, string value, int size,
            FontStyle style, TextAnchor alignment, Vector2 offsetMin, Vector2 offsetMax,
            bool topAnchored = false, Color? color = null)
        {
            GameObject item = new GameObject(name, typeof(RectTransform), typeof(Text));
            item.transform.SetParent(parent, false);
            Text text = item.GetComponent<Text>();
            text.font = style == FontStyle.Normal && regularFont != null ? regularFont
                : uiFont != null ? uiFont : Resources.GetBuiltinResource<Font>("Arial.ttf");
            text.text = value;
            text.fontSize = Mathf.Max(12, size);
            // The serialized title face is already bold; avoid applying synthetic bold twice.
            text.fontStyle = text.font == uiFont && uiFont != null ? FontStyle.Normal : style;
            text.alignment = alignment;
            text.color = color ?? TextPrimary;
            text.horizontalOverflow = HorizontalWrapMode.Wrap;
            text.verticalOverflow = VerticalWrapMode.Truncate;
            RectTransform rect = item.GetComponent<RectTransform>();
            if (topAnchored)
            {
                PlaceTop(rect, -offsetMin.y, offsetMax.y, offsetMin.x,
                    offsetMax.x > 0 ? 0 : -offsetMax.x);
                if (offsetMax.x > 0)
                {
                    rect.anchorMax = rect.anchorMin;
                    rect.sizeDelta = new Vector2(offsetMax.x, offsetMax.y);
                    rect.anchoredPosition = new Vector2(offsetMin.x + offsetMax.x * 0.5f, offsetMin.y);
                }
            }
            else
            {
                rect.anchorMin = Vector2.zero;
                rect.anchorMax = Vector2.one;
                rect.offsetMin = offsetMin;
                rect.offsetMax = offsetMax;
            }
            text.raycastTarget = false;
            return text;
        }

        Button CreateButton(string name, Transform parent, string label, Color color,
            UnityEngine.Events.UnityAction action,
            TextAnchor alignment = TextAnchor.MiddleCenter)
        {
            GameObject item = new GameObject(name, typeof(RectTransform), typeof(Image), typeof(AnimatedUiButton), typeof(CanvasGroup));
            item.transform.SetParent(parent, false);
            Image image = item.GetComponent<Image>();
            image.color = color;
            ApplyRoundedImage(image);
            Button button = item.GetComponent<Button>();
            ColorBlock colors = button.colors;
            colors.normalColor = Color.white;
            colors.highlightedColor = new Color(0.96f, 0.98f, 1f, 1f);
            colors.pressedColor = new Color(0.9f, 0.94f, 0.99f, 1f);
            colors.selectedColor = new Color(0.90f, 0.94f, 1f, 1f);
            colors.disabledColor = Color.white;
            colors.fadeDuration = 0.12f;
            button.colors = colors;
            button.onClick.AddListener(action);
            Text text = CreateText("Label", item.transform, label, 14, FontStyle.Bold,
                alignment, new Vector2(alignment == TextAnchor.MiddleLeft ? 14 : 4, 3),
                new Vector2(-8, -3));
            text.raycastTarget = false;
            return button;
        }

        InputField CreateInput(string name, Transform parent, string value)
        {
            GameObject item = new GameObject(name, typeof(RectTransform), typeof(Image), typeof(InputField));
            item.transform.SetParent(parent, false);
            Image image = item.GetComponent<Image>();
            image.color = Frame;
            ApplyRoundedImage(image);
            AddCardOutline(item.GetComponent<RectTransform>(), Border);
            Text text = CreateText("Text", item.transform, value, 14, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(12, 2), new Vector2(-10, -2));
            InputField input = item.GetComponent<InputField>();
            input.targetGraphic = image;
            input.textComponent = text;
            input.text = value;
            input.caretColor = TextPrimary;
            input.selectionColor = new Color(Accent.r, Accent.g, Accent.b, 0.4f);
            ColorBlock colors = input.colors;
            colors.highlightedColor = new Color(0.97f, 0.98f, 1f, 1f);
            colors.selectedColor = new Color(0.93f, 0.96f, 1f, 1f);
            colors.disabledColor = Color.white;
            input.colors = colors;
            return input;
        }

        void CreateStatusChip(Transform parent, string label, float x,
            out Image dot, out Text text)
        {
            RectTransform chip = CreatePanel(label + "Chip", parent,
                new Vector2(1, 0.5f), new Vector2(1, 0.5f), new Vector2(x, -18),
                new Vector2(x + 130, 18), HeaderRaised, true);
            RectTransform dotRect = CreatePanel("Dot", chip, new Vector2(0, 0.5f),
                new Vector2(0, 0.5f), new Vector2(11, -3), new Vector2(17, 3), TextMuted, true);
            dot = dotRect.GetComponent<Image>();
            text = CreateText("Text", chip, label, 12, FontStyle.Normal,
                TextAnchor.MiddleLeft, new Vector2(24, 0), new Vector2(-5, 0), false, TextPrimary);
        }

        static void Place(RectTransform rect, Vector2 anchorMin, Vector2 anchorMax,
            Vector2 anchoredPosition, Vector2 sizeDelta)
        {
            rect.anchorMin = anchorMin;
            rect.anchorMax = anchorMax;
            rect.pivot = new Vector2(0.5f, 0.5f);
            rect.anchoredPosition = anchoredPosition;
            rect.sizeDelta = sizeDelta;
        }

        static void PlaceTop(RectTransform rect, float top, float height,
            float left, float right)
        {
            rect.anchorMin = new Vector2(0, 1);
            rect.anchorMax = new Vector2(1, 1);
            rect.pivot = new Vector2(0.5f, 1);
            rect.offsetMin = new Vector2(left, -top - height);
            rect.offsetMax = new Vector2(-right, -top);
        }

        void SetStatus(Image dot, Text text, bool online, string status)
        {
            dot.color = online ? Green : Amber;
            text.text = status;
            text.color = online ? TextPrimary : HeaderMuted;
        }

        RawImage CreateSensorPreview(string name, Transform parent, float top, float height)
        {
            RectTransform panel = CreatePanel(name + "Frame", parent,
                new Vector2(0, 1), new Vector2(1, 1),
                new Vector2(12, -top - height), new Vector2(-12, -top), TextPrimary);
            GameObject image = new GameObject(name, typeof(RectTransform), typeof(RawImage),
                typeof(AspectRatioFitter));
            image.transform.SetParent(panel, false);
            RawImage preview = image.GetComponent<RawImage>();
            preview.raycastTarget = false;
            AspectRatioFitter fitter = image.GetComponent<AspectRatioFitter>();
            fitter.aspectMode = AspectRatioFitter.AspectMode.FitInParent;
            fitter.aspectRatio = 16f / 9f;
            return preview;
        }

        void RefreshSensorPreviews()
        {
            if (rgbd == null)
                return;
            rgbPreview.texture = rgbd.RgbPreview;
            depthPreview.texture = rgbd.DepthPreview;
            rgbPreview.enabled = rgbPreview.texture != null;
            depthPreview.enabled = depthPreview.texture != null && depthPreviewMaterial != null;
            if (rgbPreview.texture != null)
                rgbAspect.aspectRatio =
                    (float)rgbPreview.texture.width / rgbPreview.texture.height;
            if (depthPreview.texture != null)
                depthAspect.aspectRatio =
                    (float)depthPreview.texture.width / depthPreview.texture.height;
            if (depthPreviewMaterial != null)
                depthPreviewMaterial.SetFloat("_MaximumRange", rgbd.maximumRange);
        }

        void AddEvent(string message)
        {
            if (string.IsNullOrWhiteSpace(message))
                return;
            events.Add($"{DateTime.Now:HH:mm:ss}  {message}");
            while (events.Count > 100)
                events.RemoveAt(0);
            eventContentDirty = true;
            RefreshEventText();
        }

        void RefreshEventText()
        {
            if (eventText != null)
            {
                if (eventContentDirty)
                {
                    var visible = new List<string>(events.Count);
                    foreach (string raw in events)
                    {
                        string entry = raw.Replace("<", "＜").Replace(">", "＞");
                        visible.Add(entry.Length >= 10
                            ? $"<color=#526786>{entry.Substring(0, 8)}</color>    {entry.Substring(10)}"
                            : entry);
                    }
                    eventTitleText.text = $"事件记录 · {events.Count}";
                    eventText.text = string.Join("\n", visible);
                    eventSummary.text = visible.Count == 0 ? "" : visible[visible.Count - 1];
                    eventContentDirty = false;
                }
                if (!eventViewport.gameObject.activeSelf) return;
                bool followLatest = scrollToLatest || eventScroll.verticalNormalizedPosition <= .02f;
                LayoutRebuilder.ForceRebuildLayoutImmediate(eventText.rectTransform);
                float height = Mathf.Max(eventViewport.rect.height, eventText.preferredHeight + 4);
                eventText.rectTransform.sizeDelta = new Vector2(0, height);
                if (followLatest)
                    eventScroll.verticalNormalizedPosition = 0;
                scrollToLatest = false;
            }
        }

        static string TargetLabel(int index)
        {
            string[] labels = { "水杯", "药瓶", "药盒", "牛奶" };
            return index >= 0 && index < labels.Length ? labels[index] : "未知物品";
        }

        static string CommandLabel(string command)
        {
            switch (command)
            {
                case "start": return "已提交任务";
                case "pause": return "已请求暂停";
                case "resume": return "已请求继续";
                case "reset": return "已请求终止并重置";
                case "set_seed": return "已更新随机种子";
                default: return command;
            }
        }

        static string TranslateDetail(string detail)
        {
            if (string.IsNullOrWhiteSpace(detail))
                return "等待状态";
            if (detail.StartsWith("夹爪碰撞环境", StringComparison.Ordinal))
                return detail.IndexOf("Table", StringComparison.OrdinalIgnoreCase) >= 0
                    ? "夹爪碰到桌子" : "夹爪碰撞环境物体";
            if (detail.StartsWith("机器人跌倒", StringComparison.Ordinal))
                return "机器人跌倒";
            if (detail.StartsWith("机器人卡住", StringComparison.Ordinal))
                return "机器人持续卡住，无法前进";
            detail = detail.Replace("MedicineBottle", "药瓶")
                .Replace("MedicineBox", "药盒")
                .Replace("Milk", "牛奶")
                .Replace("Cup", "水杯");
            string[] wrappers =
            {
                "external workflow failed: ", "simulator failed: ",
                "pick failed: ", "release failed: ", "failed: "
            };
            foreach (string wrapper in wrappers)
                if (detail.StartsWith(wrapper, StringComparison.OrdinalIgnoreCase))
                    return TranslateDetail(detail.Substring(wrapper.Length));
            if (detail.StartsWith("seed set to ", StringComparison.OrdinalIgnoreCase))
                return "随机种子已设为 " + detail.Substring("seed set to ".Length).Trim();
            if (detail.StartsWith("selected ", StringComparison.OrdinalIgnoreCase))
                return "已选择目标 " + detail.Substring("selected ".Length).Trim();
            if (detail.StartsWith("delivered ", StringComparison.OrdinalIgnoreCase))
                return "目标物品已送达";
            if (detail.StartsWith("aligning visual target at ", StringComparison.OrdinalIgnoreCase))
                return "正在根据视觉调整抓取站位";
            if (detail.StartsWith("target dropped:", StringComparison.OrdinalIgnoreCase))
                return "目标物品在放置过程中掉落";
            if (detail.StartsWith("target slipped before release:", StringComparison.OrdinalIgnoreCase))
                return "目标物品在松爪前滑脱";
            if (detail.StartsWith("Unity physical grasp and lift were not confirmed",
                StringComparison.OrdinalIgnoreCase))
                return "未检测到有效夹持和抬升";
            if (detail.StartsWith("no collision-free side-grasp IK",
                StringComparison.OrdinalIgnoreCase))
                return "未找到无碰撞的侧向抓取姿态";
            if (detail.StartsWith("grasped ", StringComparison.OrdinalIgnoreCase) &&
                detail.EndsWith("waiting for lift", StringComparison.OrdinalIgnoreCase))
                return "已建立夹持，正在执行抬升与回位";
            switch (detail)
            {
                case "ready": return "系统就绪";
                case "reset complete": return "场景已重置";
                case "diagnostic grasp bench initialized; navigation not evaluated": return "桌边抓取测试已就绪";
                case "running": return "任务执行中";
                case "delivery complete": return "递送完成，计时已停止";
                case "paused": return "任务已暂停";
                case "setting seed": return "正在设置随机种子";
                case "resetting scene": return "正在重置场景";
                case "selecting target": return "正在选择目标物品";
                case "starting episode": return "正在开始任务";
                case "keeping current practice round": return "继续当前练习回合";
                case "checking visual arm reach": return "正在检查目标是否在手臂可达范围内";
                case "moving to target": return "正在导航至目标";
                case "folding arms for navigation": return "正在收拢双臂，准备行走";
                case "backing away from table": return "正在退离桌边";
                case "executing pick": return "正在规划并执行抓取";
                case "seating physical grasp": return "正在建立双侧物理接触";
                case "returning home": return "正在携物返回";
                case "releasing object": return "正在放置目标物品";
                case "waiting for judge": return "检查释放后的物理稳定性";
                default: return ContainsAsciiLetter(detail)
                    ? "任务执行失败，详细原因已写入事件记录" : detail;
            }
        }

        static bool ContainsAsciiLetter(string value)
        {
            foreach (char character in value)
                if ((character >= 'A' && character <= 'Z') ||
                    (character >= 'a' && character <= 'z'))
                    return true;
            return false;
        }

        static string JudgeLabel(CompetitionRuntimeController.RuntimeState state, string detail)
        {
            switch (state)
            {
                case CompetitionRuntimeController.RuntimeState.Failed:
                    return "未通过\n" + TranslateDetail(detail);
                case CompetitionRuntimeController.RuntimeState.Paused:
                    return "已暂停";
                case CompetitionRuntimeController.RuntimeState.Running:
                    return "执行中";
                case CompetitionRuntimeController.RuntimeState.Stopped:
                    return "已结束";
                default:
                    return "等待任务";
            }
        }

        static string FormatTime(float seconds)
        {
            int minutes = Mathf.FloorToInt(seconds / 60f);
            float remainder = Mathf.Max(0f, seconds - minutes * 60f);
            return $"{minutes:00}:{remainder:00.0}";
        }
    }

}
