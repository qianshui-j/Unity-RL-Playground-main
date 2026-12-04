using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.UI;

namespace NavigationSimulation
{
    /// <summary>One persistent title bar for both startup and the simulation workspace.</summary>
    public sealed class DesktopTitleBar : MonoBehaviour, IPointerDownHandler
    {
        public const float Height = 80f;
        public const float ControlsWidth = 738f;
        public static readonly Color32 BackgroundColor = new Color32(239, 245, 255, 255);
        static DesktopTitleBar instance;
        CompetitionUiGlyph maximizeGlyph, fullscreenGlyph;
        Button minimizeButton, maximizeButton;
        Sprite buttonSurface;
        float nextRefresh;
        float lastTitlePress = -1f;
        Vector2 lastTitlePosition;

        public static void UseWorkspaceBackground()
        {
            if (instance == null) return;
            Image background = instance.GetComponent<Image>();
            background.color = Color.clear;
            background.raycastTarget = false;
        }

        public static void Ensure()
        {
            if (instance != null || Application.isBatchMode) return;
            var canvas = new GameObject("DesktopTitleCanvas", typeof(RectTransform),
                typeof(Canvas), typeof(CanvasScaler), typeof(GraphicRaycaster));
            DontDestroyOnLoad(canvas);
            canvas.GetComponent<Canvas>().renderMode = RenderMode.ScreenSpaceOverlay;
            canvas.GetComponent<Canvas>().sortingOrder = 1000;
            ConfigureScale(canvas.GetComponent<CanvasScaler>());
            RectTransform bar = Panel("DesktopTitleBar", canvas.transform,
                new Vector2(0, 1), Vector2.one, new Vector2(0, -Height), Vector2.zero,
                BackgroundColor);
            instance = bar.gameObject.AddComponent<DesktopTitleBar>();
            instance.Build();
            if (FindFirstObjectByType<EventSystem>() == null)
            {
                var events = new GameObject("DesktopEventSystem", typeof(EventSystem), typeof(StandaloneInputModule));
                DontDestroyOnLoad(events);
            }
        }

        internal static void ConfigureScale(CanvasScaler scaler)
        {
            scaler.uiScaleMode = CanvasScaler.ScaleMode.ScaleWithScreenSize;
            scaler.referenceResolution = new Vector2(1600, 900);
            scaler.matchWidthOrHeight = 0.5f;
        }

        void Build()
        {
            Panel("TitleDragRegion", transform, Vector2.zero, Vector2.one,
                Vector2.zero, new Vector2(-ControlsWidth, 0), Color.clear);
            var logo = new GameObject("AppIcon", typeof(RectTransform), typeof(RawImage));
            logo.transform.SetParent(transform, false);
            var image = logo.GetComponent<RawImage>();
            image.texture = Resources.Load<Texture2D>("OperatorUi/GongxunAppIcon");
            image.raycastTarget = false;
            Position(logo.GetComponent<RectTransform>(), new Vector2(0, 0.5f), new Vector2(42, 0), new Vector2(48, 48));
            Text title = Label("ApplicationTitle", transform, "灵犀 X2 护理任务仿真", 22,
                new Color32(36, 54, 83, 255));
            title.alignment = TextAnchor.MiddleLeft;
            title.rectTransform.offsetMin = new Vector2(76, 24);
            title.rectTransform.offsetMax = new Vector2(-748, -8);
            Text subtitle = Label("ApplicationSubtitle", transform, "工训工作台  /  护理取物", 12,
                new Color32(82, 103, 134, 255));
            subtitle.alignment = TextAnchor.MiddleLeft;
            subtitle.rectTransform.offsetMin = new Vector2(77, 7);
            subtitle.rectTransform.offsetMax = new Vector2(-748, -48);
            buttonSurface = RoundedUiSurface.CreateSprite();
            Button fullscreen = WindowButton("进入或退出全屏", -174, CompetitionUiGlyph.Symbol.Fullscreen,
                () => Screen.fullScreen = !Screen.fullScreen);
            fullscreenGlyph = fullscreen.GetComponentInChildren<CompetitionUiGlyph>();
            minimizeButton = WindowButton("最小化", -126, CompetitionUiGlyph.Symbol.Minimize,
                () => DesktopWindow.Instance?.Minimize());
            maximizeButton = WindowButton("最大化或还原", -78, CompetitionUiGlyph.Symbol.Maximize,
                () => DesktopWindow.Instance?.ToggleMaximize());
            maximizeGlyph = maximizeButton.GetComponentInChildren<CompetitionUiGlyph>();
            WindowButton("关闭", -30, CompetitionUiGlyph.Symbol.Close,
                () =>
                {
                    if (DesktopWindow.Instance != null) DesktopWindow.Instance.Close();
                    else if (!Application.isEditor) Application.Quit();
                });
            Panel("TitleDivider", transform, Vector2.zero, new Vector2(1, 0),
                Vector2.zero, new Vector2(0, 1), new Color32(219, 228, 241, 255)).GetComponent<Image>().raycastTarget = false;
        }

        Button WindowButton(string name, float x, CompetitionUiGlyph.Symbol symbol,
            UnityEngine.Events.UnityAction action)
        {
            RectTransform rect = Panel(name, transform, new Vector2(1, .5f), new Vector2(1, .5f),
                Vector2.zero, Vector2.zero, Color.clear);
            // The hit target stays fixed while the inner plate reacts to presses.
            Position(rect, new Vector2(1, .5f), new Vector2(x, 0), new Vector2(44, 48));
            RectTransform plate = Panel("ButtonSurface", rect, Vector2.zero, Vector2.one,
                new Vector2(2, 5), new Vector2(-2, -5), Color.white);
            Image surface = plate.GetComponent<Image>();
            surface.sprite = buttonSurface;
            surface.type = Image.Type.Sliced;
            surface.raycastTarget = false;
            var button = rect.gameObject.AddComponent<AnimatedUiButton>();
            button.targetGraphic = surface;
            button.feedbackTransform = plate;
            button.hoverScale = 1.025f;
            button.pressedScale = .94f;
            button.navigation = new Navigation { mode = Navigation.Mode.None };
            bool close = symbol == CompetitionUiGlyph.Symbol.Close;
            ColorBlock colors = button.colors;
            colors.normalColor = close ? new Color32(250, 231, 236, 255)
                : new Color32(225, 234, 248, 255);
            colors.highlightedColor = close ? new Color32(215, 63, 85, 255)
                : new Color32(199, 218, 247, 255);
            colors.pressedColor = close ? new Color32(181, 40, 62, 255)
                : new Color32(173, 200, 239, 255);
            colors.selectedColor = colors.highlightedColor;
            colors.disabledColor = new Color32(233, 238, 246, 255);
            colors.fadeDuration = .1f;
            button.onClick.AddListener(action);
            var icon = new GameObject("Icon", typeof(RectTransform), typeof(CompetitionUiGlyph));
            icon.transform.SetParent(plate, false);
            var glyph = icon.GetComponent<CompetitionUiGlyph>();
            glyph.symbol = symbol;
            glyph.color = Color.white;
            glyph.raycastTarget = false;
            Position(icon.GetComponent<RectTransform>(), new Vector2(.5f,.5f), Vector2.zero, new Vector2(25,25));
            ColorBlock foreground = button.foregroundColors;
            foreground.normalColor = close ? new Color32(174, 47, 69, 255)
                : new Color32(51, 77, 116, 255);
            foreground.highlightedColor = foreground.pressedColor = foreground.selectedColor =
                close ? Color.white : new Color32(29, 73, 136, 255);
            foreground.disabledColor = new Color32(147, 161, 183, 255);
            button.foreground = glyph;
            button.foregroundColors = foreground;
            button.colors = colors;
            return button;
        }

        void OnDestroy()
        {
            if (buttonSurface != null)
            {
                Destroy(buttonSurface.texture);
                Destroy(buttonSurface);
            }
            if (instance == this) instance = null;
        }

        void Update()
        {
            if (Time.unscaledTime < nextRefresh) return;
            nextRefresh = Time.unscaledTime + .2f;
            DesktopWindow window = DesktopWindow.Instance;
            minimizeButton.interactable = window != null && window.Available;
            maximizeButton.interactable = minimizeButton.interactable && !Screen.fullScreen;
            var symbol = window != null && window.IsMaximized
                ? CompetitionUiGlyph.Symbol.Restore : CompetitionUiGlyph.Symbol.Maximize;
            if (maximizeGlyph.symbol != symbol) { maximizeGlyph.symbol = symbol; maximizeGlyph.SetVerticesDirty(); }
            var fullscreenSymbol = Screen.fullScreen
                ? CompetitionUiGlyph.Symbol.ExitFullscreen : CompetitionUiGlyph.Symbol.Fullscreen;
            if (fullscreenGlyph.symbol != fullscreenSymbol)
            {
                fullscreenGlyph.symbol = fullscreenSymbol;
                fullscreenGlyph.SetVerticesDirty();
            }
        }

        public void OnPointerDown(PointerEventData data)
        {
            if (data.button != PointerEventData.InputButton.Left) return;
            // uGUI updates clickCount after pointer-down dispatch; native dragging
            // must start on pointer-down, so track this title region's presses here.
            bool doubleClick = Time.unscaledTime - lastTitlePress < .5f &&
                (data.position - lastTitlePosition).sqrMagnitude < 25f;
            lastTitlePress = doubleClick ? -1f : Time.unscaledTime;
            lastTitlePosition = data.position;
            if (doubleClick) DesktopWindow.Instance?.ToggleMaximize();
            else DesktopWindow.Instance?.BeginDrag();
        }

        internal static RectTransform Panel(string name, Transform parent, Vector2 min, Vector2 max,
            Vector2 insetMin, Vector2 insetMax, Color color)
        {
            var item = new GameObject(name, typeof(RectTransform), typeof(Image));
            item.transform.SetParent(parent, false);
            var rect = item.GetComponent<RectTransform>();
            rect.anchorMin = min; rect.anchorMax = max;
            rect.offsetMin = insetMin; rect.offsetMax = insetMax;
            item.GetComponent<Image>().color = color;
            return rect;
        }

        internal static Text Label(string name, Transform parent, string value, int size, Color color)
        {
            var item = new GameObject(name, typeof(RectTransform), typeof(Text));
            item.transform.SetParent(parent, false);
            var text = item.GetComponent<Text>();
            text.font = Resources.Load<Font>("OperatorUi/NotoSansCJKsc-Regular");
            text.text = value; text.fontSize = size; text.color = color;
            text.alignment = TextAnchor.MiddleCenter;
            text.verticalOverflow = VerticalWrapMode.Overflow;
            text.raycastTarget = false;
            text.rectTransform.anchorMin = Vector2.zero; text.rectTransform.anchorMax = Vector2.one;
            text.rectTransform.offsetMin = text.rectTransform.offsetMax = Vector2.zero;
            return text;
        }

        internal static void Position(RectTransform rect, Vector2 anchor, Vector2 position, Vector2 size)
        {
            rect.anchorMin = rect.anchorMax = anchor;
            rect.anchoredPosition = position; rect.sizeDelta = size;
        }
    }
}
