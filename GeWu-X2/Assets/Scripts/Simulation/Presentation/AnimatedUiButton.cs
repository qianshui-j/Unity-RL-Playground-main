using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.UI;

namespace NavigationSimulation
{
    /// <summary>Unscaled, interruptible button feedback; mouse clicks do not leave a stuck hover tint.</summary>
    public sealed class AnimatedUiButton : Button
    {
        public bool animateScale = true;
        public Transform feedbackTransform;
        public float hoverScale = 1.01f, pressedScale = .985f;
        public Graphic foreground;
        public ColorBlock foregroundColors = ColorBlock.defaultColorBlock;
        bool pointerInside, keyboardFocus;
        float scale = 1f, targetScale = 1f;
        Transform FeedbackTransform => feedbackTransform != null ? feedbackTransform : transform;

        public override void OnPointerEnter(PointerEventData data)
        {
            pointerInside = true;
            base.OnPointerEnter(data);
        }

        public override void OnPointerExit(PointerEventData data)
        {
            pointerInside = false;
            base.OnPointerExit(data);
        }

        public override void OnPointerDown(PointerEventData data)
        {
            if (data.button == PointerEventData.InputButton.Left) keyboardFocus = false;
            base.OnPointerDown(data);
        }

        public override void OnSubmit(BaseEventData data)
        {
            keyboardFocus = true;
            base.OnSubmit(data);
        }

        public override void OnSelect(BaseEventData data)
        {
            keyboardFocus = !(data is PointerEventData);
            base.OnSelect(data);
        }

        public override void OnDeselect(BaseEventData data)
        {
            keyboardFocus = false;
            base.OnDeselect(data);
        }

        protected override void DoStateTransition(SelectionState state, bool instant)
        {
            if (state == SelectionState.Selected && !keyboardFocus)
                state = pointerInside ? SelectionState.Highlighted : SelectionState.Normal;
            base.DoStateTransition(state, instant);
            if (foreground != null)
            {
                Color tint = state == SelectionState.Disabled ? foregroundColors.disabledColor
                    : state == SelectionState.Pressed ? foregroundColors.pressedColor
                    : state == SelectionState.Highlighted ? foregroundColors.highlightedColor
                    : state == SelectionState.Selected ? foregroundColors.selectedColor
                    : foregroundColors.normalColor;
                foreground.CrossFadeColor(tint, instant ? 0 : colors.fadeDuration, true, true);
            }
            targetScale = !animateScale ? 1f : state == SelectionState.Pressed ? pressedScale
                : state == SelectionState.Highlighted ? hoverScale : 1f;
            if (instant)
            {
                scale = targetScale;
                FeedbackTransform.localScale = Vector3.one * scale;
            }
        }

        void Update()
        {
            if (Mathf.Abs(scale - targetScale) < .0001f) return;
            scale = Mathf.Lerp(scale, targetScale, 1f - Mathf.Exp(-24f * Time.unscaledDeltaTime));
            if (Mathf.Abs(scale - targetScale) < .0001f) scale = targetScale;
            FeedbackTransform.localScale = Vector3.one * scale;
        }

        protected override void OnDisable()
        {
            base.OnDisable();
            pointerInside = keyboardFocus = false;
            scale = targetScale = 1f;
            FeedbackTransform.localScale = Vector3.one;
        }
    }
}
