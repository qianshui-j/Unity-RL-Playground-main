using System;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.UI;

public class AnimatedUiButtonTests
{
    GameObject root, events;
    Button button;
    Type buttonType;

    [SetUp]
    public void SetUp()
    {
        buttonType = Type.GetType("NavigationSimulation.AnimatedUiButton, Assembly-CSharp", true);
        events = new GameObject("TestEvents", typeof(EventSystem));
        root = new GameObject("CaptionHitTarget", typeof(RectTransform), typeof(Image));
        button = (Button)root.AddComponent(buttonType);
    }

    [TearDown]
    public void TearDown()
    {
        UnityEngine.Object.DestroyImmediate(root);
        UnityEngine.Object.DestroyImmediate(events);
    }

    void Transition(string state)
    {
        MethodInfo method = buttonType.GetMethod("DoStateTransition",
            BindingFlags.Instance | BindingFlags.NonPublic);
        method.Invoke(button, new[] { Enum.Parse(method.GetParameters()[0].ParameterType, state), (object)true });
    }

    [Test]
    public void CaptionPressAnimatesThePlateWithoutShrinkingTheHitTarget()
    {
        var plate = new GameObject("Plate", typeof(RectTransform));
        plate.transform.SetParent(root.transform, false);
        buttonType.GetField("feedbackTransform").SetValue(button, plate.transform);
        buttonType.GetField("pressedScale").SetValue(button, .94f);
        Transition("Pressed");
        Assert.That(root.transform.localScale, Is.EqualTo(Vector3.one));
        Assert.That(plate.transform.localScale.x, Is.EqualTo(.94f).Within(.0001f));
        Transition("Normal");
        Assert.That(plate.transform.localScale, Is.EqualTo(Vector3.one));
    }

    [Test]
    public void MouseSelectionDoesNotLeaveKeyboardTintAfterPointerExit()
    {
        var colors = button.colors;
        colors.normalColor = Color.white;
        colors.selectedColor = Color.red;
        button.colors = colors;
        button.OnSelect(new PointerEventData(events.GetComponent<EventSystem>()));
        button.OnPointerExit(new PointerEventData(events.GetComponent<EventSystem>()));
        Transition("Selected");
        Assert.That(root.GetComponent<Image>().canvasRenderer.GetColor(), Is.EqualTo(Color.white));
        button.OnSelect(new BaseEventData(events.GetComponent<EventSystem>()));
        Transition("Selected");
        Assert.That(root.GetComponent<Image>().canvasRenderer.GetColor(), Is.EqualTo(Color.red));
    }
}
