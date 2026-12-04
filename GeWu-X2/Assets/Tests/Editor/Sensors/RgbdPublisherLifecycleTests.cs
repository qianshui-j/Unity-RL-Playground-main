using System;
using System.Collections;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class RgbdPublisherLifecycleTests
{
    private const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;
    private readonly Type publisherType = Type.GetType(
        "NavigationSimulation.AimdkRgbdCameraPublisher, Assembly-CSharp", true);
    private GameObject host;
    private Component publisher;
    private IList captures;

    [SetUp]
    public void SetUp()
    {
        host = new GameObject("RGB-D lifecycle");
        publisher = host.AddComponent(publisherType);
        captures = (IList)publisherType.GetField("pendingCaptures", Private).GetValue(publisher);
        publisherType.GetField("timeUntilCapture", Private).SetValue(publisher, 100f);
    }

    [TearDown]
    public void TearDown()
    {
        UnityEngine.Object.DestroyImmediate(host);
    }

    private object AddCompletedCapture()
    {
        Type captureType = publisherType.GetNestedType("PendingCapture", BindingFlags.NonPublic);
        object capture = Activator.CreateInstance(captureType, true);
        Type settingsType = publisherType.GetNestedType("CaptureSettings", BindingFlags.NonPublic);
        captureType.GetField("settings").SetValue(capture,
            Activator.CreateInstance(settingsType, new object[] { publisher }));
        captureType.GetField("remaining").SetValue(capture, 0);
        captures.Add(capture);
        return capture;
    }

    [Test]
    public void AllocatedPreviewTexturesDoNotClaimACompletedCameraFrame()
    {
        publisherType.GetField("rgbTarget", Private).SetValue(publisher, new RenderTexture(4, 4, 0));
        publisherType.GetField("depthTarget", Private).SetValue(publisher, new RenderTexture(4, 4, 0));
        Assert.That(publisherType.GetProperty("HasPreviewFrame").GetValue(publisher), Is.False);
    }

    [TestCase("rgbWidth", 1280)]
    [TestCase("depthHeight", 720)]
    [TestCase("frameId", "changed_optical_frame")]
    [TestCase("rgbHorizontalFieldOfView", 75f)]
    [TestCase("asynchronousReadback", false)]
    [TestCase("parallelEncoding", false)]
    public void ConfigurationChangeDiscardsPendingFrameBeforeItCanPublish(string field, object value)
    {
        AddCompletedCapture();
        publisherType.GetField(field).SetValue(publisher, value);
        // No transport is attached: an attempt to publish obsolete data would throw.
        Assert.DoesNotThrow(() => publisherType.GetMethod("Update", Private).Invoke(publisher, null));
        Assert.That(captures.Count, Is.Zero);
    }

    [Test]
    public void OldEpisodeAndLocalizationResultsAreDiscarded()
    {
        object oldEpisode = AddCompletedCapture();
        oldEpisode.GetType().GetField("episode").SetValue(oldEpisode, 42u);
        object oldLocalization = AddCompletedCapture();
        oldLocalization.GetType().GetField("localizationGeneration").SetValue(oldLocalization, 42L);
        Assert.DoesNotThrow(() => publisherType.GetMethod("PublishCompletedCaptures", Private)
            .Invoke(publisher, null));
        Assert.That(captures.Count, Is.Zero);
    }

    [Test]
    public void DisableCallbackInvalidatesInFlightGenerationAndEmptiesSlots()
    {
        AddCompletedCapture();
        int before = (int)publisherType.GetField("captureGeneration", Private).GetValue(publisher);
        ((Behaviour)publisher).enabled = false;
        // This component does not execute in EditMode, so drive its Unity lifecycle callback explicitly.
        publisherType.GetMethod("OnDisable", Private).Invoke(publisher, null);
        Assert.That(captures.Count, Is.Zero);
        Assert.That((int)publisherType.GetField("captureGeneration", Private).GetValue(publisher),
            Is.GreaterThan(before));
    }
}
