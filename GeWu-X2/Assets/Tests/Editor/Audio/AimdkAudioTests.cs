using System;
using System.IO;
using System.Reflection;
using System.Text;
using System.Threading.Tasks;
using NUnit.Framework;
using UnityEngine;

public class AimdkAudioTests
{
    static Type Runtime(string name)
    {
        return Type.GetType("NavigationSimulation." + name + ", Assembly-CSharp", true);
    }

    [Test]
    public void ReaderFromStoppedPlaybackCannotConsumeSamplesFromTheNextStream()
    {
        Type type = Runtime("AimdkAudioBuffer");
        object buffer = Activator.CreateInstance(type, 8);
        int previous = (int)type.GetMethod("BeginPlayback").Invoke(buffer, null);
        type.GetMethod("Append").Invoke(buffer, new object[] { new[] { 1f } });
        type.GetMethod("Clear").Invoke(buffer, null);
        int current = (int)type.GetMethod("BeginPlayback").Invoke(buffer, null);
        type.GetMethod("Append").Invoke(buffer, new object[] { new[] { 2f } });
        MethodInfo read = type.GetMethod("ReadPlayback", BindingFlags.Instance | BindingFlags.NonPublic);
        float[] output = { 99f, 99f };
        read.Invoke(buffer, new object[] { output, previous });
        Assert.That(output, Is.All.Zero);
        Assert.AreEqual(1, type.GetProperty("Count").GetValue(buffer));
        Assert.AreEqual(0L, type.GetProperty("LastContentFrame").GetValue(buffer));
        read.Invoke(buffer, new object[] { output, current });
        CollectionAssert.AreEqual(new[] { 2f, 0f }, output);
        Assert.AreEqual(0, type.GetProperty("Count").GetValue(buffer));
        Assert.AreEqual(1L, type.GetProperty("LastContentFrame").GetValue(buffer));
    }

    [TestCase(0, true, 8000, 1d, false)]
    [TestCase(4000, false, 8000, .1d, false)]
    [TestCase(4000, false, 8000, .15d, true)]
    [TestCase(4000, true, 8000, 0d, true)]
    [TestCase(8000, false, 8000, 0d, true)]
    [TestCase(8000, false, 32000, .1d, false)]
    [TestCase(8000, false, 32000, .2d, true)]
    public void ShortAudioStreamStartsAfterBoundedIdleWithoutAnEndMarker(
        int buffered, bool ended, int prebuffer, double idleSeconds, bool expected)
    {
        MethodInfo ready = Runtime("AimdkAudioController").GetMethod(
            "PlaybackReady", BindingFlags.Static | BindingFlags.NonPublic);
        Assert.AreEqual(expected, ready.Invoke(null, new object[] { buffered, ended, prebuffer, idleSeconds }));
    }

    [Test]
    public void AudioPrefetchRetainsTheLastContentFrameAcrossSilenceAndLaterPackets()
    {
        Type type = Runtime("AimdkAudioBuffer");
        object buffer = Activator.CreateInstance(type, 32000);
        type.GetMethod("BeginPlayback").Invoke(buffer, null);
        type.GetMethod("Append").Invoke(buffer, new object[] { new float[8000] });
        type.GetMethod("Read").Invoke(buffer, new object[] { new float[16000] });
        Assert.AreEqual(0, type.GetProperty("Count").GetValue(buffer));
        Assert.AreEqual(8000L, type.GetProperty("LastContentFrame").GetValue(buffer),
            "A drained reader queue still contains half a second of prefetched output.");
        type.GetMethod("Read").Invoke(buffer, new object[] { new float[16000] });
        Assert.AreEqual(8000L, type.GetProperty("LastContentFrame").GetValue(buffer));
        type.GetMethod("Append").Invoke(buffer, new object[] { new float[640] });
        type.GetMethod("Read").Invoke(buffer, new object[] { new float[16000] });
        Assert.AreEqual(32640L, type.GetProperty("LastContentFrame").GetValue(buffer),
            "A later packet must retain the silent gap in the audio playback timeline.");
        type.GetMethod("BeginPlayback").Invoke(buffer, null);
        Assert.AreEqual(0L, type.GetProperty("LastContentFrame").GetValue(buffer));
    }

    [TestCase(10.25d, 8000L, false)]
    [TestCase(10.51d, 8000L, false)]
    [TestCase(10.55d, 8000L, true)]
    [TestCase(11.5d, 32640L, false)]
    [TestCase(12.1d, 32640L, true)]
    public void EmptyAudioQueueCannotStopBeforePrefetchedContentReachesOutput(
        double dspNow, long contentFrames, bool expected)
    {
        MethodInfo drained = Runtime("AimdkAudioController").GetMethod(
            "PlaybackDrained", BindingFlags.Static | BindingFlags.NonPublic);
        Assert.AreEqual(expected, drained.Invoke(null, new object[] { dspNow, 10d, contentFrames, .05d }));
    }

    [Test]
    public void DisabledMicrophoneRejectsSourceSelectionAndReportsNotReady()
    {
        Type type = Runtime("AimdkMicrophoneCapture");
        var host = new GameObject("Disabled microphone test");
        host.SetActive(false);
        Component microphone = host.AddComponent(type);
        try
        {
            Type requestType = Type.GetType(
                "RosMessageTypes.Aimdk.SetMicSourceRequestRequest, Assembly-CSharp", true);
            object response = type.GetMethod("SetSource", BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(microphone, new[] { Activator.CreateInstance(requestType) });
            object header = response.GetType().GetField("header").GetValue(response);
            object status = header.GetType().GetField("status").GetValue(header);
            Assert.AreEqual(100, status.GetType().GetField("value").GetValue(status));
            StringAssert.Contains("disabled", (string)header.GetType().GetField("message").GetValue(header));
            Assert.IsNull(type.GetField("microphone", BindingFlags.Instance | BindingFlags.NonPublic)
                .GetValue(microphone));
        }
        finally { UnityEngine.Object.DestroyImmediate(host); }
    }

    [TestCase(16000)]
    [TestCase(44100)]
    [TestCase(48000)]
    [TestCase(22050)]
    public void MicrophonePacketsPreserveActualRateAndFixedVadFormat(int sampleRate)
    {
        MethodInfo frameCount = Runtime("AimdkMicrophoneCapture").GetMethod(
            "CaptureFrameCount", BindingFlags.Static | BindingFlags.NonPublic);
        MethodInfo decode = Runtime("AimdkPcm").GetMethod("Decode");
        int totalFrames = 0;
        for (long packet = 0; packet < 100; packet++)
        {
            int frames = (int)frameCount.Invoke(null, new object[] { sampleRate, packet });
            totalFrames += frames;
            byte[] pcm = new byte[frames * 2 * 2];
            for (int index = 0; index < frames; index++)
            {
                pcm[index * 4 + 1] = 64; // left=.5, right=0
            }
            float[] mono = (float[])decode.Invoke(null, new object[] { pcm, 2, sampleRate });
            Assert.AreEqual(480, mono.Length, "VAD input must remain 30ms at 16kHz.");
            Assert.That(mono[mono.Length / 2], Is.EqualTo(.25f).Within(.0001f));
        }
        Assert.AreEqual(sampleRate * 3, totalFrames, "Packet rounding must not accumulate device-clock drift.");
    }

    [Test]
    public void EqualPriorityPreemptsAndOnlyMatchingLeaseCanBeReleased()
    {
        Type type = Runtime("AimdkAudioFocus");
        object focus = Activator.CreateInstance(type);
        MethodInfo request = type.GetMethod("Request");
        MethodInfo release = type.GetMethod("Abandon");
        Assert.IsTrue((bool)request.Invoke(focus, new object[] { "first", 6u, 0u }));
        Assert.IsFalse((bool)request.Invoke(focus, new object[] { "lower", 5u, 99u }));
        Assert.IsTrue((bool)request.Invoke(focus, new object[] { "equal", 6u, 0u }));
        Assert.IsFalse((bool)release.Invoke(focus, new object[] { "equal", 6u, 1u }));
        Assert.AreEqual("equal", type.GetProperty("Owner").GetValue(focus));
        Assert.IsTrue((bool)release.Invoke(focus, new object[] { "equal", 6u, 0u }));
        Assert.AreEqual("", type.GetProperty("Owner").GetValue(focus));
    }

    [Test]
    public void ExistingSdkWeight100IsAcceptedAndSamePackageCanUpdateItsLease()
    {
        Type type = Runtime("AimdkAudioFocus");
        object focus = Activator.CreateInstance(type);
        MethodInfo request = type.GetMethod("Request");
        Assert.IsTrue((bool)request.Invoke(focus, new object[] { "sdk", 6u, 100u }));
        Assert.IsTrue((bool)request.Invoke(focus, new object[] { "sdk", 1u, 0u }));
        Assert.IsTrue((bool)request.Invoke(focus, new object[] { "another", 2u, 0u }));
    }

    [Test]
    public void PcmDecodingDownmixesStereoAndResamplesInto16KhzMono()
    {
        MethodInfo decode = Runtime("AimdkPcm").GetMethod("Decode");
        byte[] samples = { 0, 64, 0, 192, 0, 64, 0, 64 };
        float[] result = (float[])decode.Invoke(null, new object[] { samples, 2, 8000 });
        Assert.AreEqual(4, result.Length);
        Assert.AreEqual(0, result[0]);
        Assert.AreEqual(.25f, result[1], .00001);
        Assert.AreEqual(.5f, result[2], .00001);
        Assert.AreEqual(.5f, result[3], .00001);
    }

    [Test]
    public void PartialPcmSampleAndCompressedWaveAreRejected()
    {
        MethodInfo decode = Runtime("AimdkPcm").GetMethod("Decode");
        var partial = Assert.Throws<TargetInvocationException>(() =>
            decode.Invoke(null, new object[] { new byte[3], 1, 16000 }));
        Assert.IsInstanceOf<ArgumentException>(partial.InnerException);
        MethodInfo readWave = Runtime("AimdkPcm").GetMethod("ReadWave");
        using (var stream = new MemoryStream())
        using (var writer = new BinaryWriter(stream))
        {
            writer.Write(Encoding.ASCII.GetBytes("RIFF"));
            writer.Write(38u);
            writer.Write(Encoding.ASCII.GetBytes("WAVEfmt "));
            writer.Write(16u);
            writer.Write((ushort)3); // IEEE float is not the documented S16LE contract.
            writer.Write((ushort)1);
            writer.Write(16000u);
            writer.Write(32000u);
            writer.Write((ushort)2);
            writer.Write((ushort)16);
            writer.Write(Encoding.ASCII.GetBytes("data"));
            writer.Write(2u);
            writer.Write((short)123);
            var compressed = Assert.Throws<TargetInvocationException>(() =>
                readWave.Invoke(null, new object[] { stream.ToArray() }));
            Assert.IsInstanceOf<ArgumentException>(compressed.InnerException);
        }
    }

    [Test]
    public void PlaybackQueuePreservesOrderWrapsAndNeverReplaysUnderflowData()
    {
        Type type = Runtime("AimdkAudioBuffer");
        object buffer = Activator.CreateInstance(type, 4);
        MethodInfo append = type.GetMethod("Append"), read = type.GetMethod("Read");
        append.Invoke(buffer, new object[] { new[] { .1f, .2f, .3f } });
        float[] first = new float[2];
        read.Invoke(buffer, new object[] { first });
        CollectionAssert.AreEqual(new[] { .1f, .2f }, first);
        append.Invoke(buffer, new object[] { new[] { .4f, .5f } });
        float[] second = new float[4];
        read.Invoke(buffer, new object[] { second });
        CollectionAssert.AreEqual(new[] { .3f, .4f, .5f, 0f }, second);
        Assert.AreEqual(5L, type.GetProperty("RenderedSamples").GetValue(buffer));
        read.Invoke(buffer, new object[] { second });
        CollectionAssert.AreEqual(new float[4], second);
        append.Invoke(buffer, new object[] { new float[4] });
        var overflow = Assert.Throws<TargetInvocationException>(() =>
            append.Invoke(buffer, new object[] { new float[1] }));
        Assert.IsInstanceOf<InvalidOperationException>(overflow.InnerException);
    }

    [Test]
    public void AllElevenAudioServicesRegisterIdempotently()
    {
        Type type = Runtime("AimdkAudioController");
        Type connectionType = Type.GetType(
            "X02.Robotics.ROS2ZenohConnector.ROSConnection, X02.Robotics.ROS2ZenohConnector", true);
        Component existing = UnityEngine.Object.FindFirstObjectByType(connectionType) as Component;
        var host = new GameObject("AimDK audio protocol test");
        host.SetActive(false);
        Component controller = host.AddComponent(type);
        Component connection = null;
        try
        {
            type.GetMethod("EnsureTransportRegistered").Invoke(controller, null);
            connection = UnityEngine.Object.FindFirstObjectByType(connectionType) as Component;
            foreach (string name in new[] { "RequestAudioFocus", "AbandonAudioFocus", "GetVolume",
                "SetVolume", "GetMute", "SetMute", "StopAudioPlay", "PlayAudioFile", "PlayTts",
                "GetMicSourceRequest", "SetMicSourceRequest" })
            {
                string endpoint = "/aimdk_5Fmsgs/srv/" + name;
                object topic = connectionType.GetMethod("GetTopic").Invoke(connection, new object[] { endpoint });
                Assert.IsNotNull(topic, endpoint);
                Assert.IsTrue((bool)topic.GetType().GetProperty("IsUnityService").GetValue(topic), endpoint);
                Assert.AreEqual("aimdk_msgs/" + name, topic.GetType().GetProperty("RosMessageName").GetValue(topic));
                type.GetMethod("EnsureTransportRegistered").Invoke(controller, null);
                Assert.AreSame(topic, connectionType.GetMethod("GetTopic").Invoke(connection, new object[] { endpoint }));
            }
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
            if (existing == null && connection != null)
                UnityEngine.Object.DestroyImmediate(connection.gameObject);
        }
    }

    [Test]
    public void VolumeAndMuteFollowAimdkCouplingRules()
    {
        Type type = Runtime("AimdkAudioController");
        var host = new GameObject("AimDK volume test");
        host.SetActive(false);
        Component controller = host.AddComponent(type);
        try
        {
            MethodInfo set = type.GetMethod("SetVolume", BindingFlags.Instance | BindingFlags.NonPublic);
            Type requestType = set.GetParameters()[0].ParameterType;
            object request = Activator.CreateInstance(requestType);
            requestType.GetField("audio_volume").SetValue(request, 0u);
            set.Invoke(controller, new[] { request });
            Assert.IsTrue((bool)type.GetField("muted").GetValue(controller));
            requestType.GetField("audio_volume").SetValue(request, 37u);
            set.Invoke(controller, new[] { request });
            Assert.IsFalse((bool)type.GetField("muted").GetValue(controller));
            MethodInfo mute = type.GetMethod("SetMute", BindingFlags.Instance | BindingFlags.NonPublic);
            object muteRequest = Activator.CreateInstance(mute.GetParameters()[0].ParameterType);
            muteRequest.GetType().GetField("is_mute").SetValue(muteRequest, true);
            mute.Invoke(controller, new[] { muteRequest });
            Assert.AreEqual(37u, type.GetField("audioVolume").GetValue(controller));
            requestType.GetField("audio_volume").SetValue(request, 101u);
            set.Invoke(controller, new[] { request });
            Assert.AreEqual(37u, type.GetField("audioVolume").GetValue(controller));
        }
        finally { UnityEngine.Object.DestroyImmediate(host); }
    }

#if UNITY_EDITOR_WIN
    static object TtsRequest(Type controller, string text, bool interrupt = false)
    {
        MethodInfo method = controller.GetMethod("PlayTts", BindingFlags.Instance | BindingFlags.NonPublic);
        object request = Activator.CreateInstance(method.GetParameters()[0].ParameterType);
        object settings = request.GetType().GetField("tts_req").GetValue(request);
        settings.GetType().GetField("text").SetValue(settings, text);
        settings.GetType().GetField("domain").SetValue(settings, "tts-test");
        settings.GetType().GetField("is_interrupted").SetValue(settings, interrupt);
        object priority = settings.GetType().GetField("priority_level").GetValue(settings);
        priority.GetType().GetField("value").SetValue(priority, (byte)6);
        return request;
    }

    static async Task<object> CallAsync(Component controller, string name, object request)
    {
        object task = controller.GetType().GetMethod(name, BindingFlags.Instance | BindingFlags.NonPublic)
            .Invoke(controller, new[] { request });
        await (Task)task;
        return task.GetType().GetProperty("Result").GetValue(task);
    }

    [Test]
    public async Task EqualPriorityInterruptClearsAnAlreadyQueuedTts()
    {
        Type type = Runtime("AimdkAudioController");
        var host = new GameObject("Queued TTS interrupt regression");
        Component controller = host.AddComponent(type);
        try
        {
            await CallAsync(controller, "PlayTts", TtsRequest(type, "First queued announcement."));
            await CallAsync(controller, "PlayTts", TtsRequest(type, "Replacement announcement.", true));
            object queue = type.GetField("ttsQueue", BindingFlags.Instance | BindingFlags.NonPublic).GetValue(controller);
            Assert.AreEqual(1, queue.GetType().GetProperty("Count").GetValue(queue));
        }
        finally { UnityEngine.Object.DestroyImmediate(host); }
    }

    [Test]
    public async Task OrdinaryPcmStartDoesNotCancelAnInFlightTts()
    {
        Type type = Runtime("AimdkAudioController");
        var host = new GameObject("In-flight TTS queue regression");
        Component controller = host.AddComponent(type);
        try
        {
            object request = TtsRequest(type, "This announcement remains queued while PCM starts.");
            Task<object> response = CallAsync(controller, "PlayTts", request);
            type.GetMethod("AppendPlayback", BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(controller, new object[] { "pcm-source", new float[1600], false });
            object result = await response;
            object tts = result.GetType().GetField("tts_resp").GetValue(result);
            Assert.IsTrue((bool)tts.GetType().GetField("is_success").GetValue(tts));
        }
        finally { UnityEngine.Object.DestroyImmediate(host); }
    }

    [Test]
    public async Task ReplacingAFileFromTheSamePackageKeepsItsNewFocusLease()
    {
        Type type = Runtime("AimdkAudioController");
        var host = new GameObject("Repeated file focus regression");
        Component controller = host.AddComponent(type);
        string path = Path.Combine(Path.GetTempPath(), "x02-audio-test-" + Guid.NewGuid() + ".pcm");
        try
        {
            File.WriteAllBytes(path, new byte[3200]);
            MethodInfo method = type.GetMethod("PlayFile", BindingFlags.Instance | BindingFlags.NonPublic);
            object request = Activator.CreateInstance(method.GetParameters()[0].ParameterType);
            object file = request.GetType().GetField("file").GetValue(request);
            file.GetType().GetField("file_path").SetValue(file, Path.GetDirectoryName(path));
            file.GetType().GetField("file_name").SetValue(file, Path.GetFileName(path));
            file.GetType().GetField("pkg_name").SetValue(file, "same-package");
            file.GetType().GetField("priority").SetValue(file, 6u);
            object info = file.GetType().GetField("info").GetValue(file);
            info.GetType().GetField("channels").SetValue(info, (byte)1);
            info.GetType().GetField("sample_rate").SetValue(info, 16000u);
            await CallAsync(controller, "PlayFile", request);
            await CallAsync(controller, "PlayFile", request);
            object focus = type.GetField("focus", BindingFlags.Instance | BindingFlags.NonPublic).GetValue(controller);
            Assert.AreEqual("same-package", focus.GetType().GetProperty("Owner").GetValue(focus));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
            File.Delete(path);
        }
    }

    [Test]
    public async Task LocalSpeechProducesActualNonSilentPcm()
    {
        object synthesis = Runtime("AimdkLocalSpeech").GetMethod("Synthesize")
            .Invoke(null, new object[] { "Unity本地音频接口测试。" });
        await (Task)synthesis;
        float[] samples = (float[])synthesis.GetType().GetProperty("Result").GetValue(synthesis);
        Assert.Greater(samples.Length, 1600);
        double energy = 0;
        foreach (float sample in samples) energy += sample * sample;
        Assert.Greater(energy, .01);
    }
#endif
}
