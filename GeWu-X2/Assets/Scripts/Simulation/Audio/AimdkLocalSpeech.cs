using System;
using System.IO;
using System.Runtime.InteropServices;
using System.Threading;
using System.Threading.Tasks;

namespace NavigationSimulation
{
    /// <summary>Local synthesis only; the returned PCM is played by Unity.</summary>
    public static class AimdkLocalSpeech
    {
        public static Task<float[]> Synthesize(string text)
        {
            var completion = new TaskCompletionSource<float[]>();
#if UNITY_STANDALONE_WIN || UNITY_EDITOR_WIN
            var thread = new Thread(() =>
            {
                string path = Path.Combine(Path.GetTempPath(), "x02-tts-" + Guid.NewGuid() + ".wav");
                try
                {
                    int result = X02SynthesizeSpeech(text, path);
                    if (result < 0) Marshal.ThrowExceptionForHR(result);
                    completion.SetResult(AimdkPcm.ReadWave(File.ReadAllBytes(path)));
                }
                catch (Exception error)
                {
                    completion.SetException(new InvalidOperationException(
                        "Local Windows speech synthesis failed: " + error.GetBaseException().Message, error));
                }
                finally
                {
                    if (File.Exists(path))
                        File.Delete(path);
                }
            });
            thread.IsBackground = true;
            thread.SetApartmentState(ApartmentState.STA);
            thread.Start();
#else
            completion.SetException(new PlatformNotSupportedException(
                "A local TTS synthesizer has not been configured on this platform."));
#endif
            return completion.Task;
        }

#if UNITY_STANDALONE_WIN || UNITY_EDITOR_WIN
        [DllImport("x02_unity_speech", CharSet = CharSet.Unicode, CallingConvention = CallingConvention.Cdecl)]
        static extern int X02SynthesizeSpeech(string text, string wavePath);
#endif
    }
}
