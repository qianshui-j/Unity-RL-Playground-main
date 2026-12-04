using System;
using System.IO;
using System.Text;

namespace NavigationSimulation
{
    /// <summary>Decode the AimDK S16LE contract into 16kHz mono Unity samples.</summary>
    public static class AimdkPcm
    {
        public const int SampleRate = 16000;

        public static float[] Decode(byte[] bytes, int channels, int sampleRate)
        {
            if (bytes == null || bytes.Length == 0 || channels < 1 || channels > 32 ||
                sampleRate < 1000 || sampleRate > 192000 || bytes.Length % (channels * 2) != 0)
                throw new ArgumentException("PCM requires complete S16LE frames and valid channels/sample rate.");
            int frames = bytes.Length / (channels * 2);
            float[] mono = new float[frames];
            for (int frame = 0; frame < frames; frame++)
            {
                float sum = 0;
                for (int channel = 0; channel < channels; channel++)
                {
                    int offset = (frame * channels + channel) * 2;
                    sum += (short)(bytes[offset] | bytes[offset + 1] << 8) / 32768f;
                }
                mono[frame] = sum / channels;
            }
            if (sampleRate == SampleRate)
                return mono;
            int count = Math.Max(1, (int)Math.Round((double)frames * SampleRate / sampleRate));
            float[] result = new float[count];
            for (int index = 0; index < count; index++)
            {
                double position = (double)index * sampleRate / SampleRate;
                int first = Math.Min(frames - 1, (int)position);
                int second = Math.Min(frames - 1, first + 1);
                result[index] = mono[first] + (mono[second] - mono[first]) * (float)(position - first);
            }
            return result;
        }

        public static float[] ReadWave(byte[] bytes)
        {
            using (var stream = new MemoryStream(bytes))
            using (var reader = new BinaryReader(stream))
            {
                if (bytes.Length < 12 || FourCC(reader) != "RIFF")
                    throw new ArgumentException("Not a RIFF WAV file.");
                uint riffSize = reader.ReadUInt32();
                if (riffSize > bytes.Length - 8 || FourCC(reader) != "WAVE")
                    throw new ArgumentException("Invalid WAV container.");
                int channels = 0, rate = 0;
                byte[] pcm = null;
                while (stream.Position + 8 <= bytes.Length)
                {
                    string kind = FourCC(reader);
                    uint length = reader.ReadUInt32();
                    long end = stream.Position + length;
                    if (end > bytes.Length)
                        throw new ArgumentException("Truncated WAV chunk.");
                    if (kind == "fmt ")
                    {
                        if (length < 16)
                            throw new ArgumentException("Invalid WAV format.");
                        ushort format = reader.ReadUInt16();
                        channels = reader.ReadUInt16();
                        rate = (int)reader.ReadUInt32();
                        reader.ReadUInt32();
                        ushort alignment = reader.ReadUInt16();
                        ushort bits = reader.ReadUInt16();
                        if (format == 0xfffe && length >= 40)
                        {
                            reader.ReadUInt16();
                            reader.ReadUInt16();
                            reader.ReadUInt32();
                            byte[] subformat = reader.ReadBytes(16);
                            byte[] pcmGuid = { 1, 0, 0, 0, 0, 0, 16, 0, 128, 0, 0, 170, 0, 56, 155, 113 };
                            for (int index = 0; index < 16; index++)
                                if (subformat[index] != pcmGuid[index])
                                    throw new ArgumentException("Unsupported WAV extensible subformat.");
                            format = 1;
                        }
                        if (format != 1 || bits != 16 || alignment != channels * 2)
                            throw new ArgumentException("Only S16LE PCM WAV is supported.");
                    }
                    else if (kind == "data")
                    {
                        pcm = reader.ReadBytes(checked((int)length));
                    }
                    stream.Position = Math.Min(bytes.Length, end + (length & 1));
                }
                return Decode(pcm, channels, rate);
            }
        }

        static string FourCC(BinaryReader reader)
        {
            return Encoding.ASCII.GetString(reader.ReadBytes(4));
        }
    }
}
