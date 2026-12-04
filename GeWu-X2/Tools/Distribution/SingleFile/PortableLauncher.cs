using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.IO.Compression;
using System.Reflection;
using System.Security.Cryptography;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;

internal static class PortableLauncher
{
    static string Hash(string path, CancellationToken cancellation)
    {
        using (var sha = SHA256.Create())
        using (var file = File.OpenRead(path))
        {
            var buffer = new byte[65536];
            int count;
            while ((count = file.Read(buffer, 0, buffer.Length)) > 0)
            {
                cancellation.ThrowIfCancellationRequested();
                sha.TransformBlock(buffer, 0, count, buffer, 0);
            }
            sha.TransformFinalBlock(new byte[0], 0, 0);
            return BitConverter.ToString(sha.Hash).Replace("-", "").ToLowerInvariant();
        }
    }

    static void Report(IProgress<StartupProgress> progress, int stage, string detail, int percent = -1)
    {
        if (progress != null) progress.Report(new StartupProgress(stage, detail, percent));
    }

    static void Verify(string directory, IProgress<StartupProgress> progress, CancellationToken cancellation)
    {
        var expected = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
        using (var reader = new StreamReader(Assembly.GetExecutingAssembly().GetManifestResourceStream("manifest")))
        {
            var entries = reader.ReadToEnd().Split(new[] { '\n' }, StringSplitOptions.RemoveEmptyEntries);
            int verified = 0;
            string line;
            foreach (string entry in entries)
            {
                cancellation.ThrowIfCancellationRequested();
                line = entry.TrimEnd('\r');
                int tab = line.IndexOf('\t');
                if (tab < 0) throw new IOException("Invalid package manifest");
                string relative = line.Substring(tab + 1).Replace('/', Path.DirectorySeparatorChar);
                expected.Add(relative);
                string path = Path.GetFullPath(Path.Combine(directory, relative));
                if (!path.StartsWith(directory + Path.DirectorySeparatorChar, StringComparison.OrdinalIgnoreCase)
                    || !File.Exists(path) || Hash(path, cancellation) != line.Substring(0, tab))
                    throw new IOException("Package verification failed: " + relative);
                verified++;
                Report(progress, 1, "正在校验资源文件 " + verified + " / " + entries.Length,
                       verified * 100 / entries.Length);
            }
        }
        VerifyContents(directory, directory, expected, cancellation);
    }

    static void VerifyContents(string root, string directory, HashSet<string> expected,
                               CancellationToken cancellation)
    {
        if ((File.GetAttributes(directory) & FileAttributes.ReparsePoint) != 0)
            throw new IOException("缓存目录包含链接，需要重新准备。");
        foreach (string path in Directory.GetFileSystemEntries(directory))
        {
            cancellation.ThrowIfCancellationRequested();
            FileAttributes attributes = File.GetAttributes(path);
            if ((attributes & FileAttributes.ReparsePoint) != 0)
                throw new IOException("缓存包含链接，需要重新准备。");
            if ((attributes & FileAttributes.Directory) != 0)
            {
                VerifyContents(root, path, expected, cancellation);
                continue;
            }
            string relative = path.Substring(root.Length + 1);
            string timerDirectory = Path.GetFileNameWithoutExtension(BuildInfo.Player) +
                "_Data" + Path.DirectorySeparatorChar + "ML-Agents" + Path.DirectorySeparatorChar +
                "Timers" + Path.DirectorySeparatorChar;
            if (expected.Contains(relative) || relative == ".complete" ||
                relative.StartsWith("Logs" + Path.DirectorySeparatorChar, StringComparison.OrdinalIgnoreCase) ||
                (relative.StartsWith(timerDirectory, StringComparison.OrdinalIgnoreCase) &&
                 relative.EndsWith("_timers.json", StringComparison.OrdinalIgnoreCase)) ||
                relative == Path.GetFileNameWithoutExtension(BuildInfo.Player) + "_timers.json")
                continue;
            throw new IOException("缓存包含未知文件，需要重新准备：" + relative);
        }
    }

    static string Prepare(IProgress<StartupProgress> progress, CancellationToken cancellation)
    {
        string parent = Environment.GetEnvironmentVariable("X02_PORTABLE_CACHE");
        if (String.IsNullOrEmpty(parent))
            parent = Environment.GetEnvironmentVariable("UNITY_PORTABLE_CACHE");
        if (String.IsNullOrEmpty(parent))
            parent = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                                  "GongxunSimulator", "Portable");
        parent = Path.GetFullPath(parent);
        Directory.CreateDirectory(parent);
        string root = Path.Combine(parent, BuildInfo.Version.Substring(0, 16));
        using (var mutex = new Mutex(false, "Local\\X02Portable_" + BuildInfo.Version))
        {
            bool locked = false;
            try
            {
                Report(progress, 0, "正在准备资源；首次启动需要解压，之后会复用缓存。");
                try
                {
                    int result = WaitHandle.WaitAny(new WaitHandle[] { mutex, cancellation.WaitHandle },
                                                    TimeSpan.FromMinutes(10));
                    if (result == 1) cancellation.ThrowIfCancellationRequested();
                    locked = result == 0;
                }
                catch (AbandonedMutexException) { locked = true; }
                if (!locked) throw new IOException("Timed out waiting for another extraction");
                cancellation.ThrowIfCancellationRequested();
                if (File.Exists(Path.Combine(root, ".complete"))
                    && File.ReadAllText(Path.Combine(root, ".complete")) == BuildInfo.Version
                    && File.Exists(Path.Combine(root, BuildInfo.Player)))
                {
                    Report(progress, 0, "资源缓存已就绪，无需再次解压。", 100);
                    try
                    {
                        Verify(root, progress, cancellation);
                        return root;
                    }
                    catch (IOException)
                    {
                        Report(progress, 0, "缓存不完整，正在重新准备资源。");
                    }
                }
                string staging = Path.Combine(parent, "s-" + Guid.NewGuid().ToString("N"));
                Directory.CreateDirectory(staging);
                try
                {
                    // Decode the solid LZMA payload to a temporary seekable ZIP.
                    // It is removed even if extraction or manifest validation fails.
                    using (var decoded = new FileStream(
                        Path.Combine(parent, "payload-" + Guid.NewGuid().ToString("N") + ".tmp"),
                        FileMode.CreateNew, FileAccess.ReadWrite, FileShare.None, 65536,
                        FileOptions.DeleteOnClose))
                    {
                        using (var stream = Assembly.GetExecutingAssembly().GetManifestResourceStream("payload"))
                        {
                            var header = new BinaryReader(stream);
                            byte[] properties = header.ReadBytes(5);
                            if (properties.Length != 5 || header.ReadBytes(8).Length != 8)
                                throw new IOException("Truncated LZMA payload");
                            var decoder = new SevenZip.Compression.LZMA.Decoder();
                            decoder.SetDecoderProperties(properties);
                            using (var tracked = new ExtractionStream(decoded, progress, cancellation))
                                decoder.Code(stream, tracked, -1, BuildInfo.ArchiveSize, null);
                            if (decoded.Length != BuildInfo.ArchiveSize)
                                throw new IOException("Invalid decompressed payload size");
                        }
                        decoded.Position = 0;
                        using (var zip = new ZipArchive(decoded, ZipArchiveMode.Read, true))
                        {
                            int extracted = 0;
                            foreach (var entry in zip.Entries)
                            {
                                cancellation.ThrowIfCancellationRequested();
                                string path = Path.GetFullPath(Path.Combine(staging, entry.FullName.Replace('/', Path.DirectorySeparatorChar)));
                                if (!path.StartsWith(staging + Path.DirectorySeparatorChar, StringComparison.OrdinalIgnoreCase))
                                    throw new IOException("Unsafe archive entry: " + entry.FullName);
                                if (entry.Name.Length == 0) continue;
                                Directory.CreateDirectory(Path.GetDirectoryName(path));
                                using (var input = entry.Open())
                                using (var output = File.Create(path))
                                {
                                    var buffer = new byte[65536];
                                    int count;
                                    while ((count = input.Read(buffer, 0, buffer.Length)) > 0)
                                    {
                                        cancellation.ThrowIfCancellationRequested();
                                        output.Write(buffer, 0, count);
                                    }
                                }
                                extracted++;
                                Report(progress, 0, "正在展开场景文件 " + extracted + " / " + zip.Entries.Count,
                                       85 + extracted * 15 / zip.Entries.Count);
                            }
                        }
                    }
                    Verify(staging, progress, cancellation);
                    cancellation.ThrowIfCancellationRequested();
                    File.WriteAllText(Path.Combine(staging, ".complete"), BuildInfo.Version);
                    if (Directory.Exists(root))
                        Directory.Move(root, Path.Combine(parent, "old-" + Guid.NewGuid().ToString("N")));
                    Directory.Move(staging, root);
                }
                finally
                {
                    if (Directory.Exists(staging))
                    {
                        if (!Path.GetFullPath(staging).StartsWith(
                                parent.TrimEnd(Path.DirectorySeparatorChar, Path.AltDirectorySeparatorChar) +
                                Path.DirectorySeparatorChar,
                                StringComparison.OrdinalIgnoreCase) ||
                            (File.GetAttributes(staging) & FileAttributes.ReparsePoint) != 0)
                            throw new IOException("Refusing to remove an unexpected staging path.");
                        Directory.Delete(staging, true);
                    }
                }
                return root;
            }
            finally { if (locked) mutex.ReleaseMutex(); }
        }
    }

    // The bundled decoder does not invoke ICodeProgress; observe its output writes instead.
    sealed class ExtractionStream : Stream
    {
        readonly Stream _output;
        readonly IProgress<StartupProgress> _progress;
        readonly CancellationToken _cancellation;
        readonly Stopwatch _updates = Stopwatch.StartNew();

        internal ExtractionStream(Stream output, IProgress<StartupProgress> progress, CancellationToken cancellation)
        { _output = output; _progress = progress; _cancellation = cancellation; }

        public override void Write(byte[] buffer, int offset, int count)
        {
            _cancellation.ThrowIfCancellationRequested();
            _output.Write(buffer, offset, count);
            if (_updates.ElapsedMilliseconds < 100) return;
            _updates.Restart();
            int percent = (int)(_output.Position * 85 / BuildInfo.ArchiveSize);
            Report(_progress, 0, "正在解压场景资源 " + (_output.Position / 1048576) + " / " +
                   (BuildInfo.ArchiveSize / 1048576) + " MB", percent);
        }

        public override void Flush() { _output.Flush(); }
        public override bool CanRead { get { return false; } }
        public override bool CanSeek { get { return false; } }
        public override bool CanWrite { get { return true; } }
        public override long Length { get { return _output.Length; } }
        public override long Position { get { return _output.Position; } set { throw new NotSupportedException(); } }
        public override int Read(byte[] buffer, int offset, int count) { throw new NotSupportedException(); }
        public override long Seek(long offset, SeekOrigin origin) { throw new NotSupportedException(); }
        public override void SetLength(long value) { throw new NotSupportedException(); }
    }

    static string Quote(string value)
    {
        var result = new StringBuilder("\"");
        int slashes = 0;
        foreach (char c in value)
        {
            if (c == '\\') { slashes++; continue; }
            result.Append('\\', c == '"' ? slashes * 2 + 1 : slashes);
            result.Append(c);
            slashes = 0;
        }
        return result.Append('\\', slashes * 2).Append('"').ToString();
    }

    static void Launch(string[] args, IProgress<StartupProgress> progress, CancellationToken cancellation)
    {
        string root = Prepare(progress, cancellation);
        cancellation.ThrowIfCancellationRequested();
        Report(progress, 2, "正在打开机器人工作台，请稍候。");
        args = PlayerArguments(args, root);
        var forwarded = new StringBuilder();
        foreach (string arg in args) forwarded.Append(Quote(arg)).Append(' ');
        var start = new ProcessStartInfo(Path.Combine(root, BuildInfo.Player), forwarded.ToString());
        start.WorkingDirectory = root;
        start.UseShellExecute = false;
        using (var process = Process.Start(start))
        {
            if (Array.IndexOf(args, "-batchmode") >= 0 || Array.IndexOf(args, "-nographics") >= 0) return;
            try
            {
                var waiting = Stopwatch.StartNew();
                bool slowStartupReported = false;
                while (true)
                {
                    cancellation.ThrowIfCancellationRequested();
                    process.Refresh();
                    if (process.HasExited)
                        throw new IOException("模拟器在工作台出现前退出，退出码：" + process.ExitCode);
                    if (process.MainWindowHandle != IntPtr.Zero) return;
                    if (!slowStartupReported && waiting.Elapsed.TotalSeconds >= 30)
                    {
                        Report(progress, 2, "窗口打开较慢，仍在等待；你可以取消后重试。");
                        slowStartupReported = true;
                    }
                    cancellation.WaitHandle.WaitOne(200);
                }
            }
            catch (OperationCanceledException)
            {
                if (!process.HasExited)
                {
                    process.CloseMainWindow();
                    if (!process.WaitForExit(3000)) process.Kill();
                }
                throw;
            }
        }
    }

    static void AddDefault(List<string> arguments, string name, string value = null)
    {
        foreach (string argument in arguments)
            if (argument == name || argument.StartsWith(name + "=", StringComparison.Ordinal))
                return;
        arguments.Add(name);
        if (value != null) arguments.Add(value);
    }

    static string[] PlayerArguments(string[] args, string root)
    {
        var arguments = new List<string>(args);
        foreach (string flag in new[] { "--x2-portable-grasp", "--grasp-bench", "--disable-bootstrap",
            "--rgbd-hd", "--no-compressed-rgb", "--free-base", "--control-render-60hz", "-popupwindow" })
            AddDefault(arguments, flag);
        AddDefault(arguments, "--ros-ip", "127.0.0.1");
        AddDefault(arguments, "--ros-port", "7447");
        AddDefault(arguments, "--sim-speed", "1");
        AddDefault(arguments, "-screen-fullscreen", "0");
        string logs = Path.Combine(root, "Logs");
        Directory.CreateDirectory(logs);
        AddDefault(arguments, "-logFile", Path.Combine(logs, "Player.log"));
        return arguments.ToArray();
    }

    [STAThread]
    static void Main(string[] args)
    {
        Application.EnableVisualStyles();
        if (Array.IndexOf(args, "--portable-extract-only") >= 0)
        {
            try { Prepare(null, CancellationToken.None); }
            catch (Exception error)
            {
                Console.Error.WriteLine(error.Message);
                Environment.ExitCode = 1;
            }
            return;
        }
        if (Array.IndexOf(args, "-batchmode") >= 0 || Array.IndexOf(args, "-nographics") >= 0)
        {
            try { Launch(args, null, CancellationToken.None); }
            catch (Exception error)
            {
                Console.Error.WriteLine(error.Message);
                Environment.ExitCode = 1;
            }
            return;
        }
        using (var window = new StartupWindow())
        {
            window.Shown += async delegate
            {
                var progress = new Progress<StartupProgress>(window.UpdateProgress);
                try
                {
                    await Task.Run(() => Launch(args, progress, window.Cancellation));
                    window.Complete();
                }
                catch (OperationCanceledException) { window.Complete(); }
                catch (Exception error)
                {
                    Environment.ExitCode = 1;
                    window.ShowFailure(error.Message);
                }
            };
            Application.Run(window);
        }
    }
}
