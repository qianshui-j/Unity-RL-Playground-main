using System;
using System.Runtime.InteropServices;
using System.Text;

namespace NavigationSimulation
{
    /// <summary>Native desktop decoration and window-manager operations, scoped to this process.</summary>
    internal sealed class DesktopWindowNative : IDisposable
    {
        public bool Available => window != IntPtr.Zero;
        public bool CloseRequested => closeRequested;
        volatile bool closeRequested;
        IntPtr window;

#if UNITY_STANDALONE_WIN && !UNITY_EDITOR
        const int Caption = 0x00C00000;
        const int Popup = unchecked((int)0x80000000);
        WindowProcedure procedure;
        bool frameInstalled, reportedInstallError;
        static readonly UIntPtr SubclassId = new UIntPtr(0x583032);
        static readonly System.Collections.Generic.List<WindowProcedure> retainedCallbacks =
            new System.Collections.Generic.List<WindowProcedure>();
        string frameError;
        public bool IsMaximized => IsZoomed(window);

        public void Refresh()
        {
            bool installedNow = false;
            if (window == IntPtr.Zero || !IsWindow(window))
            {
                frameInstalled = false;
                window = IntPtr.Zero;
                uint ownProcess = GetCurrentProcessId();
                EnumWindows((candidate, context) =>
                {
                    GetWindowThreadProcessId(candidate, out uint owner);
                    if (owner != ownProcess) return true;
                    var name = new StringBuilder(64);
                    GetClassName(candidate, name, name.Capacity);
                    if (name.ToString() != "UnityWndClass") return true;
                    window = candidate;
                    return false;
                }, IntPtr.Zero);
            }
            if (window != IntPtr.Zero && !frameInstalled)
            {
                if (procedure == null) procedure = HandleWindowMessage;
                frameInstalled = SetWindowSubclass(window, procedure, SubclassId, UIntPtr.Zero);
                if (!frameInstalled)
                {
                    if (!reportedInstallError)
                        UnityEngine.Debug.LogWarning("Custom desktop frame installation failed: " +
                            Marshal.GetLastWin32Error());
                    reportedInstallError = true;
                    return;
                }
                installedNow = true;
                int noBorder = unchecked((int)0xFFFFFFFE);
                DwmSetWindowAttribute(window, 34, ref noBorder, sizeof(int));
            }
            if (frameError != null)
            {
                UnityEngine.Debug.LogError("Desktop frame callback: " + frameError);
                frameError = null;
            }
            if (!Available || UnityEngine.Screen.fullScreen) return;
            int style = GetWindowLong(window, -16);
            // Preserve resizing, taskbar commands and Alt+F4, including -popupwindow launches.
            // Convert Unity's initial popup to a regular resizable window so
            // maximize respects the monitor work area instead of covering the taskbar.
            int desired = (style & ~(Caption | Popup)) |
                0x00040000 | 0x00080000 | 0x00020000 | 0x00010000;
            if (style == desired && !installedNow) return;
            GetClientRect(window, out WindowRect client);
            SetWindowLong(window, -16, desired);
            uint flags = 0x0020 | 0x0002 | 0x0004 | 0x0010;
            if (IsZoomed(window) || IsIconic(window)) flags |= 0x0001;
            // WM_NCCALCSIZE keeps the entire window as client pixels: no native top strip.
            SetWindowPos(window, IntPtr.Zero, 0, 0,
                client.Right - client.Left, client.Bottom - client.Top, flags);
        }

        IntPtr HandleWindowMessage(IntPtr hwnd, uint message, IntPtr wParam, IntPtr lParam,
            UIntPtr subclassId, UIntPtr reference)
        {
            bool forwarded = false;
            IntPtr forwardedResult = IntPtr.Zero;
            try
            {
                if (message == 0x0010) // WM_CLOSE
                {
                    // Never let Unity unload Mono while a managed subclass callback
                    // is still on the native message stack. Quit from the next Update.
                    closeRequested = true;
                    return IntPtr.Zero;
                }
                if (message == 0x0083) return IntPtr.Zero; // WM_NCCALCSIZE
                if (message == 0x0082) // WM_NCDESTROY
                {
                    RemoveWindowSubclass(hwnd, procedure, SubclassId);
                    frameInstalled = false;
                }
                bool popup = (GetWindowLong(hwnd, -16) & Popup) != 0;
                if (message == 0x0024 && !popup && lParam != IntPtr.Zero) // WM_GETMINMAXINFO
                {
                    forwardedResult = ForwardMessage(hwnd, message, wParam, lParam);
                    forwarded = true;
                    var monitor = new MonitorInfo { Size = Marshal.SizeOf<MonitorInfo>() };
                    if (GetMonitorInfo(MonitorFromWindow(hwnd, 2), ref monitor))
                    {
                        var limits = Marshal.PtrToStructure<MinMaxInfo>(lParam);
                        limits.MaxPosition = new WindowPoint
                        {
                            X = monitor.Work.Left - monitor.Bounds.Left,
                            Y = monitor.Work.Top - monitor.Bounds.Top
                        };
                        limits.MaxSize = new WindowPoint
                        {
                            X = monitor.Work.Right - monitor.Work.Left,
                            Y = monitor.Work.Bottom - monitor.Work.Top
                        };
                        Marshal.StructureToPtr(limits, lParam, false);
                    }
                    return forwardedResult;
                }
                if (message == 0x0084 && !popup) // WM_NCHITTEST
                {
                    GetWindowRect(hwnd, out WindowRect bounds);
                    long packed = lParam.ToInt64();
                    int x = (short)(packed & 0xffff) - bounds.Left;
                    int y = (short)((packed >> 16) & 0xffff) - bounds.Top;
                    int width = bounds.Right - bounds.Left, height = bounds.Bottom - bounds.Top;
                    const int edge = 6;
                    if (x >= 0 && y >= 0 && x < width && y < height)
                    {
                        if (!IsZoomed(hwnd))
                        {
                            bool left = x < edge, right = x >= width - edge;
                            bool top = y < edge, bottom = y >= height - edge;
                            int hit = top ? (left ? 13 : right ? 14 : 12)
                                : bottom ? (left ? 16 : right ? 17 : 15) : left ? 10 : right ? 11 : 1;
                            if (hit != 1) return new IntPtr(hit);
                        }
                        // Match the shared CanvasScaler without calling Unity from a native callback.
                        // Windows owns title drag/double-click, including its mouse capture lifecycle.
                        double scale = Math.Sqrt(width / 1600d * height / 900d);
                        if (y < DesktopTitleBar.Height * scale &&
                            x < width - DesktopTitleBar.ControlsWidth * scale)
                            return new IntPtr(2); // HTCAPTION
                        return new IntPtr(1);
                    }
                }
            }
            catch (Exception error)
            {
                // Exceptions cannot cross the native callback boundary; report on the Unity thread.
                frameError = error.ToString();
            }
            return forwarded ? forwardedResult : ForwardMessage(hwnd, message, wParam, lParam);
        }

        IntPtr ForwardMessage(IntPtr hwnd, uint message, IntPtr wParam, IntPtr lParam) =>
            DefSubclassProc(hwnd, message, wParam, lParam);

        public void Minimize() => ShowWindow(window, 6);
        public void ToggleMaximize() => ShowWindow(window, IsMaximized ? 9 : 3);
        public void BeginDrag()
        {
            ReleaseCapture();
            SendMessage(window, 0x00A1, new IntPtr(2), IntPtr.Zero);
        }
        public void UpdateDrag() { }
        public void Dispose()
        {
            if (!frameInstalled || window == IntPtr.Zero || !IsWindow(window)) return;
            if (!RemoveWindowSubclass(window, procedure, SubclassId))
            {
                // Keep the native callback valid even if another window hook prevents removal.
                retainedCallbacks.Add(procedure);
                UnityEngine.Debug.LogWarning("Retaining the desktop frame callback until process exit.");
            }
            else UnityEngine.Debug.Log("[DesktopWindow] Native frame detached.");
            frameInstalled = false;
        }

        [StructLayout(LayoutKind.Sequential)]
        struct WindowRect { public int Left, Top, Right, Bottom; }
        [StructLayout(LayoutKind.Sequential)]
        struct WindowPoint { public int X, Y; }
        [StructLayout(LayoutKind.Sequential)]
        struct MinMaxInfo { public WindowPoint Reserved, MaxSize, MaxPosition, MinTrackSize, MaxTrackSize; }
        [StructLayout(LayoutKind.Sequential)]
        struct MonitorInfo { public int Size; public WindowRect Bounds, Work; public uint Flags; }
        [UnmanagedFunctionPointer(CallingConvention.Winapi)]
        delegate IntPtr WindowProcedure(IntPtr hwnd, uint message, IntPtr wParam, IntPtr lParam,
            UIntPtr subclassId, UIntPtr reference);
        delegate bool EnumWindowCallback(IntPtr candidate, IntPtr context);
        [DllImport("user32.dll")] static extern bool EnumWindows(EnumWindowCallback callback, IntPtr context);
        [DllImport("user32.dll")] static extern uint GetWindowThreadProcessId(IntPtr hwnd, out uint process);
        [DllImport("user32.dll", EntryPoint = "GetClassNameW", CharSet = CharSet.Unicode)]
        static extern int GetClassName(IntPtr hwnd, StringBuilder name, int count);
        [DllImport("kernel32.dll")] static extern uint GetCurrentProcessId();
        [DllImport("user32.dll", EntryPoint = "GetWindowLongW")] static extern int GetWindowLong(IntPtr hwnd, int index);
        [DllImport("user32.dll", EntryPoint = "SetWindowLongW")] static extern int SetWindowLong(IntPtr hwnd, int index, int value);
        [DllImport("user32.dll")] static extern bool IsWindow(IntPtr hwnd);
        [DllImport("user32.dll")] static extern bool IsZoomed(IntPtr hwnd);
        [DllImport("user32.dll")] static extern bool IsIconic(IntPtr hwnd);
        [DllImport("user32.dll")] static extern bool GetClientRect(IntPtr hwnd, out WindowRect rect);
        [DllImport("user32.dll")] static extern bool GetWindowRect(IntPtr hwnd, out WindowRect rect);
        [DllImport("comctl32.dll", SetLastError = true)]
        static extern bool SetWindowSubclass(IntPtr hwnd, WindowProcedure procedure, UIntPtr id, UIntPtr reference);
        [DllImport("comctl32.dll", SetLastError = true)]
        static extern bool RemoveWindowSubclass(IntPtr hwnd, WindowProcedure procedure, UIntPtr id);
        [DllImport("comctl32.dll")]
        static extern IntPtr DefSubclassProc(IntPtr hwnd, uint message, IntPtr wParam, IntPtr lParam);
        [DllImport("user32.dll")] static extern IntPtr MonitorFromWindow(IntPtr hwnd, uint flags);
        [DllImport("user32.dll", EntryPoint = "GetMonitorInfoW")] static extern bool GetMonitorInfo(IntPtr monitor, ref MonitorInfo info);
        [DllImport("dwmapi.dll")] static extern int DwmSetWindowAttribute(IntPtr hwnd, int attribute, ref int value, int size);
        [DllImport("user32.dll")] static extern bool SetWindowPos(IntPtr hwnd, IntPtr after, int x, int y, int width, int height, uint flags);
        [DllImport("user32.dll")] static extern bool ShowWindow(IntPtr hwnd, int command);
        [DllImport("user32.dll")] static extern bool ReleaseCapture();
        [DllImport("user32.dll", EntryPoint = "SendMessageW")] static extern IntPtr SendMessage(IntPtr hwnd, uint message, IntPtr wParam, IntPtr lParam);
#elif UNITY_STANDALONE_LINUX && !UNITY_EDITOR
        IntPtr display;
        IntPtr root;
        bool decorationsRemoved;
        bool dragging, restoringForDrag;
        int pointerStartX, pointerStartY, windowStartX, windowStartY;
        public bool IsMaximized => HasAtom("_NET_WM_STATE", "_NET_WM_STATE_MAXIMIZED_VERT") &&
            HasAtom("_NET_WM_STATE", "_NET_WM_STATE_MAXIMIZED_HORZ");

        public void Refresh()
        {
            if (display == IntPtr.Zero)
            {
                display = XOpenDisplay(IntPtr.Zero);
                if (display == IntPtr.Zero) return;
                root = XDefaultRootWindow(display);
            }
            if (!Available) window = FindWindow(root, 0);
            if (!Available || decorationsRemoved) return;
            // Motif hints are understood by X11 and XWayland window managers.
            IntPtr[] hints = { new IntPtr(2), IntPtr.Zero, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero };
            IntPtr atom = Atom("_MOTIF_WM_HINTS");
            XChangeProperty(display, window, atom, atom, 32, 0, hints, hints.Length);
            XFlush(display);
            decorationsRemoved = true;
        }

        IntPtr FindWindow(IntPtr parent, int depth)
        {
            if (depth > 5) return IntPtr.Zero;
            IntPtr[] owner = ReadProperty(parent, "_NET_WM_PID");
            if (owner.Length == 1 && owner[0].ToInt64() == System.Diagnostics.Process.GetCurrentProcess().Id)
                return parent;
            if (XQueryTree(display, parent, out _, out _, out IntPtr children, out uint count) == 0)
                return IntPtr.Zero;
            try
            {
                for (int i = 0; i < count; i++)
                {
                    IntPtr match = FindWindow(Marshal.ReadIntPtr(children, i * IntPtr.Size), depth + 1);
                    if (match != IntPtr.Zero) return match;
                }
                return IntPtr.Zero;
            }
            finally { if (children != IntPtr.Zero) XFree(children); }
        }

        IntPtr Atom(string name) => XInternAtom(display, name, false);
        IntPtr[] ReadProperty(IntPtr target, string name)
        {
            int result = XGetWindowProperty(display, target, Atom(name), IntPtr.Zero, new IntPtr(64),
                false, IntPtr.Zero, out _, out int format, out IntPtr count, out _, out IntPtr data);
            try
            {
                if (result != 0 || format != 32 || data == IntPtr.Zero) return Array.Empty<IntPtr>();
                var values = new IntPtr[count.ToInt32()];
                for (int i = 0; i < values.Length; i++) values[i] = Marshal.ReadIntPtr(data, i * IntPtr.Size);
                return values;
            }
            finally { if (data != IntPtr.Zero) XFree(data); }
        }
        bool HasAtom(string property, string value) => Array.IndexOf(ReadProperty(window, property), Atom(value)) >= 0;
        void Send(string message, long a, long b = 0, long c = 0, long d = 0, long e = 0)
        {
            var ev = new XEvent
            {
                Client = new XClientMessage
                {
                    Type = 33, SendEvent = 1, Display = display, Window = window,
                    MessageType = Atom(message), Format = 32,
                    A = new IntPtr(a), B = new IntPtr(b), C = new IntPtr(c), D = new IntPtr(d), E = new IntPtr(e)
                }
            };
            XSendEvent(display, root, false, new IntPtr((1 << 20) | (1 << 19)), ref ev);
            XFlush(display);
        }
        public void Minimize() { XIconifyWindow(display, window, XDefaultScreen(display)); XFlush(display); }
        public void ToggleMaximize() => Send("_NET_WM_STATE", IsMaximized ? 0 : 1,
            Atom("_NET_WM_STATE_MAXIMIZED_VERT").ToInt64(), Atom("_NET_WM_STATE_MAXIMIZED_HORZ").ToInt64(), 1);
        public void BeginDrag()
        {
            // Unity owns the implicit pointer grab on its own X connection.
            // A second connection cannot release that grab for EWMH interactive move.
            // Keep the grab and move the managed window from actual root-pointer deltas.
            XQueryPointer(display, window, out _, out _, out pointerStartX, out pointerStartY,
                out _, out _, out _);
            XTranslateCoordinates(display, window, root, 0, 0, out windowStartX, out windowStartY, out _);
            dragging = true;
            restoringForDrag = false;
        }
        public void UpdateDrag()
        {
            if (!dragging || !Available) return;
            XQueryPointer(display, window, out _, out _, out int x, out int y, out _, out _, out uint mask);
            if ((mask & (1 << 8)) == 0) { dragging = false; return; }
            if (Math.Abs(x - pointerStartX) + Math.Abs(y - pointerStartY) < 4) return;
            if (IsMaximized)
            {
                if (!restoringForDrag) ToggleMaximize();
                restoringForDrag = true;
                return;
            }
            if (restoringForDrag)
            {
                XTranslateCoordinates(display, window, root, 0, 0, out windowStartX, out windowStartY, out _);
                pointerStartX = x;
                pointerStartY = y;
                restoringForDrag = false;
            }
            XMoveWindow(display, window, windowStartX + x - pointerStartX, windowStartY + y - pointerStartY);
            XFlush(display);
        }
        public void Dispose() { if (display != IntPtr.Zero) XCloseDisplay(display); display = IntPtr.Zero; }

        [StructLayout(LayoutKind.Sequential)]
        struct XClientMessage
        {
            public int Type;
            public IntPtr Serial;
            public int SendEvent;
            public IntPtr Display, Window, MessageType;
            public int Format;
            public IntPtr A, B, C, D, E;
        }
        [StructLayout(LayoutKind.Explicit, Size = 192)]
        struct XEvent { [FieldOffset(0)] public XClientMessage Client; }
        const string X11 = "libX11.so.6";
        [DllImport(X11)] static extern IntPtr XOpenDisplay(IntPtr name);
        [DllImport(X11)] static extern IntPtr XDefaultRootWindow(IntPtr display);
        [DllImport(X11)] static extern int XDefaultScreen(IntPtr display);
        [DllImport(X11)] static extern IntPtr XInternAtom(IntPtr display, string name, bool onlyIfExists);
        [DllImport(X11)] static extern int XQueryTree(IntPtr display, IntPtr window, out IntPtr root, out IntPtr parent, out IntPtr children, out uint count);
        [DllImport(X11)] static extern int XGetWindowProperty(IntPtr display, IntPtr window, IntPtr property, IntPtr offset, IntPtr length, bool deleteProperty, IntPtr requestedType, out IntPtr type, out int format, out IntPtr count, out IntPtr remaining, out IntPtr data);
        [DllImport(X11)] static extern int XChangeProperty(IntPtr display, IntPtr window, IntPtr property, IntPtr type, int format, int mode, IntPtr[] data, int count);
        [DllImport(X11)] static extern int XSendEvent(IntPtr display, IntPtr window, bool propagate, IntPtr mask, ref XEvent ev);
        [DllImport(X11)] static extern int XQueryPointer(IntPtr display, IntPtr window, out IntPtr root, out IntPtr child, out int rootX, out int rootY, out int x, out int y, out uint mask);
        [DllImport(X11)] static extern int XTranslateCoordinates(IntPtr display, IntPtr source, IntPtr destination, int sourceX, int sourceY, out int x, out int y, out IntPtr child);
        [DllImport(X11)] static extern int XMoveWindow(IntPtr display, IntPtr window, int x, int y);
        [DllImport(X11)] static extern int XIconifyWindow(IntPtr display, IntPtr window, int screen);
        [DllImport(X11)] static extern int XFlush(IntPtr display);
        [DllImport(X11)] static extern int XFree(IntPtr data);
        [DllImport(X11)] static extern int XCloseDisplay(IntPtr display);
#else
        public bool IsMaximized => false;
        public void Refresh() { }
        public void Minimize() { }
        public void ToggleMaximize() { }
        public void BeginDrag() { }
        public void UpdateDrag() { }
        public void Dispose() { }
#endif
    }
}
