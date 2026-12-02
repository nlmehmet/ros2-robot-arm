$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'

Add-Type -TypeDefinition @'
using System;
using System.ComponentModel;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;

public static class RobotArmModeHotkeys
{
    private const uint NoRepeat = 0x4000;
    private const uint HotkeyMessage = 0x0312;
    private const uint RemoveMessage = 1;
    private const uint VirtualF6 = 0x75;

    [StructLayout(LayoutKind.Sequential)]
    private struct Message
    {
        public IntPtr Window;
        public uint Id;
        public UIntPtr WParam;
        public IntPtr LParam;
        public uint Time;
        public int X;
        public int Y;
    }

    [DllImport("user32.dll", SetLastError = true)]
    private static extern bool RegisterHotKey(IntPtr window, int id, uint modifiers, uint key);

    [DllImport("user32.dll")]
    private static extern bool UnregisterHotKey(IntPtr window, int id);

    [DllImport("user32.dll")]
    private static extern bool PeekMessage(out Message message, IntPtr window, uint min, uint max, uint flags);

    [DllImport("user32.dll")]
    private static extern IntPtr GetForegroundWindow();

    [DllImport("user32.dll", CharSet = CharSet.Unicode)]
    private static extern int GetClassName(IntPtr window, StringBuilder name, int capacity);

    [DllImport("user32.dll")]
    private static extern short GetAsyncKeyState(int key);

    private static bool KeyDown(int key)
    {
        return GetAsyncKeyState(key) < 0;
    }

    private static void SendMode(int mode)
    {
        Console.WriteLine(mode);
        Console.Out.Flush();
    }

    public static void Run()
    {
        var input = Console.OpenStandardInput();
        var buffer = new byte[64];
        var heartbeat = input.ReadAsync(buffer, 0, buffer.Length);
        var lastHeartbeat = Stopwatch.StartNew();
        int registered = 0;
        try
        {
            while (registered < 3)
            {
                if (!RegisterHotKey(IntPtr.Zero, registered + 1, NoRepeat, VirtualF6 + (uint)registered))
                    throw new Win32Exception(Marshal.GetLastWin32Error(),
                        "Could not register F" + (6 + registered) + " (possibly already assigned)");
                registered++;
            }
            var foreground = IntPtr.Zero;
            var windowClass = new StringBuilder(64);
            bool wslgFocused = false;
            bool[] wasDown = new bool[registered];
            for (int index = 0; index < registered; index++)
                wasDown[index] = KeyDown((int)VirtualF6 + index);
            Console.WriteLine("ready");
            Console.Out.Flush();
            while (true)
            {
                if (heartbeat.IsCompleted)
                {
                    if (heartbeat.GetAwaiter().GetResult() == 0)
                        return;
                    lastHeartbeat.Restart();
                    heartbeat = input.ReadAsync(buffer, 0, buffer.Length);
                }
                if (lastHeartbeat.ElapsedMilliseconds >= 1500)
                    return;

                IntPtr current = GetForegroundWindow();
                if (current != foreground)
                {
                    foreground = current;
                    windowClass.Clear();
                    wslgFocused = GetClassName(current, windowClass, windowClass.Capacity) != 0 &&
                        windowClass.ToString() == "RAIL_WINDOW";
                }
                Message message;
                while (PeekMessage(out message, IntPtr.Zero, HotkeyMessage, HotkeyMessage, RemoveMessage))
                {
                    if (!wslgFocused)
                        SendMode((int)message.WParam.ToUInt64());
                }

                // WSLg RemoteApp focus can skip WM_HOTKEY for physical F-keys.
                // Read only these three keys, and use one route per foreground window.
                bool modified = wslgFocused &&
                    (KeyDown(0x10) || KeyDown(0x11) || KeyDown(0x12) || KeyDown(0x5B) || KeyDown(0x5C));
                for (int index = 0; index < registered; index++)
                {
                    bool down = KeyDown((int)VirtualF6 + index);
                    if (wslgFocused && !modified && down && !wasDown[index])
                        SendMode(index + 1);
                    wasDown[index] = down;
                }
                Thread.Sleep(wslgFocused ? 16 : 50);
            }
        }
        finally
        {
            for (int id = 1; id <= registered; id++)
                UnregisterHotKey(IntPtr.Zero, id);
        }
    }
}
'@

try {
    [RobotArmModeHotkeys]::Run()
} catch {
    $failure = $_.Exception.GetBaseException()
    [Console]::Error.WriteLine($failure.Message)
    if ($failure -is [ComponentModel.Win32Exception]) {
        [Console]::Error.WriteLine("Win32 error: $($failure.NativeErrorCode)")
    }
    exit 1
}
