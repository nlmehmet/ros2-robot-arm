$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'

Add-Type -TypeDefinition @'
using System;
using System.ComponentModel;
using System.Diagnostics;
using System.Runtime.InteropServices;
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

                // Windows queues registered hotkeys with RViz/WSLg in the foreground too.
                // Reading the queue preserves a tap even if it has already been released.
                Message message;
                while (PeekMessage(out message, IntPtr.Zero, HotkeyMessage, HotkeyMessage, RemoveMessage))
                {
                    ulong mode = message.WParam.ToUInt64();
                    if (mode < 1 || mode > (ulong)registered)
                        continue;
                    Console.WriteLine(mode);
                    Console.Out.Flush();
                    Console.Error.WriteLine(DateTimeOffset.UtcNow.ToString("o") + " WM_HOTKEY mode=" + mode);
                }
                Thread.Sleep(50);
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
