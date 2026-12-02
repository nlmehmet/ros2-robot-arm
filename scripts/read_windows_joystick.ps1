param(
    [Parameter(Mandatory = $true)]
    [ValidatePattern('^COM[1-9][0-9]{0,2}$')]
    [string]$Port
)

$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
[Console]::OutputEncoding = [Text.UTF8Encoding]::new($false)
$serial = [IO.Ports.SerialPort]::new($Port, 115200, 'None', 8, 'One')
$serial.DtrEnable = $true
# Inspect a gap before WSL's 250 ms forwarding deadline. The Windows
# reader still allows 500 ms since its last successful COM read.
$serial.ReadTimeout = 100
$exitCode = 0
$operation = 'PnP ownership'
$total = 0
try {
    $device = Get-PnpDevice -PresentOnly -Class Ports |
        Where-Object { $_.Status -eq 'OK' -and $_.InstanceId -match '^USB\\VID_1209&PID_0001(?:&|\\)' } |
        Where-Object {
            $path = "HKLM:\SYSTEM\CurrentControlSet\Enum\$($_.InstanceId)\Device Parameters"
            (Get-ItemPropertyValue -LiteralPath $path -Name PortName) -eq $Port
        } |
        Select-Object -First 1
    if (-not $device) {
        throw "Windows does not expose the STM32 (1209:0001) as $Port. Check USB/IP attachment and the COM name."
    }
    $driver = (Get-PnpDeviceProperty -InstanceId $device.InstanceId -KeyName DEVPKEY_Device_Service).Data
    [Console]::Error.WriteLine("Windows PnP: STM32 (1209:0001), $Port, driver $driver")
    $operation = 'exclusive COM open'
    $serial.Open()
    $serial.DiscardInBuffer()
    [Console]::Error.WriteLine("Opened $Port at 115200 baud with DTR")
    $outputStream = [Console]::OpenStandardOutput()
    $inputStream = [Console]::OpenStandardInput()
    $heartbeat = [byte[]]::new(64)
    $keepalive = $inputStream.ReadAsync($heartbeat, 0, $heartbeat.Length)
    $lastHeartbeat = [Diagnostics.Stopwatch]::StartNew()
    $lastRead = [Diagnostics.Stopwatch]::StartNew()
    $reportedGap = $false
    $buffer = [byte[]]::new(256)
    while ($true) {
        $operation = 'WSL heartbeat'
        if ($keepalive.IsCompleted) {
            if ($keepalive.GetAwaiter().GetResult() -eq 0) {
                break
            }
            $lastHeartbeat.Restart()
            $keepalive = $inputStream.ReadAsync($heartbeat, 0, $heartbeat.Length)
        } elseif ($lastHeartbeat.ElapsedMilliseconds -ge 1500) {
            throw 'WSL relay heartbeat expired'
        }
        $operation = 'COM read'
        try {
            $count = $serial.Read($buffer, 0, $buffer.Length)
        } catch [TimeoutException] {
            if ($lastRead.ElapsedMilliseconds -ge 500) { throw }
            if (-not $reportedGap) {
                [Console]::Error.WriteLine(('{0:o} COM read gap: {1} ms without bytes after {2} received bytes' -f
                    [DateTimeOffset]::UtcNow, $lastRead.ElapsedMilliseconds, $total))
                $reportedGap = $true
            }
            continue
        }
        $lastRead.Restart()
        $reportedGap = $false
        $total += $count
        $operation = 'WSL pipe write'
        $write = $outputStream.WriteAsync($buffer, 0, $count)
        if (-not $write.Wait(250)) {
            throw 'WSL output pipe write timed out'
        }
    }
} catch {
    $failure = $_.Exception.GetBaseException()
    [Console]::Error.WriteLine(("{0:o} {1} after {2} received bytes: {3} (0x{4:X8}): {5}" -f
        [DateTimeOffset]::Now, $operation, $total, $failure.GetType().Name, $failure.HResult, $failure.Message))
    $exitCode = 1
} finally {
    $serial.Dispose()
}
exit $exitCode
