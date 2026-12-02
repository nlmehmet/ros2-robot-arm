param(
    [long]$LastByteUtc,
    [long]$FailureUtc
)

$ProgressPreference = 'SilentlyContinue'
[Console]::OutputEncoding = [Text.UTF8Encoding]::new($false)
$from = [DateTimeOffset]::FromUnixTimeSeconds($LastByteUtc).UtcDateTime.AddSeconds(-3)
$to = [DateTimeOffset]::FromUnixTimeSeconds($FailureUtc).UtcDateTime.AddSeconds(3)
$events = @()
$available = $true
foreach ($query in @(
    @{ Provider = 'Microsoft-Windows-Kernel-Power'; Id = 42,107,506,507 },
    @{ Provider = 'Microsoft-Windows-Power-Troubleshooter'; Id = 1 }
)) {
    try {
        $events += @(Get-WinEvent -FilterHashtable @{
            LogName = 'System'
            ProviderName = $query.Provider
            Id = $query.Id
            StartTime = $from.ToLocalTime()
            EndTime = $to.ToLocalTime()
        } -MaxEvents 8 -ErrorAction Stop)
    } catch {
        if ($_.FullyQualifiedErrorId -notlike 'NoMatchingEventsFound*') {
            $available = $false
            [Console]::Error.WriteLine("Windows power log unavailable: $($_.Exception.Message)")
        }
    }
}
$transition = if ($events.Count) {
    'near-sleep-or-resume'
} elseif ($available) {
    'no-matching-power-event'
} else {
    'unknown'
}
[Console]::WriteLine("Windows power correlation: $transition, UTC $($from.ToString('o')) to $($to.ToString('o'))")
foreach ($event in ($events | Sort-Object TimeCreated)) {
    [Console]::WriteLine("  $($event.TimeCreated.ToUniversalTime().ToString('o')) $($event.ProviderName) id=$($event.Id)")
}

try {
    $pnp = @(Get-WinEvent -FilterHashtable @{
        LogName = 'Microsoft-Windows-Kernel-PnP/Configuration'
        StartTime = $from.ToLocalTime()
        EndTime = $to.ToLocalTime()
    } -ErrorAction Stop | Where-Object { $_.ToXml() -match 'VID_1209(?:&amp;|&)PID_0001' } |
        Select-Object -First 8)
    foreach ($event in ($pnp | Sort-Object TimeCreated)) {
        [Console]::WriteLine("  STM32 PnP $($event.TimeCreated.ToUniversalTime().ToString('o')) id=$($event.Id)")
    }
} catch {
    if ($_.FullyQualifiedErrorId -notlike 'NoMatchingEventsFound*') {
        [Console]::Error.WriteLine("Windows STM32 PnP log unavailable: $($_.Exception.Message)")
    }
}
