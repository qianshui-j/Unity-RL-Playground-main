[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$UnityEditor,
    [string]$LogDirectory
)
$ErrorActionPreference = 'Stop'
$repository = (Resolve-Path "$PSScriptRoot/../../../..").Path
if (-not $LogDirectory) { $LogDirectory = "$repository/.diagnostics/zenoh/windows-lifecycle" }
[IO.Directory]::CreateDirectory($LogDirectory) | Out-Null
$LogDirectory = (Resolve-Path -LiteralPath $LogDirectory).Path
$runtime = "$(Split-Path -Parent $UnityEditor)/Data/MonoBleedingEdge"
$transport = "$repository/unity/Packages/com.x02.robotics.ros2-zenoh-connector/Runtime/Zenoh"
$executable = "$LogDirectory/WindowsBridgeLifecycleProbe.exe"
$framework = "$env:WINDIR/Microsoft.NET/Framework64/v4.0.30319"
& "$runtime/bin/mono.exe" "$runtime/lib/mono/4.5/csc.exe" /nologo /platform:x64 /nostdlib `
    "/reference:$framework/mscorlib.dll" "/reference:$framework/System.dll" `
    "/reference:$framework/System.Core.dll" "/out:$executable" `
    "$transport/ZenohBridgeProcess.cs" "$transport/WindowsBridgeJob.cs" "$PSScriptRoot/WindowsBridgeLifecycleProbe.cs"
if ($LASTEXITCODE -ne 0) { throw 'Lifecycle probe compilation failed.' }

$results = foreach ($exitMode in @('graceful', 'terminated')) {
    $start = [Diagnostics.ProcessStartInfo]::new($executable)
    $start.Arguments = "`"$repository/unity/Assets/StreamingAssets`" --ros-domain 183"
    $start.UseShellExecute = $false
    $start.CreateNoWindow = $true
    $start.RedirectStandardInput = $true
    $start.RedirectStandardOutput = $true
    $start.RedirectStandardError = $true
    # Neither WSL nor Python nor ROS tools can be found through this child's PATH.
    $start.EnvironmentVariables['PATH'] = ''
    $start.EnvironmentVariables.Remove('X02_DDS_CONFIG')
    $owner = [Diagnostics.Process]::Start($start)
    try {
        $ready = $false
        $lines = [Collections.Generic.List[string]]::new()
        $deadline = (Get-Date).AddSeconds(65)
        while (-not $ready) {
            $lineTask = $owner.StandardOutput.ReadLineAsync()
            $remaining = [Math]::Max(1, [int]($deadline - (Get-Date)).TotalMilliseconds)
            if (-not $lineTask.Wait($remaining)) { throw 'Standalone bridge startup timed out.' }
            $line = $lineTask.Result
            if ($null -eq $line) { throw $owner.StandardError.ReadToEnd() }
            $lines.Add($line)
            $ready = $line -eq 'NATIVE_BRIDGE_READY'
        }
        $bridge = @(Get-CimInstance Win32_Process -Filter "ParentProcessId=$($owner.Id)" |
            Where-Object Name -eq 'zenoh-bridge-ros2dds.exe')
        if ($bridge.Count -ne 1) { throw 'Expected one directly owned native Windows bridge.' }
        $bridgeId = $bridge[0].ProcessId
        if ($exitMode -eq 'graceful') {
            $owner.StandardInput.WriteLine()
        }
        else { $owner.Kill() }
        if (-not $owner.WaitForExit(10000)) { throw 'Owner failed to exit.' }
        if ($exitMode -eq 'graceful' -and $owner.ExitCode -ne 0) {
            throw $owner.StandardError.ReadToEnd()
        }
        $deadline = (Get-Date).AddSeconds(5)
        while (Get-Process -Id $bridgeId -ErrorAction SilentlyContinue) {
            if ((Get-Date) -gt $deadline) { throw "Orphaned native bridge $bridgeId." }
            Start-Sleep -Milliseconds 100
        }
        if (Get-NetTCPConnection -LocalPort 17449 -State Listen -ErrorAction SilentlyContinue) {
            throw 'Bridge port remains occupied after owner exit.'
        }
        [PSCustomObject]@{
            exit_mode = $exitMode
            path = ''
            parent_pid = $owner.Id
            native_bridge_pid = $bridgeId
            native_bridge = $bridge[0].ExecutablePath
            startup_checks = $lines.ToArray()
            bridge_reaped = $true
        }
    }
    finally {
        if (-not $owner.HasExited) { $owner.Kill(); $owner.WaitForExit() }
        $owner.Dispose()
    }
}
$results | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath "$LogDirectory/lifecycle.json" -Encoding utf8
$results | Format-List
