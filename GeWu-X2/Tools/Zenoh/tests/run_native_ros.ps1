[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$UnityEditor,
    [string]$Distribution = 'Ubuntu-22.04',
    [string]$LogDirectory
)
$ErrorActionPreference = 'Stop'
$repository = (Resolve-Path "$PSScriptRoot/../../../..").Path
if (-not $LogDirectory) { $LogDirectory = "$repository/.diagnostics/zenoh" }
[IO.Directory]::CreateDirectory($LogDirectory) | Out-Null
$LogDirectory = (Resolve-Path -LiteralPath $LogDirectory).Path
$editorDirectory = Split-Path -Parent $UnityEditor
$runtime = "$editorDirectory/Data/MonoBleedingEdge"
$transport = "$repository/unity/Packages/com.x02.robotics.ros2-zenoh-connector/Runtime/Zenoh"
$executable = "$LogDirectory/NativeRosProbe.exe"
$framework = "$env:WINDIR/Microsoft.NET/Framework64/v4.0.30319"
& "$runtime/bin/mono.exe" "$runtime/lib/mono/4.5/csc.exe" /nologo /platform:x64 /nostdlib `
    "/reference:$framework/mscorlib.dll" "/reference:$framework/System.dll" `
    "/reference:$framework/System.Core.dll" "/out:$executable" `
    "$transport/ZenohNative.cs" "$transport/ZenohSession.cs" "$transport/ZenohRosDiscovery.cs" `
    "$transport/ZenohBridgeProcess.cs" "$transport/WindowsBridgeJob.cs" "$PSScriptRoot/NativeRosProbe.cs"
if ($LASTEXITCODE -ne 0) { throw 'Native probe compilation failed.' }
Copy-Item -LiteralPath "$repository/unity/Assets/Plugins/Zenoh/Windows/x86_64/zenohc.dll" -Destination $LogDirectory
$probe = Start-Process -FilePath $executable -ArgumentList @(
    "`"$repository/unity/Assets/StreamingAssets`"", '--ros-domain', '182'
) -WindowStyle Hidden -RedirectStandardOutput "$LogDirectory/native-ros.log" `
    -RedirectStandardError "$LogDirectory/native-ros-error.log" -PassThru
try {
    $deadline = (Get-Date).AddSeconds(65)
    while (-not (Select-String -LiteralPath "$LogDirectory/native-ros.log" -SimpleMatch 'PROBE_READY' -Quiet)) {
        if ($probe.HasExited -or (Get-Date) -gt $deadline) {
            throw "Probe did not become ready: $(Get-Content "$LogDirectory/native-ros-error.log" -Raw)"
        }
        Start-Sleep -Milliseconds 200
    }
    # Subscribe only after the native publisher has sent its one latched sample.
    $rosProbe = (& wsl.exe -d $Distribution --exec wslpath -a "$PSScriptRoot/ros_probe.py").Trim()
    if ($LASTEXITCODE -ne 0 -or $rosProbe.Contains("'")) { throw 'Cannot map ROS probe path into WSL.' }
    & wsl.exe -d $Distribution --exec bash -lc "source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=182 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; python3 '$rosProbe' --windows-bridge" |
        Tee-Object -FilePath "$LogDirectory/ros-probe.log"
    if ($LASTEXITCODE -ne 0) { throw "ROS probe failed. $(Get-Content "$LogDirectory/native-ros-error.log" -Raw)" }
    if (-not $probe.WaitForExit(15000)) { throw 'Native probe did not exit.' }
    $probe.Refresh()
    if ($probe.ExitCode -ne 0) { throw "Native probe failed: $(Get-Content "$LogDirectory/native-ros-error.log" -Raw)" }
    Get-Content "$LogDirectory/native-ros.log"
    $listener = Get-NetTCPConnection -LocalPort 17448 -State Listen -ErrorAction SilentlyContinue
    if ($listener) { throw 'Owned bridge still listens after probe exit.' }
    'PASS bridge process exited with its C# owner.'
}
finally {
    if (-not $probe.HasExited) { $probe.Kill(); $probe.WaitForExit() }
    $probe.Dispose()
}
