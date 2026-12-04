[CmdletBinding()]
param([Parameter(Mandatory)][string]$PlayerDirectory)

$ErrorActionPreference = 'Stop'
. "$PSScriptRoot/../signing.ps1"
$PlayerDirectory = (Resolve-Path -LiteralPath $PlayerDirectory).Path
$fixture = Join-Path ([IO.Path]::GetTempPath()) ("x02-connector-test-" + [Guid]::NewGuid().ToString('N'))
$managed = Join-Path $fixture 'X02ElderCareSimulator_Data/Managed'
[IO.Directory]::CreateDirectory($managed) | Out-Null
$names = @(
    'X02.Robotics.ROS2ZenohConnector',
    'X02.Robotics.ROS2ZenohConnector.MessageGeneration',
    'X02.Robotics.ROS2ZenohConnector.Messages'
)

function Assert-Rejected([string]$Expected) {
    try { Test-BundledConnector -PlayerDirectory $fixture }
    catch {
        if (-not $_.Exception.Message.Contains($Expected)) { throw }
        return
    }
    throw "Invalid package was accepted: $Expected"
}

try {
    foreach ($name in $names) {
        Copy-Item -LiteralPath "$PlayerDirectory/X02ElderCareSimulator_Data/Managed/$name.dll" -Destination $managed
    }
    Test-BundledConnector -PlayerDirectory $fixture
    foreach ($name in $names) {
        Move-Item -LiteralPath "$managed/$name.dll" -Destination "$managed/$name.saved"
        Assert-Rejected "$name.dll"
        Move-Item -LiteralPath "$managed/$name.saved" -Destination "$managed/$name.dll"
    }
    $legacy = Join-Path $managed 'Unity.Robotics.ROSTCPConnector.dll'
    [IO.File]::WriteAllBytes($legacy, [byte[]]@())
    Assert-Rejected 'obsolete Connector assemblies'
    foreach ($name in $names) {
        Move-Item -LiteralPath "$managed/$name.dll" -Destination "$managed/$name.saved"
    }
    Assert-Rejected 'obsolete Connector assemblies'
    Remove-Item -LiteralPath $legacy
    foreach ($name in $names) {
        Move-Item -LiteralPath "$managed/$name.saved" -Destination "$managed/$name.dll"
    }
    Copy-Item -LiteralPath "$managed/$($names[1]).dll" -Destination "$managed/$($names[0]).dll" -Force
    Assert-Rejected 'identity does not match'
    'PASS Connector packaging: valid, three missing assemblies, mixed/legacy-only builds and wrong identity.'
}
finally {
    $resolved = (Resolve-Path -LiteralPath $fixture).Path
    $temporaryRoot = [IO.Path]::GetFullPath([IO.Path]::GetTempPath()).TrimEnd('\') + '\'
    if (-not $resolved.StartsWith($temporaryRoot, [StringComparison]::OrdinalIgnoreCase) -or
        [IO.Path]::GetFileName($resolved) -notlike 'x02-connector-test-*') {
        throw "Refusing to remove unexpected test directory: $resolved"
    }
    Remove-Item -LiteralPath $resolved -Recurse -Force
}
