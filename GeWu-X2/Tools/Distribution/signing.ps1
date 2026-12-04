function Get-MzeeCertificate {
    [CmdletBinding()]
    param([string]$Thumbprint = '015A714ECFCEF62495AC120068325505A36371D2')
    $certificate = Get-Item -LiteralPath "Cert:/CurrentUser/My/$Thumbprint" -ErrorAction Stop
    if ($certificate.Subject -ne 'CN=Mzee' -or -not $certificate.HasPrivateKey -or
        $certificate.NotBefore -gt (Get-Date) -or $certificate.NotAfter -lt (Get-Date)) {
        throw 'The selected certificate must be the valid local Mzee code-signing identity.'
    }
    if ('1.3.6.1.5.5.7.3.3' -notin $certificate.EnhancedKeyUsageList.ObjectId) {
        throw 'The Mzee certificate does not permit code signing.'
    }
    return $certificate
}

function Test-BundledConnector {
    [CmdletBinding()]
    param([Parameter(Mandatory)][string]$PlayerDirectory)

    $managed = Join-Path $PlayerDirectory 'X02ElderCareSimulator_Data/Managed'
    $legacy = Get-ChildItem -LiteralPath $managed -Filter 'Unity.Robotics.ROSTCPConnector*.dll' -ErrorAction Stop
    if ($legacy) {
        throw "Build contains obsolete Connector assemblies: $($legacy.Name -join ', ')"
    }
    foreach ($name in @(
        'X02.Robotics.ROS2ZenohConnector',
        'X02.Robotics.ROS2ZenohConnector.MessageGeneration',
        'X02.Robotics.ROS2ZenohConnector.Messages'
    )) {
        $path = Join-Path $managed "$name.dll"
        if (-not (Test-Path -LiteralPath $path -PathType Leaf)) {
            throw "Required Connector assembly missing: $name.dll"
        }
        if ([Reflection.AssemblyName]::GetAssemblyName($path).Name -ne $name) {
            throw "Connector assembly identity does not match its filename: $name.dll"
        }
    }
}

function Test-BundledZenoh {
    [CmdletBinding()]
    param(
        [string]$PlayerDirectory,
        [ValidateSet('Windows', 'Linux')][string]$Platform,
        [string]$Repository
    )
    Test-BundledConnector -PlayerDirectory $PlayerDirectory
    $manifest = Get-Content -LiteralPath "$Repository/unity/Assets/Plugins/Zenoh/dependencies.json" -Raw |
        ConvertFrom-Json
    foreach ($artifact in $manifest.artifacts) {
        if ($artifact.path.StartsWith('Assets/StreamingAssets/')) {
            $relative = $artifact.path.Substring('Assets/'.Length)
        }
        elseif ($artifact.path.StartsWith("Assets/Plugins/Zenoh/$Platform/")) {
            $name = [IO.Path]::GetFileName($artifact.path)
            $relative = if ($Platform -eq 'Windows') { "Plugins/x86_64/$name" } else { "Plugins/$name" }
        }
        else { continue }
        $bundled = "$PlayerDirectory/X02ElderCareSimulator_Data/$relative"
        if ((Get-FileHash -LiteralPath $bundled -Algorithm SHA256).Hash -ne $artifact.sha256) {
            throw "Build contains an outdated Zenoh dependency: $bundled"
        }
    }
    foreach ($name in @('bridge_host.py', 'cyclonedds.xml', 'cyclonedds-windows.xml', 'dependencies.json')) {
        $source = "$Repository/unity/Assets/StreamingAssets/ZenohBridge/$name"
        $bundled = "$PlayerDirectory/X02ElderCareSimulator_Data/StreamingAssets/ZenohBridge/$name"
        if ((Get-FileHash -LiteralPath $bundled -Algorithm SHA256).Hash -ne
            (Get-FileHash -LiteralPath $source -Algorithm SHA256).Hash) {
            throw "Build contains outdated bridge configuration: $bundled"
        }
    }
}
