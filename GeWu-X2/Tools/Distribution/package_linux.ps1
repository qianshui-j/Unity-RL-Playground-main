[CmdletBinding()]
param(
    [string]$PlayerDirectory,
    [string]$OutputFile,
    [string]$Distribution = 'Ubuntu-22.04',
    [string]$CertificateThumbprint = '015A714ECFCEF62495AC120068325505A36371D2'
)
$ErrorActionPreference = 'Stop'
. "$PSScriptRoot/signing.ps1"
$certificate = Get-MzeeCertificate -Thumbprint $CertificateThumbprint
$repository = (Resolve-Path "$PSScriptRoot/../../..").Path
if (-not $PlayerDirectory) { $PlayerDirectory = "$repository/build/Linux" }
if (-not $OutputFile) { $OutputFile = "$repository/release/X02ElderCareSimulator-Ubuntu22.04-x86_64-Portable.tar.xz" }
$PlayerDirectory = (Resolve-Path -LiteralPath $PlayerDirectory).Path
$OutputFile = [IO.Path]::GetFullPath($OutputFile)
if (-not $OutputFile.EndsWith('.tar.xz')) { throw 'Portable output must be a .tar.xz file.' }
if ($OutputFile.StartsWith($PlayerDirectory + [IO.Path]::DirectorySeparatorChar,
    [StringComparison]::OrdinalIgnoreCase)) { throw 'Output must be outside the Player directory.' }
foreach ($relative in @(
    'X02ElderCareSimulator', 'UnityPlayer.so',
    'X02ElderCareSimulator_Data/Plugins/libzenohc.so',
    'X02ElderCareSimulator_Data/StreamingAssets/ZenohBridge/bridge_host.py',
    'X02ElderCareSimulator_Data/StreamingAssets/ZenohBridge/linux-x86_64/zenoh-bridge-ros2dds'
)) {
    if (-not (Test-Path -LiteralPath "$PlayerDirectory/$relative" -PathType Leaf)) {
        throw "Required build file missing: $relative"
    }
}
Test-BundledZenoh -PlayerDirectory $PlayerDirectory -Platform Linux -Repository $repository
Copy-Item -LiteralPath "$PSScriptRoot/run-simulator.sh" -Destination "$PlayerDirectory/run-simulator.sh"
Copy-Item -LiteralPath "$PSScriptRoot/README-portable.txt" -Destination "$PlayerDirectory/README-portable.txt"
[IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($OutputFile)) | Out-Null
$archive = "$OutputFile.$([Guid]::NewGuid().ToString('N')).partial"
$linuxPlayer = (& wsl.exe -d $Distribution --exec wslpath -a $PlayerDirectory).Trim()
if ($LASTEXITCODE -ne 0) { throw 'WSL Player path conversion failed.' }
$linuxArchive = (& wsl.exe -d $Distribution --exec wslpath -a $archive).Trim()
if ($LASTEXITCODE -ne 0) { throw 'WSL path conversion failed.' }
& wsl.exe -d $Distribution --exec chmod a+x "$linuxPlayer/run-simulator.sh" `
    "$linuxPlayer/X02ElderCareSimulator" `
    "$linuxPlayer/X02ElderCareSimulator_Data/StreamingAssets/ZenohBridge/linux-x86_64/zenoh-bridge-ros2dds"
if ($LASTEXITCODE -ne 0) { throw 'Could not set Linux executable permissions.' }
try {
    & wsl.exe -d $Distribution --exec tar --create '--use-compress-program=xz -9e -T2' --file $linuxArchive `
        --directory $linuxPlayer --mode=a+rX,u+w --exclude=*_BurstDebugInformation_DoNotShip `
        --exclude=*_BackUpThisFolder_ButDontShipItWithYourGame --exclude=*.pdb --exclude=*_timers.json --exclude=./Logs .
    if ($LASTEXITCODE -ne 0) { throw 'Linux archive creation failed.' }
    & wsl.exe -d $Distribution --exec tar --list --xz --file $linuxArchive | Out-Null
    if ($LASTEXITCODE -ne 0) { throw 'Linux archive validation failed.' }
    Add-Type -AssemblyName System.Security.Cryptography.Pkcs
    $content = [Security.Cryptography.Pkcs.ContentInfo]::new([IO.File]::ReadAllBytes($archive))
    $envelope = [Security.Cryptography.Pkcs.SignedCms]::new($content, $true)
    $signer = [Security.Cryptography.Pkcs.CmsSigner]::new($certificate)
    $signer.DigestAlgorithm = [Security.Cryptography.Oid]::new('2.16.840.1.101.3.4.2.1')
    $signer.IncludeOption = [Security.Cryptography.X509Certificates.X509IncludeOption]::EndCertOnly
    $envelope.ComputeSignature($signer, $true)
    [IO.File]::WriteAllBytes("$archive.p7s", $envelope.Encode())
    $verified = [Security.Cryptography.Pkcs.SignedCms]::new($content, $true)
    $verified.Decode([IO.File]::ReadAllBytes("$archive.p7s"))
    $verified.CheckSignature($true)
    if ($verified.SignerInfos.Count -ne 1 -or
        $verified.SignerInfos[0].Certificate.Thumbprint -ne $CertificateThumbprint) {
        throw 'CMS signer does not match Mzee.'
    }
    $record = [ordered]@{
        artifact = [IO.Path]::GetFileName($OutputFile)
        format = 'Portable tar.xz (xz -9e) with detached CMS signature (.p7s)'
        sha256 = (Get-FileHash -LiteralPath $archive -Algorithm SHA256).Hash
        bytes = (Get-Item -LiteralPath $archive).Length
        signer = $certificate.Subject
        thumbprint = $certificate.Thumbprint
        certificate_sha256 = $certificate.GetCertHashString([Security.Cryptography.HashAlgorithmName]::SHA256)
        signature = 'Verified cryptographically and pinned to local Mzee certificate'
        signed_at = (Get-Date).ToString('o')
        timestamped = $false
    }
    $record | ConvertTo-Json | Set-Content -LiteralPath "$archive.json" -Encoding utf8
    Move-Item -LiteralPath $archive -Destination $OutputFile -Force
    Move-Item -LiteralPath "$archive.p7s" -Destination "$OutputFile.p7s" -Force
    Move-Item -LiteralPath "$archive.json" -Destination "$OutputFile.json" -Force
    $record
}
finally {
    Remove-Item -LiteralPath $archive, "$archive.p7s", "$archive.json" -Force -ErrorAction SilentlyContinue
}
