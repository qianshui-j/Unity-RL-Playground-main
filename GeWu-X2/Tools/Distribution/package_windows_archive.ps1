# Optional directory archive. The default single-file build is package_windows.ps1.
[CmdletBinding()]
param(
    [string]$PlayerDirectory,
    [string]$OutputFile,
    [string]$SevenZip,
    [string]$CertificateThumbprint = '015A714ECFCEF62495AC120068325505A36371D2'
)

$ErrorActionPreference = 'Stop'
$repository = (Resolve-Path "$PSScriptRoot/../../..").Path
if (-not $PlayerDirectory) { $PlayerDirectory = "$repository/build/Windows" }
if (-not $OutputFile) { $OutputFile = "$repository/release/X02ElderCareSimulator-Windows-x86_64-Portable.7z" }
$PlayerDirectory = (Resolve-Path -LiteralPath $PlayerDirectory).Path
$OutputFile = [IO.Path]::GetFullPath($OutputFile)
if ([IO.Path]::GetExtension($OutputFile) -ne '.7z') { throw 'Portable output must be a .7z file.' }
if (-not $SevenZip) {
    $command = Get-Command 7z -ErrorAction SilentlyContinue
    if ($command) { $SevenZip = $command.Source }
    elseif ($env:UNITY_EDITOR) { $SevenZip = Join-Path (Split-Path $env:UNITY_EDITOR) 'Data/Tools/7z.exe' }
}
if (-not $SevenZip -or -not (Test-Path -LiteralPath $SevenZip -PathType Leaf)) {
    throw 'Set UNITY_EDITOR or pass -SevenZip with a 7z.exe path (Unity includes Data/Tools/7z.exe).'
}
$SevenZip = (Resolve-Path -LiteralPath $SevenZip).Path
if ($OutputFile.StartsWith($PlayerDirectory + [IO.Path]::DirectorySeparatorChar,
    [StringComparison]::OrdinalIgnoreCase)) { throw 'Output must be outside the Player directory.' }
$player = Join-Path $PlayerDirectory 'X02ElderCareSimulator.exe'
$required = @(
    $player,
    "$PlayerDirectory/UnityPlayer.dll",
    "$PlayerDirectory/X02ElderCareSimulator_Data/Plugins/x86_64/zenohc.dll",
    "$PlayerDirectory/X02ElderCareSimulator_Data/StreamingAssets/ZenohBridge/cyclonedds-windows.xml",
    "$PlayerDirectory/X02ElderCareSimulator_Data/StreamingAssets/ZenohBridge/windows-x86_64/zenoh-bridge-ros2dds.exe"
)
foreach ($path in $required) {
    if (-not (Test-Path -LiteralPath $path -PathType Leaf)) {
        throw "Required build file missing: $path"
    }
}
. "$PSScriptRoot/signing.ps1"
$certificate = Get-MzeeCertificate -Thumbprint $CertificateThumbprint
Test-BundledZenoh -PlayerDirectory $PlayerDirectory -Platform Windows -Repository $repository

function Set-VerifiedSignature([string]$Path) {
    $signature = Set-AuthenticodeSignature -LiteralPath $Path -Certificate $certificate -HashAlgorithm SHA256
    if ($signature.Status -ne 'Valid' -or $signature.SignerCertificate.Thumbprint -ne $CertificateThumbprint) {
        throw "Mzee signature verification failed for ${Path}: $($signature.StatusMessage)"
    }
}

Set-VerifiedSignature $player
Copy-Item -LiteralPath "$PSScriptRoot/run-simulator.cmd" -Destination "$PlayerDirectory/run-simulator.cmd"
Copy-Item -LiteralPath "$PSScriptRoot/README-portable.txt" -Destination "$PlayerDirectory/README-portable.txt"
[IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($OutputFile)) | Out-Null
$temporaryOutput = "$OutputFile.$([Guid]::NewGuid().ToString('N')).partial"
try {
    $files = foreach ($file in Get-ChildItem -LiteralPath $PlayerDirectory -Recurse -File) {
        $relative = [IO.Path]::GetRelativePath($PlayerDirectory, $file.FullName)
        if ($file.Extension -eq '.pdb' -or $file.Name -like '*_timers.json' -or
            $relative -match '^Logs[\\/]|(^|[\\/])([^\\/]*_BurstDebugInformation_DoNotShip|[^\\/]*_BackUpThisFolder_ButDontShipItWithYourGame)([\\/]|$)') {
            continue
        }
        $relative
    }
    [IO.File]::WriteAllLines("$temporaryOutput.files", [string[]]$files, [Text.UTF8Encoding]::new($false))
    Push-Location -LiteralPath $PlayerDirectory
    try {
        & $SevenZip a -t7z -m0=LZMA2 -mx=9 -md=64m -ms=on -mmt=2 -scsUTF-8 -bso0 -bsp0 `
            $temporaryOutput "@$temporaryOutput.files"
        if ($LASTEXITCODE -ne 0) { throw "7z compression failed: $LASTEXITCODE" }
    }
    finally { Pop-Location }
    & $SevenZip t -bso0 -bsp0 $temporaryOutput
    if ($LASTEXITCODE -ne 0) { throw "7z integrity check failed: $LASTEXITCODE" }
    $signature = Get-AuthenticodeSignature -LiteralPath $player
    $record = [ordered]@{
        artifact = [IO.Path]::GetFileName($OutputFile)
        sha256 = (Get-FileHash -LiteralPath $temporaryOutput -Algorithm SHA256).Hash
        bytes = (Get-Item -LiteralPath $temporaryOutput).Length
        signer = $signature.SignerCertificate.Subject
        thumbprint = $signature.SignerCertificate.Thumbprint
        format = 'Portable 7z (solid LZMA2, level 9, 64 MiB dictionary); extract and run run-simulator.cmd'
        signature = "Player Authenticode: $($signature.Status)"
        signed_at = (Get-Date).ToString('o')
        timestamped = $null -ne $signature.TimeStamperCertificate
    }
    $record | ConvertTo-Json | Set-Content -LiteralPath "$temporaryOutput.json" -Encoding utf8
    Move-Item -LiteralPath $temporaryOutput -Destination $OutputFile -Force
    Move-Item -LiteralPath "$temporaryOutput.json" -Destination "$OutputFile.json" -Force
    $record
}
finally {
    Remove-Item -LiteralPath $temporaryOutput, "$temporaryOutput.json", "$temporaryOutput.files" -Force -ErrorAction SilentlyContinue
}
