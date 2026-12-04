[CmdletBinding()]
param(
    [string]$PlayerDirectory,
    [string]$OutputFile,
    [string]$Python = 'python',
    [string]$CertificateThumbprint = '015A714ECFCEF62495AC120068325505A36371D2'
)

$ErrorActionPreference = 'Stop'
$repository = (Resolve-Path "$PSScriptRoot/../../..").Path
if (-not $PlayerDirectory) { $PlayerDirectory = "$repository/build/Windows" }
if (-not $OutputFile) { $OutputFile = "$repository/release/X02ElderCareSimulator-Windows-x86_64-Portable.exe" }
$PlayerDirectory = (Resolve-Path -LiteralPath $PlayerDirectory).Path
$OutputFile = [IO.Path]::GetFullPath($OutputFile)
if ([IO.Path]::GetExtension($OutputFile) -ne '.exe') { throw 'Single-file output must be an .exe file.' }
if ($OutputFile.StartsWith($PlayerDirectory + [IO.Path]::DirectorySeparatorChar,
    [StringComparison]::OrdinalIgnoreCase)) { throw 'Output must be outside the Player directory.' }
. "$PSScriptRoot/signing.ps1"
$certificate = Get-MzeeCertificate -Thumbprint $CertificateThumbprint
Test-BundledZenoh -PlayerDirectory $PlayerDirectory -Platform Windows -Repository $repository
if (-not (Test-Path -LiteralPath "$PlayerDirectory/UnityPlayer.dll" -PathType Leaf)) {
    throw 'Required UnityPlayer.dll is missing.'
}

function Set-VerifiedSignature([string]$Path) {
    $signature = Get-AuthenticodeSignature -LiteralPath $Path
    if ($signature.Status -ne 'Valid' -or $signature.SignerCertificate.Thumbprint -ne $CertificateThumbprint) {
        $signature = Set-AuthenticodeSignature -LiteralPath $Path -Certificate $certificate -HashAlgorithm SHA256
    }
    if ($signature.Status -ne 'Valid' -or $signature.SignerCertificate.Thumbprint -ne $CertificateThumbprint) {
        throw "Mzee signature verification failed: $Path"
    }
}

Set-VerifiedSignature "$PlayerDirectory/X02ElderCareSimulator.exe"
Copy-Item -LiteralPath "$PSScriptRoot/run-simulator.cmd", "$PSScriptRoot/README-portable.txt" -Destination $PlayerDirectory
$notices = "$PlayerDirectory/X02ElderCareSimulator_Data/StreamingAssets/ThirdPartyNotices"
[IO.Directory]::CreateDirectory($notices) | Out-Null
Copy-Item -LiteralPath "$PSScriptRoot/SingleFile/NOTICE.txt" -Destination "$notices/PortableLauncher-NOTICE.txt"
Copy-Item -LiteralPath "$PSScriptRoot/SingleFile/LICENSE-Upstream.txt" -Destination "$notices/PortableLauncher-LICENSE.txt"
Copy-Item -LiteralPath "$PSScriptRoot/SingleFile/vendor/lzma/lzma-sdk.txt" -Destination "$notices/LZMA-SDK-LICENSE.txt"
[IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($OutputFile)) | Out-Null
$temporary = Join-Path ([IO.Path]::GetDirectoryName($OutputFile)) ("portable-" + [Guid]::NewGuid().ToString('N') + '.exe')
$checksum = [IO.Path]::ChangeExtension($temporary, '.sha256')
try {
    & $Python "$PSScriptRoot/SingleFile/pack.py" --source $PlayerDirectory `
        --player X02ElderCareSimulator.exe --output $temporary `
        --icon "$PSScriptRoot/SingleFile/assets/GongxunAppIcon.ico"
    if ($LASTEXITCODE -ne 0) { throw "Single-file packaging failed: $LASTEXITCODE" }
    Set-VerifiedSignature $temporary
    $hash = (Get-FileHash -LiteralPath $temporary -Algorithm SHA256).Hash
    $record = [ordered]@{
        artifact = [IO.Path]::GetFileName($OutputFile)
        format = 'Windows single-file portable EXE; embedded solid LZMA payload and managed decoder'
        sha256 = $hash
        bytes = (Get-Item -LiteralPath $temporary).Length
        signer = $certificate.Subject
        thumbprint = $certificate.Thumbprint
        signature = 'Outer launcher and inner Player Authenticode: Valid'
        cache = '%LOCALAPPDATA%\GongxunSimulator\Portable\<payload hash prefix>'
        signed_at = (Get-Date).ToString('o')
        timestamped = $false
    }
    $record | ConvertTo-Json | Set-Content -LiteralPath "$temporary.json" -Encoding utf8
    "$($hash.ToLowerInvariant())  $([IO.Path]::GetFileName($OutputFile))" |
        Set-Content -LiteralPath $checksum -Encoding ascii
    Move-Item -LiteralPath $temporary -Destination $OutputFile -Force
    Move-Item -LiteralPath "$temporary.json" -Destination "$OutputFile.json" -Force
    Move-Item -LiteralPath $checksum -Destination ([IO.Path]::ChangeExtension($OutputFile, '.sha256')) -Force
    $record
}
finally {
    Remove-Item -LiteralPath $temporary, "$temporary.json", $checksum -Force -ErrorAction SilentlyContinue
}
