[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$CacheDirectory,
    [Parameter(Mandatory)][string]$OutputBinary,
    [Parameter(Mandatory)][string]$LibClangDirectory,
    [string]$TargetDirectory
)

$ErrorActionPreference = 'Stop'
$CacheDirectory = [IO.Path]::GetFullPath($CacheDirectory)
$OutputBinary = [IO.Path]::GetFullPath($OutputBinary)
if (-not $TargetDirectory) { $TargetDirectory = Join-Path $CacheDirectory 'target' }
$TargetDirectory = [IO.Path]::GetFullPath($TargetDirectory)
$LibClangDirectory = (Resolve-Path -LiteralPath $LibClangDirectory).Path
if (-not (Test-Path -LiteralPath "$LibClangDirectory/libclang.dll")) {
    throw 'LibClangDirectory must contain the native x64 libclang.dll.'
}
$vswhere = "${env:ProgramFiles(x86)}/Microsoft Visual Studio/Installer/vswhere.exe"
$buildTools = & $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $buildTools) { throw 'Visual Studio x64 C++ Build Tools are required.' }
Import-Module "$buildTools/Common7/Tools/Microsoft.VisualStudio.DevShell.dll"
Enter-VsDevShell -VsInstallPath $buildTools -SkipAutomaticLocation -DevCmdArguments '-arch=amd64 -host_arch=amd64'
$env:PATH = "$buildTools/Common7/IDE/CommonExtensions/Microsoft/CMake/CMake/bin;$env:PATH"
$env:LIBCLANG_PATH = $LibClangDirectory
$version = '1.10.1'
$sourceHash = '2c66aec0ab999d346c17497f2a6e84600478e57a197bb8c1dc5e6dd5bbbe5c03'
$sourceUrl = "https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/archive/refs/tags/$version.tar.gz"
$archive = "$CacheDirectory/zenoh-plugin-ros2dds-$version-source.tar.gz"
$sourceDirectory = "$CacheDirectory/zenoh-plugin-ros2dds-$version"
$qosPatch = "$PSScriptRoot/preserve_writer_qos.patch"
[IO.Directory]::CreateDirectory($CacheDirectory) | Out-Null
[IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($OutputBinary)) | Out-Null
if (-not (Test-Path -LiteralPath $archive)) {
    Invoke-WebRequest -Uri $sourceUrl -OutFile $archive
}
if ((Get-FileHash -LiteralPath $archive -Algorithm SHA256).Hash -ne $sourceHash) {
    throw 'Pinned bridge source SHA256 mismatch.'
}
& tar -xzf $archive -C $CacheDirectory
if ($LASTEXITCODE -ne 0) { throw 'Bridge source extraction failed.' }
# Isolate patch paths even when the build cache is inside another repository.
& git init -q $sourceDirectory
if ($LASTEXITCODE -ne 0) { throw 'Cannot initialize bridge build directory.' }
& git -C $sourceDirectory apply --check $qosPatch
if ($LASTEXITCODE -ne 0) { throw 'QoS patch does not match pinned source.' }
& git -C $sourceDirectory apply $qosPatch
if ($LASTEXITCODE -ne 0) { throw 'QoS patch failed.' }
Push-Location $sourceDirectory
try {
    & cargo build --locked --release --target-dir $TargetDirectory -p zenoh-bridge-ros2dds
    if ($LASTEXITCODE -ne 0) { throw 'Native Windows bridge build failed.' }
    Copy-Item -LiteralPath "$TargetDirectory/release/zenoh-bridge-ros2dds.exe" -Destination $OutputBinary
    & $OutputBinary --version
    if ($LASTEXITCODE -ne 0) { throw 'Native Windows bridge cannot start.' }
    $record = [ordered]@{
        source = $sourceUrl
        source_sha256 = $sourceHash
        patch_sha256 = (Get-FileHash -LiteralPath $qosPatch -Algorithm SHA256).Hash.ToLowerInvariant()
        target = 'x86_64-pc-windows-msvc'
        sha256 = (Get-FileHash -LiteralPath $OutputBinary -Algorithm SHA256).Hash.ToLowerInvariant()
        rustc = (& rustc --version)
        build = 'cargo build --locked --release -p zenoh-bridge-ros2dds'
    }
    $record | ConvertTo-Json | Set-Content -LiteralPath "$OutputBinary.json" -Encoding utf8NoBOM
}
finally { Pop-Location }
