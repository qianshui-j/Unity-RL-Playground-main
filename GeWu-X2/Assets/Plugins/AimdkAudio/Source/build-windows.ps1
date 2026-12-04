param([string]$Compiler = "g++", [string]$SapiLibrary = "")
$ErrorActionPreference = "Stop"
$sourceFile = Join-Path $PSScriptRoot "WindowsSpeech.cpp"
$outputDirectory = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot "../Windows/x86_64"))
New-Item -ItemType Directory -Force -Path $outputDirectory | Out-Null
$outputFile = Join-Path $outputDirectory "x02_unity_speech.dll"
if ($SapiLibrary -eq "") {
    $sdkRoot = "C:/Program Files (x86)/Windows Kits/10/Lib"
    foreach ($sdkVersion in (Get-ChildItem -LiteralPath $sdkRoot -Directory | Sort-Object Name -Descending)) {
        $candidate = Join-Path $sdkVersion.FullName "um/x64/sapi.lib"
        if (Test-Path -LiteralPath $candidate) { $SapiLibrary = $candidate; break }
    }
}
if ($SapiLibrary -eq "" -or !(Test-Path -LiteralPath $SapiLibrary)) {
    throw "Windows SDK x64 sapi.lib is required; pass -SapiLibrary explicitly if needed."
}
& $Compiler -std=c++17 -O2 -shared -static-libgcc -static-libstdc++ `
    $sourceFile -o $outputFile $SapiLibrary -lole32 -luuid "-Wl,--no-undefined"
if ($LASTEXITCODE -ne 0) { throw "Windows speech plugin compilation failed." }
Write-Output $outputFile
