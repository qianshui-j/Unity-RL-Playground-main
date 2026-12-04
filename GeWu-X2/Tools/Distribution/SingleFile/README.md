# Windows single-file portable launcher

`../package_windows.ps1` builds and signs one distributable EXE containing the
complete Windows Unity Player, a solid LZMA payload, a managed decoder, the
SHA-256 file manifest, and a responsive preparation window.

The implementation is adapted from Unity-Agent-Playground's `tools/unity-packager`.
See `NOTICE.txt`, `LICENSE-Upstream.txt`, and `vendor/lzma/` for provenance/licenses.
The outer EXE uses the same Gongxun icon and blue visual palette as the application.

Build requirements: Python 3.10+, Windows .NET Framework x64 `csc.exe`, and the
existing Mzee signing certificate. End users need Windows x64 with .NET Framework
4.5+; they do not need Python, Unity Editor, 7-Zip, WSL, or an installer.

```powershell
./unity/Tools/Distribution/package_windows.ps1 -Python 'D:/miniconda3/python.exe'
python -m unittest discover -s unity/Tools/Distribution/SingleFile/tests -v
```

Copy only `X02ElderCareSimulator-Windows-x86_64-Portable.exe` to distribute it.
Its `.sha256` and `.exe.json` are optional verification records, not dependencies.
Both the embedded Player and final outer EXE are signed; hashes are computed
after final signing.

On first launch, files are prepared in
`%LOCALAPPDATA%\GongxunSimulator\Portable\<payload hash prefix>`.
Later launches validate and reuse that version's cache. A damaged cache is
replaced under an extraction mutex; the previous directory is retained with an
`old-` prefix. Different payloads use separate directories. The launcher does
not install services, shortcuts, or system components.

`X02_PORTABLE_CACHE` overrides the cache parent for tests or controlled deployments.
The reference tool's `UNITY_PORTABLE_CACHE` variable is accepted as a fallback.
`--portable-extract-only` prepares and verifies the cache without opening Unity.
Normal launches forward arguments and add missing simulation/window defaults.
Logs default to `Logs/Player.log` inside the extracted version; `-logFile` overrides it.
Closing the preparation window cancels preparation and removes incomplete staging.

This is single-file **distribution**: Unity still executes from automatically
prepared files. The cache can be removed while the application is closed.
Optional directory archives remain available through `../package_windows_archive.ps1`.
