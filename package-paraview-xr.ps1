[CmdletBinding()]
param(
  [string]$BuildDir,
  [string]$QtDir,
  [string]$OutputDir,
  [string]$CMakeExe,
  [string]$Version,
  [string]$PackageName,
  [ValidateSet('Release', 'RelWithDebInfo')]
  [string]$Configuration = 'Release',
  [switch]$Rebuild,
  [switch]$PublishRelease,
  [string]$Tag
)

$ErrorActionPreference = 'Stop'

if (-not $BuildDir) {
  $BuildDir = Join-Path $PSScriptRoot '..\ParaView-build'
}
if (-not $QtDir) {
  $QtDir = Join-Path $PSScriptRoot '..\Qt\6.8.3\msvc2022_64'
}
if (-not $OutputDir) {
  $OutputDir = Join-Path $PSScriptRoot 'dist'
}

$BuildDir = [IO.Path]::GetFullPath($BuildDir)
$QtDir = [IO.Path]::GetFullPath($QtDir)
$OutputDir = [IO.Path]::GetFullPath($OutputDir)

if (-not (Test-Path $BuildDir)) {
  throw "Build directory was not found: '$BuildDir'."
}

if (-not $Version) {
  $VersionCandidates = Get-ChildItem (Join-Path $BuildDir 'bin') -Directory -ErrorAction SilentlyContinue |
    Where-Object { $_.Name -match '^paraview-(\d+\.\d+.*)$' } |
    Where-Object {
      $ver = $Matches[1]
      (Test-Path (Join-Path $_.FullName "plugins\XRInterface\$Configuration\XRInterface.dll")) -or
      (Test-Path (Join-Path $_.FullName 'plugins\paraview.plugins.xml'))
    } |
    Sort-Object {
      if ($_.Name -match '^paraview-(\d+(?:\.\d+)+)') {
        [version]$Matches[1]
      } else {
        [version]'0.0'
      }
    } -Descending

  $SelectedVersionDir = $VersionCandidates | Select-Object -First 1
  if (-not $SelectedVersionDir -or $SelectedVersionDir.Name -notmatch '^paraview-(.+)$') {
    throw "Could not auto-detect a ParaView version under '$BuildDir\bin'. Pass -Version explicitly."
  }
  $Version = $Matches[1]
}

if (-not $PackageName) {
  $PackageName = "ParaView-XR-$Version"
}

function Invoke-Native {
  param(
    [Parameter(Mandatory)]
    [string]$Executable,
    [Parameter(Mandatory)]
    [string[]]$Arguments,
    [Parameter(Mandatory)]
    [string]$Description,
    [string]$WorkingDirectory
  )

  $QuotedArguments = $Arguments | ForEach-Object {
    if ($_ -match '[\s"]') {
      '"' + ($_ -replace '"', '\"') + '"'
    } else {
      $_
    }
  }
  $StartParams = @{
    FilePath     = $Executable
    ArgumentList = $QuotedArguments
    Wait         = $true
    PassThru     = $true
    NoNewWindow  = $true
  }
  if ($WorkingDirectory) {
    $StartParams.WorkingDirectory = $WorkingDirectory
  }
  $Process = Start-Process @StartParams
  if ($Process.ExitCode -ne 0) {
    throw "$Description failed with exit code $($Process.ExitCode)."
  }
}

if ($Rebuild) {
  if (-not $CMakeExe) {
    $CMakeCommand = Get-Command cmake.exe -ErrorAction SilentlyContinue
    if ($CMakeCommand) {
      $CMakeExe = $CMakeCommand.Source
    } else {
      $CMakeExe = Join-Path ${env:ProgramFiles(x86)} `
        'Microsoft Visual Studio\2022\BuildTools\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe'
    }
  }
  if (-not (Test-Path $CMakeExe)) {
    throw "cmake.exe was not found at '$CMakeExe'."
  }
  Invoke-Native `
    -Executable $CMakeExe `
    -Arguments @('--build', $BuildDir, '--config', $Configuration, '--target', 'ALL_BUILD', '--', '/m') `
    -Description 'ParaView build'
}

if ($PublishRelease) {
  if (-not $Tag) {
    throw 'Pass -Tag (for example -Tag v6.2-xr-1) when using -PublishRelease.'
  }
  $GhCommand = Get-Command gh.exe -ErrorAction SilentlyContinue
  if (-not $GhCommand) {
    throw "GitHub CLI 'gh.exe' was not found on PATH."
  }
}

$BuildBinDir = Join-Path $BuildDir "bin\$Configuration"
$ParaViewExe = Join-Path $BuildBinDir 'paraview.exe'
$PluginBaseDir = Join-Path $BuildDir "bin\paraview-$Version\plugins\XRInterface"
$PluginBuildDir = Join-Path $PluginBaseDir $Configuration
$PluginDll = Join-Path $PluginBuildDir 'XRInterface.dll'
$PluginManifestSource = Join-Path $BuildDir "bin\paraview-$Version\plugins\paraview.plugins.xml"
$Windeployqt = Join-Path $QtDir 'bin\windeployqt.exe'

if (-not (Test-Path $ParaViewExe)) {
  throw "paraview.exe was not found at '$ParaViewExe'."
}
if (-not (Test-Path $PluginDll)) {
  throw "XRInterface.dll was not found at '$PluginDll'."
}
if (-not (Test-Path $PluginManifestSource)) {
  throw "paraview.plugins.xml was not found at '$PluginManifestSource'."
}
if (-not (Test-Path $Windeployqt)) {
  throw "windeployqt.exe was not found at '$Windeployqt'."
}

$StageDir = Join-Path $OutputDir $PackageName
$BinDir = Join-Path $StageDir 'bin'
$PluginStageBase = Join-Path $BinDir "paraview-$Version\plugins"
$PluginStageDir = Join-Path $PluginStageBase 'XRInterface'
$PluginManifestDestination = Join-Path $PluginStageBase 'paraview.plugins.xml'

if (Test-Path $StageDir) {
  Remove-Item $StageDir -Recurse -Force
}
New-Item $BinDir -ItemType Directory -Force | Out-Null
New-Item $PluginStageDir -ItemType Directory -Force | Out-Null

# Copy ParaView executable and versioned runtime DLLs (exclude stale versions and testing helpers).
Copy-Item $ParaViewExe $BinDir -Force
Get-ChildItem $BuildBinDir -Filter "*-pv$Version.dll" -File |
  Where-Object { $_.Name -notlike '*_testing-*' } |
  ForEach-Object { Copy-Item $_.FullName $BinDir -Force }

foreach ($RequiredDll in @('openxr_loader.dll', 'jsoncpp.dll')) {
  $DllPath = Join-Path $BuildBinDir $RequiredDll
  if (-not (Test-Path $DllPath)) {
    throw "Required runtime DLL was not found at '$DllPath'."
  }
  Copy-Item $DllPath $BinDir -Force
}

$OptionalViskoresMpi = Join-Path $BuildBinDir 'viskoresdiympi_nompi.dll'
if (Test-Path $OptionalViskoresMpi) {
  Copy-Item $OptionalViskoresMpi $BinDir -Force
}

# Stage XRInterface plugin and OpenXR/OpenVR action manifests into the installed plugin layout.
Copy-Item $PluginDll $PluginStageDir -Force
$ManifestFiles = Get-ChildItem $PluginBaseDir -Filter 'pv_*.json' -File -ErrorAction SilentlyContinue
if (-not $ManifestFiles) {
  $ManifestFiles = Get-ChildItem $PluginBuildDir -Filter 'pv_*.json' -File -ErrorAction SilentlyContinue
}
if (-not $ManifestFiles) {
  throw "No OpenXR/OpenVR action manifest JSON files were found under '$PluginBaseDir'."
}
foreach ($ManifestFile in $ManifestFiles) {
  Copy-Item $ManifestFile.FullName $PluginStageDir -Force
}

# Configure plugin auto-load so clients open straight into XR without manually enabling XRInterface.
Copy-Item $PluginManifestSource $PluginManifestDestination -Force
[xml]$PluginManifest = Get-Content $PluginManifestDestination
$XrPlugin = $PluginManifest.Plugins.Plugin | Where-Object { $_.name -eq 'XRInterface' }
if (-not $XrPlugin) {
  throw "XRInterface entry is missing from '$PluginManifestSource'."
}
$XrPlugin.auto_load = '1'
$PluginManifest.Save($PluginManifestDestination)

$Utf8NoBom = [System.Text.UTF8Encoding]::new($false)
[System.IO.File]::WriteAllText(
  (Join-Path $BinDir 'paraview.conf'),
  "paraview-$Version/plugins/paraview.plugins.xml`n",
  $Utf8NoBom
)
[System.IO.File]::WriteAllText(
  (Join-Path $BinDir 'qt.conf'),
  "[Paths]`nPlugins = .`n",
  $Utf8NoBom
)

# Copy optional controller 3D models and proj data used by VTK/OpenXR.
$ControllerModelsSource = Join-Path $BuildDir 'bin\OpenXRControllerModels-0.1'
if (Test-Path $ControllerModelsSource) {
  Copy-Item $ControllerModelsSource (Join-Path $BinDir 'OpenXRControllerModels-0.1') -Recurse -Force
}

$ShareVtkSource = Join-Path $BuildDir "share\vtk-pv$Version"
if (Test-Path $ShareVtkSource) {
  $ShareStageDir = Join-Path $StageDir 'share'
  New-Item $ShareStageDir -ItemType Directory -Force | Out-Null
  Copy-Item $ShareVtkSource (Join-Path $ShareStageDir "vtk-pv$Version") -Recurse -Force
}

# Deploy Qt runtime DLLs and Qt plugins next to paraview.exe.
Invoke-Native `
  -Executable $Windeployqt `
  -Arguments @(
    '--release',
    '--no-translations',
    '--include-soft-plugins',
    '--core5compat',
    '--qthelp',
    '--opengl',
    '--openglwidgets',
    '--printsupport',
    '--sql',
    '--xml',
    '--dir',
    $BinDir,
    (Join-Path $BinDir 'paraview.exe')
  ) `
  -Description 'Qt runtime deployment'

$QtSvgSource = Join-Path $QtDir 'bin\Qt6Svg.dll'
if ((Test-Path $QtSvgSource) -and -not (Test-Path (Join-Path $BinDir 'Qt6Svg.dll'))) {
  Copy-Item $QtSvgSource $BinDir -Force
}

Remove-Item (Join-Path $BinDir 'sqldrivers\qsqlmimer.dll') -Force -ErrorAction SilentlyContinue
Remove-Item (Join-Path $BinDir 'sqldrivers\qsqlpsql.dll') -Force -ErrorAction SilentlyContinue

# Bundle MSVC 2022 x64 CRT runtime DLLs (search both x86 and 64-bit Visual Studio roots).
$VcRuntimeDirs = foreach ($VsRoot in @(
  (Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\2022'),
  (Join-Path $env:ProgramFiles 'Microsoft Visual Studio\2022')
)) {
  if (-not (Test-Path $VsRoot)) {
    continue
  }
  Get-ChildItem $VsRoot -Directory -ErrorAction SilentlyContinue | ForEach-Object {
    $RedistRoot = Join-Path $_.FullName 'VC\Redist\MSVC'
    if (Test-Path $RedistRoot) {
      Get-ChildItem $RedistRoot -Directory -ErrorAction SilentlyContinue |
        Where-Object { $_.Name -match '^\d+(\.\d+)+$' } |
        ForEach-Object {
          $Candidate = Join-Path $_.FullName 'x64\Microsoft.VC143.CRT'
          if (Test-Path $Candidate) {
            [pscustomobject]@{
              Version = [version]$_.Name
              Path    = $Candidate
            }
          }
        }
    }
  }
}

$VcRuntimeDir = $VcRuntimeDirs |
  Sort-Object Version -Descending |
  Select-Object -First 1 -ExpandProperty Path

if (-not $VcRuntimeDir) {
  throw 'The Visual C++ 2022 x64 redistributable DLL directory (Microsoft.VC143.CRT) was not found.'
}
Copy-Item (Join-Path $VcRuntimeDir '*.dll') $BinDir -Force

# Write portable client launcher and README at package root.
$ClientLauncher = @'
@echo off
setlocal

set "APP_DIR=%~dp0"

rem VIVE Hub installs implicit layers that also load into Meta applications.
rem Keep these disabled only for this ParaView process and its children.
set "DISABLE_XR_APILAYER_VIVE_HAND_TRACKING_1=1"
set "DISABLE_XR_APILAYER_VIVE_FACIAL_TRACKING_1=1"
set "DISABLE_XR_APILAYER_VIVE_MR_1=1"
set "DISABLE_XR_APILAYER_VIVE_XRTRACKER_1=1"

start "ParaView XR" "%APP_DIR%bin\paraview.exe" %*
'@
[System.IO.File]::WriteAllText((Join-Path $StageDir 'Start-ParaView-XR.bat'), $ClientLauncher, $Utf8NoBom)

$ClientReadme = @'
ParaView XR (Windows Portable Release)
======================================

1. Extract this entire folder anywhere on your PC (do not run from inside the ZIP).
2. Install and start your VR runtime: Meta Quest Link, SteamVR, or Virtual Desktop.
3. Make sure that runtime is set as your active OpenXR runtime.
4. Connect your headset, then open bin\paraview.exe directly
   (or double-click Start-ParaView-XR.bat, which also disables conflicting VIVE Hub layers).
5. In ParaView: View -> XRInterface, select OpenXR, and click Send to XR.

Updating:
- Download the newer .zip release and replace this extracted folder.

Troubleshooting:
- Do not move paraview.exe out of bin\ (create a desktop shortcut instead if you want).
- To start another XR session after closing the headset view, close and reopen ParaView.
'@
[System.IO.File]::WriteAllText((Join-Path $StageDir 'README.txt'), $ClientReadme, $Utf8NoBom)

$RequiredFiles = @(
  'Start-ParaView-XR.bat',
  'README.txt',
  'bin\paraview.exe',
  'bin\paraview.conf',
  'bin\qt.conf',
  'bin\openxr_loader.dll',
  'bin\jsoncpp.dll',
  "bin\vtkRenderingOpenXR-pv$Version.dll",
  'bin\Qt6Core.dll',
  'bin\Qt6Widgets.dll',
  'bin\platforms\qwindows.dll',
  'bin\vcruntime140.dll',
  "bin\paraview-$Version\plugins\paraview.plugins.xml",
  "bin\paraview-$Version\plugins\XRInterface\XRInterface.dll",
  "bin\paraview-$Version\plugins\XRInterface\pv_openxr_actions.json"
)

$MissingFiles = $RequiredFiles | Where-Object { -not (Test-Path (Join-Path $StageDir $_)) }
if ($MissingFiles) {
  throw "Portable package is missing required files:`n$($MissingFiles -join "`n")"
}

New-Item $OutputDir -ItemType Directory -Force | Out-Null
$ZipPath = Join-Path $OutputDir "$PackageName-win64.zip"
if (Test-Path $ZipPath) {
  Remove-Item $ZipPath -Force
}

Add-Type -AssemblyName System.IO.Compression.FileSystem
[System.IO.Compression.ZipFile]::CreateFromDirectory(
  $StageDir,
  $ZipPath,
  [System.IO.Compression.CompressionLevel]::Optimal,
  $true
)

$ZipSizeMB = [math]::Round((Get-Item $ZipPath).Length / 1MB, 1)

if ($PublishRelease) {
  $ReleaseNotes = @"
Portable Windows OpenXR release built from ParaView $Version (`feature/xr-interactions`).

### Client Quick Start
1. Download ``$PackageName-win64.zip`` and extract the full folder.
2. Start **Meta Quest Link**, **SteamVR**, or **Virtual Desktop** and ensure it is set as your active OpenXR runtime.
3. Connect the headset and open **bin\paraview.exe** directly (or **Start-ParaView-XR.bat** if VIVE Hub is installed).
4. Open **View -> XRInterface**, select **OpenXR**, and click **Send to XR**.

### Updating
Download the newer ``.zip`` release and replace your extracted folder.
"@
  Invoke-Native `
    -Executable $GhCommand.Source `
    -Arguments @(
      'release',
      'create',
      $Tag,
      $ZipPath,
      '--title',
      "ParaView XR $Version ($Tag)",
      '--notes',
      $ReleaseNotes
    ) `
    -Description "Publish GitHub Release '$Tag'" `
    -WorkingDirectory $PSScriptRoot
}

Write-Host ''
Write-Host "Portable folder: $StageDir"
Write-Host "Client ZIP:      $ZipPath ($ZipSizeMB MB)"
if (-not $PublishRelease) {
  Write-Host "Publish command: .\package-paraview-xr.ps1 -PublishRelease -Tag v$Version-xr-1"
}
