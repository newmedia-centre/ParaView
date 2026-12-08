# ParaView XR Release & Build Guide

This guide covers how clients run and update a packaged ParaView XR release on Windows, how to create/publish a new `.zip` release, and how to build or update from Git.

---

## 1. Quick Start for Clients (ZIP Release)

No Visual Studio, CMake, Qt, or developer tools are needed on the client PC.

1. Download `ParaView-XR-6.2-win64.zip` and extract the entire folder.
2. Install and start your VR runtime (**Meta Quest Link**, **SteamVR**, or **Virtual Desktop**), and confirm it is set as the active OpenXR runtime.
3. Connect the headset.
4. Open **`bin\paraview.exe`** directly (or double-click **`Start-ParaView-XR.bat`** at the folder root, which is recommended if VIVE Hub is installed on your PC).
5. In ParaView, open **View -> XRInterface**, select **OpenXR**, and click **Send to XR**.

> **Updating & Notes**
> - **Updating**: Download the newer `.zip` release and replace the extracted folder.
> - Do not move `paraview.exe` out of `bin\` (create a desktop shortcut instead if desired).
> - If you close the OpenXR session and want to start another one, close and reopen ParaView.
> - See [`Plugins/XRInterface/TESTING.md`](TESTING.md) for the controller/menu verification checklist.

---

## 2. Creating a New Release (Maintainer)

Run from your ParaView repo root (for example `C:\Dev\ParaView`):

- **Build a local portable folder + ZIP** (stages directly from `..\ParaView-build` into `dist\`):
  ```powershell
  .\package-paraview-xr.ps1
  ```
  Outputs:
  - `dist\ParaView-XR-6.2\`
  - `dist\ParaView-XR-6.2-win64.zip`

- **Package and publish straight to GitHub Releases** (requires [GitHub CLI (`gh`)](https://cli.github.com/) authenticated to `origin`):
  ```powershell
  .\package-paraview-xr.ps1 -PublishRelease -Tag v6.2-xr-1
  ```

- **Optional flags**:
  - `-Rebuild`: runs `cmake --build ... --target ALL_BUILD` before packaging.
  - `-BuildDir`, `-QtDir`, `-OutputDir`, `-Version`: override default sibling paths (`..\ParaView-build`, `..\Qt\6.8.3\msvc2022_64`, `.\dist`).

---

## 3. Building & Updating from Git (Windows)

### Prerequisites
- Visual Studio 2022 (Desktop development with C++ / MSVC x64)
- CMake (3.26+) & Git
- Qt `6.8.3` (`msvc2022_64`, for example in `C:\Dev\Qt\6.8.3\msvc2022_64`)
- [vcpkg](https://vcpkg.io/) packages (`x64-windows`):
  ```powershell
  vcpkg install openxr-loader:x64-windows jsoncpp:x64-windows
  ```

### First-Time Clone & Build
```powershell
git clone --recursive -b feature/xr-interactions https://github.com/newmedia-centre/ParaView.git C:\Dev\ParaView
```

Configure and build into sibling `C:\Dev\ParaView-build`:
```powershell
cmake -S C:\Dev\ParaView -B C:\Dev\ParaView-build -G "Visual Studio 17 2022" -A x64 `
  -DPARAVIEW_BUILD_EDITION=CANONICAL `
  -DPARAVIEW_USE_QT=ON `
  -DQt6_DIR=C:\Dev\Qt\6.8.3\msvc2022_64\lib\cmake\Qt6 `
  -DPARAVIEW_PLUGIN_ENABLE_XRInterface=ON `
  -DPARAVIEW_XRInterface_OpenXR_Support=ON `
  -DOpenXR_DIR=<vcpkg-root>\installed\x64-windows\share\openxr-loader `
  -Djsoncpp_DIR=<vcpkg-root>\installed\x64-windows\share\jsoncpp

cmake --build C:\Dev\ParaView-build --config Release --target ALL_BUILD -- /m
```

### Updating an Existing Git Checkout
```powershell
git -C C:\Dev\ParaView pull
git -C C:\Dev\ParaView submodule update --init --recursive
cmake --build C:\Dev\ParaView-build --config Release --target ALL_BUILD -- /m
```

After building, run `.\package-paraview-xr.ps1` to generate `dist\ParaView-XR-6.2-win64.zip`.
