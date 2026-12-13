# Mars Surface

Mars Surface is a 3D rover simulator built with C++20 and Vulkan. Drive a
six-wheeled rover across Martian terrain, set waypoints for the autopilot,
switch between onboard cameras, and operate the robotic arm.

Controls (PDF) — [English](docs/en/controls.pdf) · [Polish](docs/pl/sterowanie.pdf)

## Download and run

Open [GitHub Releases](https://github.com/ArturKhrabryi/rover-interface/releases)
and download the archive for your platform. Extract the whole directory into a
writable location. Keep the executable, configuration, fonts and assets together.
Both builds require a Vulkan-capable GPU and driver.

- **Windows x64** — extract the `windows-x64.zip` archive and run `mars.exe`.
  Install the [Microsoft Visual C++ x64 runtime](https://aka.ms/vs/17/release/vc_redist.x64.exe)
  if it is missing.
- **Ubuntu 24.04 or Linux Mint 22 x64** — extract the `linux-x64.tar.gz` archive.
  Install the runtime libraries and start the simulator from the extracted directory.

```bash
sudo apt update
sudo apt install libvulkan1 libglfw3 libfreetype6 libx11-6 libxrandr2
./mars
```

To verify a download, compare its SHA-256 hash with the matching line in
`SHA256SUMS`. Use `Get-FileHash` in PowerShell or `sha256sum` on Linux.

## Build and run

Run the commands from the repository root. Both platforms require CMake 3.24
or newer, a C++20 compiler, Vulkan development files, `glslangValidator` for
shader compilation, and FreeType. CMake downloads GLFW and GLM if it cannot
find them locally. To run the simulator, you need a Vulkan-capable graphics
device and driver.

### Linux (Ubuntu 24.04 or Linux Mint 22)

```bash
sudo apt update
sudo apt install build-essential cmake libvulkan-dev glslang-tools \
    libfreetype-dev libglfw3-dev libglm-dev libx11-dev libxrandr-dev

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
./build/mars
```

### Windows (x64)

Install Visual Studio 2022 with **Desktop development with C++**, CMake,
the [Vulkan SDK](https://vulkan.lunarg.com/sdk/home#windows), and
[standalone vcpkg](https://learn.microsoft.com/en-us/vcpkg/get_started/get-started).
Open PowerShell and adjust the vcpkg path to match your installation.

```powershell
$env:VCPKG_ROOT = "C:\vcpkg"
& "$env:VCPKG_ROOT\vcpkg.exe" install freetype:x64-windows

cmake -S . -B build -G "Visual Studio 17 2022" -A x64 `
    "-DCMAKE_TOOLCHAIN_FILE=$env:VCPKG_ROOT\scripts\buildsystems\vcpkg.cmake"
cmake --build build --config Release --parallel
.\build\Release\mars.exe
```

## Configuration

Edit `mars.ini` next to the executable and restart the simulator to apply
changes. Rebuilding preserves your settings. On Linux, the build links to
the original assets by default. To copy them instead, add
`-DMARS_SYMLINK_ASSETS=OFF` to the CMake configuration command.
