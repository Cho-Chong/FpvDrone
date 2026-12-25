# Builds and runs the host-side unit tests + closed-loop motor simulator (MSVC + Ninja, no hardware).
# Usage:  powershell -File tools\run_host_tests.ps1 [filter]      e.g.  ... MotorLoopSim
param([string]$Filter = "")

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
$vcvars = Get-ChildItem "C:\Program Files\Microsoft Visual Studio", "C:\Program Files (x86)\Microsoft Visual Studio" `
    -Filter vcvars64.bat -Recurse -ErrorAction SilentlyContinue | Select-Object -First 1
if (-not $vcvars) { throw "vcvars64.bat not found: install 'Desktop development with C++' (MSVC)." }

$cmake = "C:\Program Files\CMake\bin"
$ninjaExe = (Get-Command ninja -ErrorAction SilentlyContinue).Source
if (-not $ninjaExe) {
    $ninjaExe = Get-ChildItem "$env:LOCALAPPDATA\Microsoft\WinGet\Packages" -Filter ninja.exe -Recurse -ErrorAction SilentlyContinue |
        Select-Object -First 1 -ExpandProperty FullName
}
if (-not $ninjaExe) { throw "ninja.exe not found (winget install Ninja-build.Ninja)." }
$ninja = Split-Path -Parent $ninjaExe
$build = Join-Path $root "build_tests"
$run = if ($Filter) { "`"$build\drone_tests.exe`" $Filter" } else { "`"$build\drone_tests.exe`"" }

$cmd = "set PATH=$cmake;$ninja;%PATH% && `"$($vcvars.FullName)`" >nul && " +
       "cmake -S `"$root\tests`" -B `"$build`" -G Ninja -DCMAKE_BUILD_TYPE=Debug >nul && " +
       "cmake --build `"$build`" && $run"
cmd /c $cmd
exit $LASTEXITCODE
