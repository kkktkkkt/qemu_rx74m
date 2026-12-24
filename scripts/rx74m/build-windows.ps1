# Build qemu-system-rx.exe natively on Windows with MSYS2 UCRT64.
# Packages: mingw-w64-ucrt-x86_64-{gcc,glib2,pixman,python,python-setuptools,python-wheel,ninja,meson,pkgconf,dtc}
#           make diffutils git bison flex base-devel
param([string]$Msys2 = 'D:\msys64')
$ErrorActionPreference = 'Stop'

$src = (Resolve-Path "$PSScriptRoot\..\..").Path
$build = "$src\build"
$bash = "$Msys2\usr\bin\bash.exe"

# meson's postconf step needs symlinks, which Windows denies without Developer Mode:
# copy the file instead (python imports sitecustomize from PYTHONPATH at startup).
New-Item -ItemType Directory -Force "$build\shim" | Out-Null
Set-Content -Encoding ascii "$build\shim\sitecustomize.py" @'
import os, shutil
_symlink = os.symlink
def symlink(src, dst, *args, **kwargs):
    try:
        _symlink(src, dst, *args, **kwargs)
    except OSError as e:
        if getattr(e, 'winerror', None) != 1314:
            raise
        if os.path.isfile(src):
            shutil.copy2(src, dst)
os.symlink = symlink
'@

$env:MSYSTEM = 'UCRT64'
$env:CHERE_INVOKING = '1'
$env:PYTHONPATH = "$build\shim"

Push-Location $build
try {
    if (-not (Test-Path build.ninja)) {
        & $bash -lc '../configure --target-list=rx-softmmu --disable-docs --disable-tools --disable-guest-agent --disable-werror --disable-gtk --disable-sdl --disable-vnc --disable-slirp --disable-capstone'
        if ($LASTEXITCODE) { throw "configure failed ($LASTEXITCODE)" }
    }
    & $bash -lc 'ninja -j10 qemu-system-rx.exe'
    if ($LASTEXITCODE) { throw "ninja failed ($LASTEXITCODE)" }
    # DLLs next to the exe so it runs without MSYS2 on PATH
    & $bash -lc "ldd qemu-system-rx.exe | awk '`$3 ~ /^\/ucrt64\/bin\// {print `$3}' | sort -u | xargs -r cp -u -t ."
    if ($LASTEXITCODE) { throw "DLL copy failed ($LASTEXITCODE)" }
} finally {
    Pop-Location
}
