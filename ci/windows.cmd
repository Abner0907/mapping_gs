@echo off
setlocal
set "SDK=C:\mgs-deps\Library"
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
for /f "usebackq tokens=*" %%i in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSROOT=%%i"
if not defined VSROOT exit /b 1
call "%VSROOT%\Common7\Tools\VsDevCmd.bat" -no_logo -host_arch=amd64 -arch=amd64 || exit /b 1
cd /d "%~dp0.."
set "PATH=%PATH%;%SDK%\bin"
python ci\windows_package.py "%SDK%" --check-opencv || exit /b 1
cmake -S . -B build -G Ninja -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=cl -DCMAKE_PREFIX_PATH="%SDK%" -DMAPPING_CUDA=ON -DMAPPING_ARCH="%MAPPING_ARCH%" || exit /b 1
rem Ask Ninja to report all independent compiler failures in one run.
cmake --build build --parallel 2 -- -k 0 || exit /b 1
cmake --install build --prefix stage || exit /b 1
python ci\windows_package.py "%SDK%" || exit /b 1
python ci\check_package.py stage\bin\mapping_gs.exe || exit /b 1
exit /b 0
