@echo off
setlocal
rem ---------------------------------------------------------------
rem  Meow board (DM-MC-Board02 / STM32H723) one-key build
rem  usage: tools\build.cmd [Debug|Release]   (default Debug)
rem  Toolchain lives in C:\Users\freedom\Tools\ (portable, no admin)
rem ---------------------------------------------------------------

set "TOOLS=C:\Users\freedom\Tools"
set "PATH=%TOOLS%\arm-gnu-toolchain\bin;%TOOLS%\cmake\bin;%TOOLS%\ninja;%PATH%"

set "ROOT=%~dp0.."
cd /d "%ROOT%"

set "BUILD_TYPE=%~1"
if "%BUILD_TYPE%"=="" set "BUILD_TYPE=Debug"

if not exist "build\%BUILD_TYPE%\CMakeCache.txt" (
  echo [build] configuring preset %BUILD_TYPE% ...
  cmake --preset %BUILD_TYPE%
  if errorlevel 1 exit /b 1
)

echo [build] compiling %BUILD_TYPE% ...
cmake --build "build\%BUILD_TYPE%" -j8
if errorlevel 1 (
  echo [build] FAILED
  exit /b 1
)
echo [build] done: build\%BUILD_TYPE%\h7_framework.elf
exit /b 0
