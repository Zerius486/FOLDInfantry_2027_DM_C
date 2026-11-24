@echo off
setlocal
rem ---------------------------------------------------------------
rem  Meow board (STM32H723) one-key flashing (OpenOCD)
rem  usage: tools\flash.cmd [auto|stlink|dap]
rem    auto   - try ST-Link first, then CMSIS-DAP (default)
rem    stlink - ST-Link wired probe only
rem    dap    - CMSIS-DAP / DAPLink probe only
rem  Firmware: build\Debug\h7_framework.elf
rem ---------------------------------------------------------------

set "ROOT=%~dp0.."
set "OCD=C:\Users\freedom\Tools\openocd\bin\openocd.exe"
set "SCRIPTS=C:\Users\freedom\Tools\openocd\openocd\scripts"
set "TARGET=target/stm32h7x.cfg"
set "ELF=%ROOT%\build\Debug\h7_framework.elf"
rem OpenOCD evaluates -c "program <path> ..." through Tcl, so backslashes
rem are treated as escapes. Convert to forward slashes before passing it in.
set "ELF=%ELF:\=/%"
set "MODE=%~1"
if "%MODE%"=="" set "MODE=auto"

if not exist "%OCD%" (
  echo [flash] ERROR: OpenOCD not found: %OCD%
  exit /b 2
)
if not exist "%ELF%" (
  echo [flash] ERROR: firmware not found: %ELF%
  echo [flash] run the Build ^(Debug^) task first
  exit /b 2
)

if /I "%MODE%"=="stlink" goto stlink
if /I "%MODE%"=="dap"    goto dap
if /I "%MODE%"=="auto"   goto auto
echo [flash] ERROR: unknown mode "%MODE%" ^(use auto^|stlink^|dap^)
exit /b 2

:stlink
echo [flash] probe: ST-Link ...
"%OCD%" -s "%SCRIPTS%" -f interface/stlink.cfg -c "transport select swd" -f %TARGET% -c "program %ELF% verify reset exit"
exit /b %ERRORLEVEL%

:dap
echo [flash] probe: CMSIS-DAP ...
"%OCD%" -s "%SCRIPTS%" -f interface/cmsis-dap.cfg -c "transport select swd" -f %TARGET% -c "program %ELF% verify reset exit"
exit /b %ERRORLEVEL%

:auto
echo [flash] auto: trying ST-Link ...
"%OCD%" -s "%SCRIPTS%" -f interface/stlink.cfg -c "transport select swd" -f %TARGET% -c "program %ELF% verify reset exit"
if not errorlevel 1 goto ok
echo.
echo [flash] ST-Link did not succeed, trying CMSIS-DAP ...
"%OCD%" -s "%SCRIPTS%" -f interface/cmsis-dap.cfg -c "transport select swd" -f %TARGET% -c "program %ELF% verify reset exit"
if errorlevel 1 (
  echo [flash] ERROR: neither probe worked. Check probe USB, board power, SWD wiring.
  exit /b 1
)
:ok
echo [flash] done.
exit /b 0
