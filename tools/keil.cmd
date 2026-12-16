@echo off
setlocal
set "UV4=%LOCALAPPDATA%\Keil_v5\UV4\UV4.exe"
if not exist "%UV4%" (
    echo Cannot find "%UV4%". 1>&2
    exit /b 1
)
if not exist "%~dp0..\build\keil\Drone.uvprojx" (
    echo Run python -X utf8 tools/sync_keil.py first. 1>&2
    exit /b 1
)
pushd "%~dp0..\build\keil" || exit /b 1
rem AC6 LTO can fail to reopen temporary objects under a non-ASCII user profile.
set "TEMP=%CD%\Temp"
set "TMP=%TEMP%"
if not exist "%TEMP%\" mkdir "%TEMP%" || exit /b 1
if "%~1"=="" (
    start "" "%UV4%" "Drone.uvprojx"
) else (
    "%UV4%" %*
)
set "result=%errorlevel%"
popd
exit /b %result%
