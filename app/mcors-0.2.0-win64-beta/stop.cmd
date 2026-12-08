@echo off
REM stop mcors engine and dashboard started by start.cmd
REM keep pure ASCII (cmd.exe parses .cmd as GBK)
echo === stopping mcors ===
REM Processes now start hidden, so window-title matching no longer works.
REM Prefer the PID files written by start.cmd; fall back to image/script match.

if exist "%~dp0cors-engine.pid" (
    for /f %%P in (%~dp0cors-engine.pid) do taskkill /F /PID %%P >nul 2>nul
    del "%~dp0cors-engine.pid" >nul 2>nul
)
taskkill /F /IM cors-engine.exe >nul 2>nul && echo   engine stopped

REM Optional TCP station bridge: PID file first, then script-path match.
if exist "%~dp0tcp2ntrip.pid" (
    for /f %%P in (%~dp0tcp2ntrip.pid) do taskkill /F /PID %%P >nul 2>nul
    del "%~dp0tcp2ntrip.pid" >nul 2>nul
)
powershell -NoProfile -ExecutionPolicy Bypass -Command ^
  "Get-CimInstance Win32_Process -Filter \"Name='node.exe'\" | Where-Object { $_.CommandLine -like '*tcp2ntrip.js*' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue }" >nul 2>nul
echo   tcp bridge stopped (if running)

REM Dashboard: PID file first, then script-path match (hand-launched cases).
REM PowerShell + CIM is used because WMIC was removed from recent Windows builds.
if exist "%~dp0dashboard.pid" (
    for /f %%P in (%~dp0dashboard.pid) do taskkill /F /PID %%P >nul 2>nul
    del "%~dp0dashboard.pid" >nul 2>nul
)
powershell -NoProfile -ExecutionPolicy Bypass -Command ^
  "Get-CimInstance Win32_Process -Filter \"Name='node.exe'\" | Where-Object { $_.CommandLine -like '*collector*index.js*' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue }" >nul 2>nul
echo   dashboard node processes stopped
echo done.
endlocal
exit /b 0