@echo off
REM Reopen the dashboard web page after the browser was closed.
REM The engine and collector run hidden and keep running, so normally
REM only the browser needs to be reopened - nothing is restarted here.
REM If the collector is not listening, start it first via start.cmd dash.
setlocal
netstat -ano 2>nul | findstr /C:":8181 " | findstr /C:"LISTENING" >nul
if errorlevel 1 (
    echo Dashboard collector not running, starting it...
    call "%~dp0start.cmd" dash
)
start "" http://localhost:8181/
endlocal
exit /b 0
