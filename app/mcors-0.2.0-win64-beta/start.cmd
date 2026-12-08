@echo off
REM ============================================================================
REM  mcors one-click launcher (engine + dashboard)
REM
REM  IMPORTANT: keep this file pure ASCII (cmd.exe parses .cmd as GBK).
REM
REM  Why the engine needs a console (even when hidden):
REM    src/common/vt.c (WIN32 branch) unconditionally opens CONOUT$/CONIN$.
REM    If that fails, main() prints "console open error" and exits. So the
REM    engine MUST own a real console - we use -WindowStyle Hidden to keep
REM    the console allocated without showing a black window. All commands
REM    are issued through the dashboard /api/console and every command plus
REM    its output is appended to console-session.log by the collector.
REM
REM  Layout expected (relative to this file):
REM    cors-engine.exe  libuv.dll  conf\  viz\collector\  viz\web\
REM
REM  Usage:
REM    start.cmd            engine + dashboard + browser
REM    start.cmd engine     engine only
REM    start.cmd dash       dashboard only
REM ============================================================================
setlocal EnableDelayedExpansion

pushd "%~dp0" || (echo [ERROR] cannot locate package root
pause
exit /b 1)

set "MODE=%~1"
if "%MODE%"=="" set "MODE=all"

set "ENGINE=%~dp0cors-engine.exe"
set "CONF=%~dp0conf\cors.conf"

REM ---- locate node.exe: bundled runtime first, then any machine install -----
REM The release package ships its own runtime\node.exe, so a clean Windows
REM machine needs no Node.js installation at all. Fallbacks below only
REM matter if someone deletes runtime\ to slim the package down.
set "NODE="
set "BUNDLED_NODE=%~dp0runtime\node.exe"
if exist "%BUNDLED_NODE%" set "NODE=%BUNDLED_NODE%"
if not defined NODE (
    for %%P in ("%LOCALAPPDATA%\Programs\nodejs\node.exe" "%ProgramFiles%\nodejs\node.exe" "%ProgramFiles(x86)%\nodejs\node.exe") do (
        if not defined NODE if exist %%P set "NODE=%%~P"
    )
)
if not defined NODE (
    for /d %%D in ("%USERPROFILE%\.workbuddy\binaries\node\versions\*") do (
        if exist "%%D\node.exe" set "NODE=%%D\node.exe"
    )
)
if not defined NODE (
    where node >nul 2>nul && set "NODE=node"
)

REM ---- detect already-running services ---------------------------------
REM Clicking start.cmd again must NOT restart a healthy engine or collector:
REM a restart drops the solution stream, clears in-flight state and makes
REM the dashboard flash "no data". So probe the listening ports first and
REM skip whichever part is already up. Restarting on purpose is still
REM possible: run stop.cmd first, then start.cmd.
REM
REM Port probe (not the .pid files) is the primary signal: a pid file can
REM survive a crash, while a LISTENING socket means the process really is
REM serving. The trailing space in ":9000 " keeps 90001 from matching.
set "ENGINE_UP="
set "DASH_UP="
netstat -ano 2>nul | findstr /C:":9000 " | findstr /C:"LISTENING" >nul && set "ENGINE_UP=1"
netstat -ano 2>nul | findstr /C:":8181 " | findstr /C:"LISTENING" >nul && set "DASH_UP=1"

if /I "%MODE%"=="dash" goto dash
if /I "%MODE%"=="engine" goto engine

REM ---- default mode: everything already up -> just open the page --------
REM This is the common case for a desktop shortcut: the services keep
REM running after the browser is closed, so a second click should only
REM bring the UI back, with no ping waits and no process churn.
if defined ENGINE_UP if defined DASH_UP (
    echo === mcors is already running - opening the dashboard ===
    echo   engine    : port 9000 listening
    echo   dashboard : http://localhost:8181/
    echo   restart   : run stop.cmd first, then start.cmd
    start "" http://localhost:8181/
    popd
    endlocal
    exit /b 0
)

:engine
REM ---- optional TCP station bridge -------------------------------------
REM If conf\tcpsources exists, the bridge must be up before the engine uses
REM those stations. This block runs even when the engine is already alive:
REM the bridge is a separate process and may have died on its own, leaving
REM the engine connected to nothing. Health = pid file points at a live
REM node.exe; a stale pid file triggers a restart.
REM Without conf\tcpsources nothing changes (NTRIP stations only).
set "BRIDGE=%~dp0conf\tcpsources"
if exist "%BRIDGE%" (
    if defined NODE (
        set "BRIDGE_UP="
        if exist "%~dp0tcp2ntrip.pid" (
            set "BPID="
            for /f "usebackq delims=" %%P in ("%~dp0tcp2ntrip.pid") do if not defined BPID set "BPID=%%P"
            if defined BPID (
                tasklist /FI "PID eq !BPID!" /NH 2>nul | findstr /I "node.exe" >nul && set "BRIDGE_UP=1"
            )
        )
        if defined BRIDGE_UP (
            echo === tcp station bridge already running - skipping ===
        ) else (
            echo === starting tcp station bridge ^(conf\tcpsources, hidden^) ===
            powershell -NoProfile -ExecutionPolicy Bypass -Command ^
              "$p = Start-Process -FilePath '%NODE%' -ArgumentList 'tools\tcp2ntrip.js' -WorkingDirectory '%~dp0' -WindowStyle Hidden -PassThru; $p.Id > '%~dp0tcp2ntrip.pid'"
            ping -n 2 127.0.0.1 >nul
        )
    ) else (
        echo [WARN] tcpsources found but node.exe missing; bridge not started.
    )
)

if defined ENGINE_UP (
    echo === engine already running on port 9000 - skipping start ===
    goto engine_done
)
if not exist "%ENGINE%" (
    echo [ERROR] cors-engine.exe not found next to start.cmd
    popd & exit /b 1
)
if exist "%ENGINE%.running" (
    echo [WARN] engine seems already running ^(stale marker^). If not, delete %ENGINE%.running
)

echo === starting mcors engine ^(console port 9000, hidden^) ===
REM Launch with a REAL but HIDDEN console: vt.c opens CONIN$/CONOUT$ and
REM refuses to start without them, so -WindowStyle Hidden (not stream
REM redirection) is required. Engine commands go through the dashboard's
REM /api/console; each command and its output are appended to
REM console-session.log by the collector.
powershell -NoProfile -ExecutionPolicy Bypass -Command ^
  "$p = Start-Process -FilePath '%ENGINE%' -ArgumentList @('-o','%CONF%','-p','9000','-t','1','-s') -WorkingDirectory '%~dp0' -WindowStyle Hidden -PassThru; $p.Id > '%~dp0cors-engine.pid'"
REM give the engine time to bind ports
ping -n 4 127.0.0.1 >nul
:engine_done
if /I "%MODE%"=="engine" (
    echo   engine is running ^(console port 9000^).
    echo   open the dashboard with: open.cmd
    popd & exit /b 0
)

:dash
if defined DASH_UP (
    echo === dashboard already running on port 8181 - skipping start ===
    goto dash_done
)
if not defined NODE (
    echo [ERROR] node.exe not found.
    echo         Expected it at %~dp0runtime\node.exe ^(bundled with this package^).
    echo         That file is missing - restore it, or install Node.js and add it to PATH.
    popd & exit /b 1
)
echo === starting dashboard ^(web port 8181, hidden^) ===
REM Export env into this shell so Start-Process inherits them.
set "MCORS_SOURCE=live"
set "MCORS_CONSOLE_PORT=9000"
set "MCORS_WEB_PORT=8181"
powershell -NoProfile -ExecutionPolicy Bypass -Command ^
  "$p = Start-Process -FilePath '%NODE%' -ArgumentList 'collector\index.js' -WorkingDirectory '%~dp0viz' -WindowStyle Hidden -PassThru; $p.Id > '%~dp0dashboard.pid'"
ping -n 4 127.0.0.1 >nul
:dash_done
start "" http://localhost:8181/
echo.
echo   dashboard : http://localhost:8181/
echo   stop      : stop.cmd
echo   log       : console-session.log ^(engine commands + output^)
echo   re-open   : open.cmd  ^(closes browser only; services stay up^)
echo   LAN access: start.cmd dash  after setting MCORS_WEB_HOST - see manual
popd
endlocal
exit /b 0
