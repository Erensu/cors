mcors 0.1.0 (Windows x64)
==========================

Real-time CORS reference station network monitor and solution engine,
as a ready-to-run release package.

Quick start (3 steps)
---------------------
1. Double-click start.cmd
   (or run it from a command line: start.cmd)
   - Starts the engine automatically (hidden console, port 9000)
   - Starts the dashboard collector automatically (hidden console, uses
     the bundled runtime\node.exe, so no Node.js installation is needed)
   - Opens the browser at http://localhost:8181/

   Safe to click again at any time. start.cmd probes ports 9000 and 8181
   first and only starts what is missing:
     both up            -> opens the browser only (no restart)
     engine up only     -> starts the collector, opens the browser
     collector up only  -> starts the engine, opens the browser
     neither up         -> starts everything
   To force a clean restart, run stop.cmd first, then start.cmd.

2. Once the dashboard opens you should see the station network map
   (Delaunay triangulation) and the baseline solution table. The "Analysis"
   button in the top bar opens a drawer with 16 diagnostic views in two
   groups (solution quality and operations), including fix-rate trends,
   position-error stability, DOP grading and triangulation health.
   Issue engine commands from the dashboard's command drawer instead of
   a black console window. Every command and its full output are appended
   to console-session.log in this directory.

3. To stop: double-click stop.cmd.

Reopening the web page
----------------------
  Closing the browser does not stop the service - everything runs hidden
  in the background. Just double-click open.cmd to reopen the dashboard.
  If the collector is not listening it is started automatically.
  You can also browse to http://localhost:8181/ directly.

Starting only one part
----------------------
  start.cmd engine      engine only
  start.cmd dash        dashboard only (the engine must already be running)

  Both forms also skip whatever is already listening: if the engine is
  already up, "start.cmd engine" just reports it and exits.

Configuring your data sources (optional)
----------------------------------------
  By default conf\ntripsources holds redacted examples only
  (STATION001/002 enabled, the rest commented out).
  Add your real NTRIP stations in the same format:

    name,NTRIPhost,port,user,password,mountpoint,lat,lon,height,type#

  Save, then restart the engine (stop.cmd followed by start.cmd). While a
  station is not connected you can also add it live, either from the
  dashboard's Station management panel or with the console addsource
  command (runtime only).

TCP reference stations (new)
----------------------------
  The engine only speaks NTRIP. A station that publishes a RAW RTCM 3.x
  stream over plain TCP (no caster / HTTP / mount point) is supported via a
  built-in protocol bridge - no recompile, no extra install.

  1. Copy conf\tcpsources.example to conf\tcpsources and add one line:
       name,remoteHost,remotePort,localPort,mode
       mode C : bridge connects to the station (default)
       mode S : the station connects to the bridge
       mode N : upstream is an existing NTRIP caster
  2. In conf\ntripsources point that station at the bridge:
       STA1,127.0.0.1,2101,any,any,STA1,lat,lon,height,M#
     Leave all other NTRIP stations unchanged - they still connect directly.
  3. Run stop.cmd then start.cmd. The bridge starts before the engine
     whenever conf\tcpsources exists. Stop it with stop.cmd as usual.

  Without conf\tcpsources nothing changes: the package behaves exactly as
  before, NTRIP input fully intact. See doc\manual.html section 4.4 for the
  complete field list and examples.

Important notes
---------------
- The engine needs a real console internally but start.cmd hides the
  window. Do not send engine commands to that window - use the
  dashboard's command drawer instead (see step 2).
- The engine listens on one of this machine's NIC IPs (not 127.0.0.1 or
  0.0.0.0). The collector detects it automatically, so no manual
  configuration is needed.
- Ports: dashboard 8181, solution stream 8080, console 9000. If one is
  already taken, stop the process holding it first.
  start.cmd decides what to start by probing 9000 and 8181. A foreign
  program squatting on either port therefore looks like "already running":
  start.cmd will skip that part and just open the browser. Check with
  "netstat -ano | findstr :8181" if the dashboard shows an unexpected page.
- agentuser contains sample credentials (test1/password) for NTRIP client
  authentication. Change them before deploying.
- For day-to-day operation and troubleshooting, see doc\manual.html
  (English); the Chinese edition is doc\manual.zh.html.
- The dashboard defaults to English. The language toggle in the top-right
  corner switches to Chinese, and the choice is remembered.

Directory layout
----------------
  cors-engine.exe      Solution engine (plus libuv and 3 other runtime DLLs)
  runtime\node.exe     Bundled Node.js runtime for the dashboard collector;
                       nothing to install
  conf\                Configuration (ntripsources is a redacted template;
                       fill in your real stations)
  conf\tcpsources.example
                       Template for raw TCP stations (copy to tcpsources)
  tools\tcp2ntrip.js   Optional TCP/NTRIP protocol bridge
  viz\collector\       Dashboard collector (Node.js, zero third-party deps)
  viz\web\             Dashboard front end (static, English/Chinese)
  viz\tools\data-check.js
                       Static checks (8 groups, 22 items): per-satellite
                       de-duplication, stable time-series keys, value
                       guards, i18n completeness, view wiring, syntax,
                       broadcast budget, station-match consistency.
                       Run: runtime\node.exe viz\tools\data-check.js
  doc\manual.html      Full manual - English (build, config, API, FAQ,
                       release package and recent updates)
  doc\manual.zh.html   Full manual - Chinese (same content, separate file)

Known limitations
-----------------
- This package is Windows x64 only; for Linux builds see BUILD.md in the
  source repository.
- Stations added at runtime (marked "runtime") disappear after a restart.
  To make one permanent, write it into conf\ntripsources.
- A removed baseline's row stays on the dashboard for 30 seconds (buffer
  period) before fading out. This is expected behaviour.
