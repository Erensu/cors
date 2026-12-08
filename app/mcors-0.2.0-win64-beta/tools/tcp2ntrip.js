'use strict';
/*
 * tcp2ntrip.js - TCP RTCM stream to NTRIP bridge
 * ---------------------------------------------------------------------------
 * Purpose
 *   Make the prebuilt cors-engine.exe accept reference stations that publish
 *   a raw RTCM 3.x byte stream over plain TCP (no NTRIP caster, no HTTP
 *   request/response, no mountpoint, no GGA).
 *
 *   The engine is NOT modified. It keeps using its normal NTRIP client and
 *   connects to a local port opened by this bridge. The bridge answers the
 *   NTRIP handshake, swallows the periodic GGA sentences the engine sends,
 *   and relays the raw RTCM bytes from the TCP station back to the engine.
 *
 *   Engine  <--NTRIP-->  this bridge  <--raw TCP-->  station
 *   127.0.0.1:localPort              remoteHost:remotePort
 *
 * Configuration: conf\tcpsources
 *   name,remoteHost,remotePort,localPort,mode[,user,passwd,mountpoint]
 *
 *   name        station name, must match the name in conf\ntripsources
 *   remoteHost  station IP (mode=C), '*' (mode=S), or caster host (mode=N)
 *   remotePort  station TCP port, or caster port (mode=N)
 *   localPort   local port the engine connects to (NTRIP side)
 *   mode        C = bridge connects to a raw TCP station (default)
 *               S = a raw TCP station connects to the bridge
 *               N = upstream is an existing NTRIP caster (keeps NTRIP input)
 *   user,passwd,mountpoint  required only for mode=N
 *
 *   Existing NTRIP stations need no change at all: they stay in
 *   conf\ntripsources and are dialled directly by the engine. This bridge
 *   only serves stations listed in conf\tcpsources. mode=N additionally
 *   lets an NTRIP station be routed through the bridge if desired.
 *
 *   Lines starting with '#' and blank lines are ignored. A trailing '#'
 *   starts a comment. No third-party modules are required; the bundled
 *   runtime\node.exe is enough.
 *
 * Usage
 *   node tools\tcp2ntrip.js
 *   node tools\tcp2ntrip.js --config path\to\tcpsources
 *   node tools\tcp2ntrip.js --list          (parse config and exit)
 */

const net = require('net');
const fs = require('fs');
const path = require('path');

const ROOT = path.resolve(__dirname, '..');
const DEFAULT_CONF = path.join(ROOT, 'conf', 'tcpsources');

/* The engine checks for this exact string before it accepts RTCM data. */
const ICY_OK = 'ICY 200 OK\r\n';

/*
 * The engine's NTRIP reader tests the first packet with strstr() to find
 * ICY 200 OK. If RTCM bytes arrive in that same packet they are discarded.
 * Waiting before the first relay guarantees two separate read callbacks.
 */
const HANDOFF_DELAY_MS = 250;

/* Avoid a tight reconnect loop when the station is down. */
const RETRY_DELAY_MS = 2000;

/* Statistics print interval (0 disables). */
const STATS_INTERVAL_MS = 30000;

function stamp() {
  const d = new Date();
  const p = n => String(n).padStart(2, '0');
  return `${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}`;
}

function log(tag, msg) {
  console.log(`[${stamp()}] [${tag}] ${msg}`);
}

function parseConfig(file) {
  const rows = [];
  let text;
  try {
    text = fs.readFileSync(file, 'utf8');
  } catch (e) {
    throw new Error(`cannot read config: ${file} (${e.code || e.message})`);
  }
  text.split(/\r?\n/).forEach((raw, i) => {
    let line = raw.trim();
    const hash = line.indexOf('#');
    if (hash >= 0) line = line.slice(0, hash).trim();
    if (!line) return;
    const f = line.split(',').map(s => s.trim());
    if (f.length < 4) {
      log('CONF', `warn: line ${i + 1} has fewer than 4 fields, skipped`);
      return;
    }
    const name = f[0];
    const host = f[1];
    const remotePort = Number(f[2]);
    const localPort = Number(f[3]);
    const mode = (f[4] || 'C').toUpperCase();
    if (!name || !Number.isInteger(remotePort) || remotePort < 1 ||
        remotePort > 65535 || !Number.isInteger(localPort) ||
        localPort < 1 || localPort > 65535) {
      log('CONF', `warn: line ${i + 1} has an invalid host/port, skipped`);
      return;
    }
    if (mode !== 'C' && mode !== 'S' && mode !== 'N') {
      log('CONF', `warn: line ${i + 1} has unknown mode '${mode}', using C`);
    }
    const m = (mode === 'S' || mode === 'N') ? mode : 'C';
    rows.push({
      name,
      host: m === 'S' ? '*' : host,
      remotePort,
      localPort,
      mode: m,
      user: f[5] || '',
      passwd: f[6] || '',
      mntpnt: f[7] || name
    });
  });
  return rows;
}

/* ------------------------------------------------------------------------ */
/* One station channel                                                       */
/* ------------------------------------------------------------------------ */
class Channel {
  constructor(cfg) {
    this.cfg = cfg;
    this.tag = cfg.name;
    this.localServer = null;
    this.stationServer = null;
    this.waitingStations = [];   /* mode S: stations that connected first */
    this.pendingEngines = [];    /* mode S: engines waiting for a station */
    this.bytesToEngine = 0;
    this.bytesFromEngine = 0;
    this.engineConnects = 0;
    this.stationConnects = 0;
    this.lastErr = '';
  }

  start() {
    /* NTRIP side: the engine connects here. */
    this.localServer = net.createServer(sock => this.onEngine(sock));
    this.localServer.on('error', e => {
      log(this.tag, `LOCAL listen error ${e.code}: ${e.message}`);
    });
    this.localServer.listen(this.cfg.localPort, '127.0.0.1', () => {
      log(this.tag, `NTRIP side listening on 127.0.0.1:${this.cfg.localPort}`);
    });

    /* TCP station side in S mode: the station connects here. */
    if (this.cfg.mode === 'S') {
      this.stationServer = net.createServer(sock => this.onStation(sock));
      this.stationServer.on('error', e => {
        log(this.tag, `STATION listen error ${e.code}: ${e.message}`);
      });
      this.stationServer.listen(this.cfg.remotePort, '0.0.0.0', () => {
        log(this.tag, `station side listening on 0.0.0.0:${this.cfg.remotePort}`);
      });
    } else {
      log(this.tag, `station side: connect to ${this.cfg.host}:${this.cfg.remotePort}`);
    }
  }

  onEngine(sock) {
    this.engineConnects++;
    log(this.tag, `engine connected (${this.engineConnects})`);

    const s = {
      sock,
      gotGet: false,
      ready: false,
      header: Buffer.alloc(0),
      station: null,
      handoffTimer: null,
      retryTimer: null,
      closed: false
    };
    sock.setNoDelay(true);
    sock.on('error', e => { this.lastErr = `engine ${e.code}`; });
    sock.on('close', () => {
      s.closed = true;
      if (s.handoffTimer) clearTimeout(s.handoffTimer);
      if (s.retryTimer) clearTimeout(s.retryTimer);
      if (s.station) s.station.destroy();
      this.removePendingEngine(s);
      log(this.tag, 'engine disconnected');
    });

    sock.on('data', buf => {
      this.bytesFromEngine += buf.length;
      if (!s.gotGet) {
        s.header = Buffer.concat([s.header, buf]);
        const text = s.header.toString('latin1');
        const end = text.indexOf('\r\n\r\n');
        if (end < 0) {
          if (s.header.length > 8192) {
            log(this.tag, 'engine sent no HTTP request, closing');
            sock.destroy();
          }
          return;
        }
        s.gotGet = true;
        /* A GGA may arrive before the GET; log the actual request line. */
        const reqLine = text.split('\r\n').find(x => x.startsWith('GET ')) ||
                        text.split('\r\n')[0];
        log(this.tag, `NTRIP request: ${reqLine}`);
        /* Answer the handshake on its own TCP segment. */
        sock.write(ICY_OK);
        s.handoffTimer = setTimeout(() => {
          s.ready = true;
          this.attachUpstream(s);
        }, HANDOFF_DELAY_MS);
        /* Anything already buffered after the HTTP header is GGA; drop it. */
        return;
      }
      /*
       * The engine sends a GGA sentence every 3 seconds. A plain TCP
       * station does not need it; forwarding it would corrupt the RTCM
       * stream, so it is intentionally swallowed here.
       */
      /* Raw TCP stations do not need GGA. NTRIP casters usually do. */
      if (!s.ready) return;
      if (this.cfg.mode === 'N') {
        if (s.station && !s.station.destroyed) s.station.write(buf);
      } else {
        const head = buf.length ? buf[0] : 0;
        if (head === 0x24 /* '$' */ || head === 0x47 /* 'G' */) {
          log(this.tag, 'GGA from engine swallowed (raw TCP upstream)');
        }
      }
    });
  }

  onStation(sock) {
    this.stationConnects++;
    log(this.tag, `station connected (${this.stationConnects}) from ${sock.remoteAddress}`);
    sock.setNoDelay(true);

    const s = this.waitingStations.find(x => x.sock === sock);
    const session = s || { sock, ready: false, closed: false, station: null };
    if (!s) {
      session.station = sock;
      this.waitingStations.push(session);
    }
    sock.on('error', e => { this.lastErr = `station ${e.code}`; });
    sock.on('close', () => {
      session.closed = true;
      const i = this.waitingStations.indexOf(session);
      if (i >= 0) this.waitingStations.splice(i, 1);
      if (session.engine) {
        log(this.tag, 'station disconnected, closing NTRIP session');
        session.engine.destroy();
      }
      log(this.tag, 'station disconnected');
    });

    /* A station may start pushing bytes before an engine attaches. */
    sock.on('data', buf => {
      if (!session.engine || !session.engine.ready) return;
      this.bytesToEngine += buf.length;
      session.engine.write(buf);
    });

    this.matchPending();
  }

  attachUpstream(s) {
    if (this.cfg.mode === 'S') {
      this.pendingEngines.push(s);
      this.matchPending();
      return;
    }
    /* mode C (raw TCP) or mode N (NTRIP caster): bridge dials upstream. */
    const station = net.createConnection({
      host: this.cfg.host,
      port: this.cfg.remotePort
    });
    s.station = station;
    s.upstreamReady = (this.cfg.mode !== 'N');  /* N needs ICY handshake */
    s.upstreamBuf = Buffer.alloc(0);
    station.setNoDelay(true);
    station.on('connect', () => {
      this.stationConnects++;
      log(this.tag, `upstream connected to ${this.cfg.host}:${this.cfg.remotePort}`);
      if (this.cfg.mode === 'N') {
        const auth = Buffer.from(`${this.cfg.user}:${this.cfg.passwd}`)
          .toString('base64');
        const req = `GET /${this.cfg.mntpnt} HTTP/1.0\r\n` +
          `User-Agent: NTRIP mcors-bridge\r\n` +
          `Authorization: Basic ${auth}\r\n\r\n`;
        station.write(req);
        log(this.tag, `NTRIP upstream request sent (mount ${this.cfg.mntpnt})`);
      }
    });
    station.on('error', e => {
      this.lastErr = `upstream ${e.code}`;
      log(this.tag, `upstream error ${e.code}, retry in ${RETRY_DELAY_MS}ms`);
      if (!s.closed && !s.retryTimer) {
        s.retryTimer = setTimeout(() => {
          s.retryTimer = null;
          if (!s.closed) this.attachUpstream(s);
        }, RETRY_DELAY_MS);
      }
    });
    station.on('close', () => {
      if (s.station === station) s.station = null;
      if (!s.closed && !s.retryTimer) {
        s.retryTimer = setTimeout(() => {
          s.retryTimer = null;
          if (!s.closed) this.attachUpstream(s);
        }, RETRY_DELAY_MS);
      }
    });
    station.on('data', buf => {
      if (s.closed || !s.ready) return;
      if (this.cfg.mode === 'N' && !s.upstreamReady) {
        /* Wait for the caster's ICY 200 OK before relaying RTCM. */
        s.upstreamBuf = Buffer.concat([s.upstreamBuf, buf]);
        const t = s.upstreamBuf.toString('latin1');
        const i = t.indexOf('ICY 200 OK');
        if (i >= 0) {
          s.upstreamReady = true;
          log(this.tag, 'NTRIP upstream accepted (ICY 200 OK)');
          s.upstreamBuf = Buffer.alloc(0);
        } else if (s.upstreamBuf.length > 8192) {
          s.upstreamBuf = Buffer.alloc(0);
        }
        return;
      }
      this.bytesToEngine += buf.length;
      s.sock.write(buf);
    });
  }

  matchPending() {
    while (this.pendingEngines.length && this.waitingStations.length) {
      const s = this.pendingEngines.shift();
      const st = this.waitingStations.shift();
      if (s.closed || st.closed) continue;
      s.station = st.sock;
      st.engine = s.sock;
      log(this.tag, 'engine <-> station paired');
    }
  }

  removePendingEngine(s) {
    const i = this.pendingEngines.indexOf(s);
    if (i >= 0) this.pendingEngines.splice(i, 1);
  }

  stats() {
    const kb = n => (n / 1024).toFixed(1) + 'KB';
    log(this.tag,
      `stats ntripIn=${kb(this.bytesFromEngine)} rtcmOut=${kb(this.bytesToEngine)} ` +
      `engineSessions=${this.engineConnects} stationLinks=${this.stationConnects}` +
      (this.lastErr ? ` lastErr=${this.lastErr}` : ''));
  }
}

/* ------------------------------------------------------------------------ */
/* main                                                                      */
/* ------------------------------------------------------------------------ */
function main() {
  const argv = process.argv.slice(2);
  let confFile = DEFAULT_CONF;
  let listOnly = false;
  for (let i = 0; i < argv.length; i++) {
    if (argv[i] === '--config' && argv[i + 1]) confFile = path.resolve(argv[++i]);
    else if (argv[i] === '--list') listOnly = true;
    else if (argv[i] === '--help' || argv[i] === '-h') {
      console.log('usage: node tcp2ntrip.js [--config FILE] [--list]');
      return;
    }
  }

  const rows = parseConfig(confFile);
  if (!rows.length) {
    log('MAIN', `no station configured in ${confFile}; nothing to do.`);
    log('MAIN', 'copy conf/tcpsources.example to conf/tcpsources and fill it in.');
    return;
  }

  if (listOnly) {
    console.log('name,remoteHost,remotePort,localPort,mode,user,passwd,mountpoint');
    rows.forEach(r => console.log(
      [r.name, r.host, r.remotePort, r.localPort, r.mode,
       r.user, r.passwd, r.mntpnt].join(',')));
    return;
  }

  log('MAIN', `config ${confFile}: ${rows.length} station(s)`);
  const channels = rows.map(r => new Channel(r));

  const used = new Map();
  let bad = false;
  channels.forEach(c => {
    [c.cfg.localPort, ...(c.cfg.mode === 'S' ? [c.cfg.remotePort] : [])]
      .forEach(p => {
        if (used.has(p)) {
          log('MAIN', `ERROR: port ${p} used by both ${used.get(p)} and ${c.tag}`);
          bad = true;
        }
        used.set(p, c.tag);
      });
  });
  if (bad) process.exit(1);

  channels.forEach(c => c.start());

  if (STATS_INTERVAL_MS > 0) {
    setInterval(() => channels.forEach(c => c.stats()), STATS_INTERVAL_MS).unref();
  }

  const shutdown = () => {
    log('MAIN', 'shutting down');
    channels.forEach(c => {
      if (c.localServer) c.localServer.close();
      if (c.stationServer) c.stationServer.close();
    });
    setTimeout(() => process.exit(0), 150);
  };
  process.on('SIGINT', shutdown);
  process.on('SIGTERM', shutdown);
}

try {
  main();
} catch (e) {
  log('MAIN', 'fatal: ' + e.message);
  process.exit(1);
}
