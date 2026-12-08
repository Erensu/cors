'use strict';
/* End-to-end test for tcp2ntrip.js mode C. Run with bundled node.exe. */
const net = require('net');
const { spawn } = require('child_process');
const path = require('path');

const NODE = process.execPath;
const ROOT = path.resolve(__dirname, '..', '..');
const TOOL = path.join(ROOT, 'tools', 'tcp2ntrip.js');
const CFG = path.join(__dirname, 'tcpsources.test');
const fs = require('fs');

const REMOTE_PORT = 19101;
const LOCAL_PORT = 19102;
const PATTERN = Buffer.from([0xd3, 0x00, 0x10, 0x3e, 0xaa, 0x55, 0x01, 0x02]);

fs.writeFileSync(CFG, `STA1,127.0.0.1,${REMOTE_PORT},${LOCAL_PORT},C\n`);

let received = Buffer.alloc(0);
const station = net.createServer(sock => {
  const t = setInterval(() => sock.write(PATTERN), 20);
  sock.on('close', () => clearInterval(t));
});
station.listen(REMOTE_PORT, '127.0.0.1', () => {
  const bridge = spawn(NODE, [TOOL, '--config', CFG], { cwd: ROOT, stdio: ['ignore', 'pipe', 'pipe'] });
  let out = '';
  bridge.stdout.on('data', d => { out += d.toString(); });
  bridge.stderr.on('data', d => { out += d.toString(); });

  setTimeout(() => {
    const eng = net.createConnection({ host: '127.0.0.1', port: LOCAL_PORT });
    let phase = 0;
    eng.on('connect', () => {
      eng.write('GET /STA1 HTTP/1.0\r\nUser-Agent: NTRIP test\r\n\r\n');
    });
    eng.on('data', buf => {
      if (phase === 0) {
        const s = buf.toString('latin1');
        if (s.indexOf('ICY 200 OK') < 0) {
          console.log('FAIL: no ICY 200 OK in first packet');
          cleanup(1);
          return;
        }
        phase = 1;
        /* Engine sends GGA every 3s; send after bridge handoff completes. */
        setTimeout(() => {
          eng.write('$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n');
        }, 400);
      } else {
        received = Buffer.concat([received, buf]);
      }
    });

    function cleanup(code) {
      try { eng.destroy(); } catch (e) {}
      bridge.kill();
      station.close();
      try { fs.unlinkSync(CFG); } catch (e) {}
      const ok = code === 0;
      console.log(out);
      console.log(`received ${received.length} bytes, ${Math.floor(received.length / PATTERN.length)} frames`);
      const swallowed = out.indexOf('GGA from engine swallowed') >= 0;
      console.log('GGA swallowed:', swallowed);
      if (ok && received.length >= PATTERN.length * 3 && swallowed) {
        console.log('PASS');
        process.exit(0);
      } else {
        console.log('FAIL');
        process.exit(1);
      }
    }
    setTimeout(() => cleanup(0), 1600);
  }, 500);
});
