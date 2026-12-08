'use strict';
/* End-to-end test for tcp2ntrip.js mode N (NTRIP upstream). */
const net = require('net');
const { spawn } = require('child_process');
const path = require('path');
const fs = require('fs');

const NODE = process.execPath;
const ROOT = path.resolve(__dirname, '..', '..');
const TOOL = path.join(ROOT, 'tools', 'tcp2ntrip.js');
const CFG = path.join(__dirname, 'tcpsources.testn');
const REMOTE_PORT = 19201;
const LOCAL_PORT = 19202;
const PATTERN = Buffer.from([0xd3, 0x00, 0x08, 0xaa, 0xbb, 0xcc, 0xdd, 0xee]);

fs.writeFileSync(CFG,
  `CASA,127.0.0.1,${REMOTE_PORT},${LOCAL_PORT},N,user,pass,MOUNT1\n`);

let authOK = false;
const caster = net.createServer(sock => {
  let req = '';
  let sending = false;
  sock.on('data', buf => {
    if (!sending) {
      req += buf.toString('latin1');
      if (req.indexOf('\r\n\r\n') >= 0) {
        authOK = /Authorization: Basic dXNlcjpwYXNz/.test(req) &&
                 req.indexOf('GET /MOUNT1 HTTP/1.0') >= 0;
        sending = true;
        sock.write('ICY 200 OK\r\n');
        const t = setInterval(() => sock.write(PATTERN), 20);
        sock.on('close', () => clearInterval(t));
      }
    }
  });
});
caster.listen(REMOTE_PORT, '127.0.0.1', () => {
  const bridge = spawn(NODE, [TOOL, '--config', CFG], { cwd: ROOT, stdio: ['ignore','pipe','pipe'] });
  let out = '';
  bridge.stdout.on('data', d => out += d.toString());
  bridge.stderr.on('data', d => out += d.toString());

  setTimeout(() => {
    const eng = net.createConnection({ host:'127.0.0.1', port:LOCAL_PORT });
    let received = Buffer.alloc(0), gotICY = false;
    eng.on('connect', () => eng.write('GET /CASA HTTP/1.0\r\n\r\n'));
    eng.on('data', buf => {
      if (!gotICY) {
        gotICY = buf.toString('latin1').indexOf('ICY 200 OK') >= 0;
        return;
      }
      received = Buffer.concat([received, buf]);
    });
    setTimeout(() => {
      try { eng.destroy(); } catch(e){}
      bridge.kill(); caster.close();
      try { fs.unlinkSync(CFG); } catch(e){}
      console.log(out);
      console.log('authOK:', authOK, ' gotICY:', gotICY,
                  ' received:', received.length);
      if (authOK && gotICY && received.length >= PATTERN.length * 3) {
        console.log('PASS'); process.exit(0);
      } else { console.log('FAIL'); process.exit(1); }
    }, 1600);
  }, 500);
});
