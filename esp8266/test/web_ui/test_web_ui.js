'use strict';
/* Web UI behaviour against the car protocol (UMB-33). Run: node test_web_ui.js */
const assert = require('assert');
const fs = require('fs');
const path = require('path');
const { load } = require('./harness');

const tests = [];
const test = (name, fn) => tests.push([name, fn]);
const count = (u, re) => u.sent.filter(c => re.test(c)).length;
const toast = u => u.el('T').textContent;

/* Answer the next pending command of a sequence with `reply`. */
function step(u, expect, reply) {
  u.advance(400);
  assert.strictEqual(u.sent[u.sent.length - 1], expect, 'last sent: ' + JSON.stringify(u.sent));
  u.rx(reply);
}

test('servo calibration drives $SRVCAL (full range), never $SRV', () => {
  const u = load();
  u.ctx.cS();
  assert.ok(u.sent.some(c => /^\$SRVCAL:\d+$/.test(c)), JSON.stringify(u.sent));
  assert.strictEqual(count(u, /^\$SRV:/), 0);
  u.ctx.cM(-20);
  assert.strictEqual(u.sent[u.sent.length - 1], '$SRVCAL:0');
  u.ctx.cM(250);
  assert.strictEqual(u.sent[u.sent.length - 1], '$SRVCAL:180');
});

test('servo calibration resends the position every 200 ms (car holds 500 ms)', () => {
  const u = load();
  u.ctx.cS();
  u.ctx.cM(150);
  u.clearSent();
  u.advance(1000);
  const n = count(u, /^\$SRVCAL:150$/);
  assert.ok(n >= 4 && n <= 6, 'keepalives in 1 s: ' + n);
});

test('calibration keepalive stops by itself after 30 s without input', () => {
  const u = load();
  u.ctx.cS();
  u.advance(31000);
  u.clearSent();
  u.advance(2000);
  assert.strictEqual(count(u, /^\$SRVCAL:/), 0);
});

test('servo calibration save: keepalive stops, $STOP -> $SET -> $SAVE, each after $ACK', () => {
  const u = load();
  u.ctx.cS();
  u.ctx.cM(30); u.ctx.cN();   /* min */
  u.ctx.cM(160); u.ctx.cN();  /* max */
  u.ctx.cM(95); u.ctx.cN();   /* neutral -> verify */
  u.clearSent();
  u.ctx.cSv();
  step(u, '$STOP', '$ACK');
  step(u, '$SET:MNP=30,NTP=95,XNP=160', '$ACK');
  step(u, '$SAVE', '$ACK');
  u.advance(500);
  assert.strictEqual(count(u, /^\$SRVCAL:/), 0, 'keepalive after save: ' + JSON.stringify(u.sent));
  assert.ok(/saved/i.test(toast(u)), toast(u));
});

test('servo calibration save reports a NAK instead of "saved"', () => {
  const u = load();
  u.ctx.cS();
  u.ctx.cM(30); u.ctx.cN(); u.ctx.cM(160); u.ctx.cN(); u.ctx.cM(95); u.ctx.cN();
  u.clearSent();
  u.ctx.cSv();
  step(u, '$STOP', '$ACK');
  step(u, '$SET:MNP=30,NTP=95,XNP=160', '$ACK');
  step(u, '$SAVE', '$NAK:busy');
  assert.ok(/busy/.test(toast(u)) && /not saved/i.test(toast(u)), toast(u));
});

test('servo calibration refuses min > neutral > max order', () => {
  const u = load();
  u.ctx.cS();
  u.ctx.cM(120); u.ctx.cN(); u.ctx.cM(60); u.ctx.cN(); u.ctx.cM(90); u.ctx.cN();
  u.clearSent();
  u.ctx.cSv();
  u.advance(1000);
  assert.strictEqual(count(u, /^\$SET:/), 0, JSON.stringify(u.sent));
  assert.ok(/min/i.test(toast(u)), toast(u));
});

test('ESC slider range follows $CFG (1500..XSP)', () => {
  const u = load();
  u.rx('$CFG:MSP=1550,XSP=1670,BSP=1450,MNP=60,XNP=120,NTP=90');
  assert.strictEqual(String(u.el('eS').max), '1670');
  assert.strictEqual(String(u.el('eS').min), '1500');
  assert.strictEqual(u.el('eM').textContent, '1550');
});

test('ESC apply: $STOP -> $SET:MSP -> $SAVE with $ACK checks', () => {
  const u = load();
  u.el('eS').value = '1560';
  u.clearSent();
  u.ctx.eA();
  step(u, '$STOP', '$ACK');
  step(u, '$SET:MSP=1560', '$ACK');
  step(u, '$SAVE', '$ACK');
  assert.ok(/saved/i.test(toast(u)), toast(u));
  assert.strictEqual(u.el('eM').textContent, '1560');
});

test('car stop ($STS:STOP) locks manual drive in the UI without sending $DRV', () => {
  const u = load();
  u.el('dE').checked = true;
  u.ctx.dT(true);
  u.ctx.dO();
  u.advance(500);
  u.clearSent();
  u.rx('$STS:STOP');
  u.advance(1000);
  assert.strictEqual(u.el('dE').checked, false);
  assert.strictEqual(u.el('dL').textContent, 'LOCKED');
  assert.strictEqual(count(u, /^\$DRV/), 0, JSON.stringify(u.sent));
});

test('no $TRK commands (the car has no track learning)', () => {
  const src = fs.readFileSync(path.join(__dirname, '../../main/web_ui.cpp'), 'utf8');
  assert.ok(!/\$TRK/.test(src));
});

/* $CFG carrying every settable key of the generated table at its lower limit,
 * plus the read-only tail the car appends. */
function fullCfg(u) {
  const kv = [];
  for (const [, params] of u.ctx.SP) for (const [k, , lo] of params) kv.push(k + '=' + lo);
  return '$CFG:' + kv.join(',') + ',IMU=1,DBG=1,SNS=6,SMX=2000,FWV=2.0.14 (abc1234) dev';
}

test('settings panel shows every $SET key of the shared table with its range', () => {
  const u = load();
  const keys = u.ctx.SP.flatMap(g => g[1].map(p => p[0]));
  assert.strictEqual(keys.length, 50);
  for (const k of ['WDT', 'WMT', 'WST', 'BSM', 'BPS', 'BFS', 'BFM']) assert.ok(keys.includes(k), k);
  u.rx(fullCfg(u));
  for (const [, params] of u.ctx.SP) {
    for (const [k, t, lo, hi] of params) {
      const inp = u.els['p_' + k];
      assert.ok(inp, 'no input for ' + k);
      assert.strictEqual(inp.disabled, false, k);
      if (t === 'b') { assert.strictEqual(inp.type, 'checkbox', k); continue; }
      assert.strictEqual(inp.type, 'number', k);
      assert.strictEqual(String(inp.min), String(lo), k + ' min');
      assert.strictEqual(String(inp.max), String(hi), k + ' max');
      assert.strictEqual(String(inp.step), t === 'f' ? 'any' : '1', k + ' step');
    }
  }
  assert.ok(/-10000/.test(u.ctx.TT.WST) && /10000/.test(u.ctx.TT.WST), u.ctx.TT.WST);
});

test('read-only $CFG keys are shown disabled and never written', () => {
  const u = load();
  u.rx(fullCfg(u));
  for (const k of ['IMU', 'DBG', 'SNS', 'SMX', 'FWV']) {
    assert.ok(u.els['p_' + k], 'no input for ' + k);
    assert.strictEqual(u.els['p_' + k].disabled, true, k);
  }
  u.els.p_FWV.value = '9.9.9';
  u.clearSent();
  u.ctx.wP();
  assert.strictEqual(count(u, /^\$SET:/), 0, JSON.stringify(u.sent));
});

test('Write sends only changed keys, including the formerly hidden ones', () => {
  const u = load();
  u.rx(fullCfg(u));
  u.els.p_WST.value = '-15';
  u.els.p_BFS.value = '1.5';
  u.els.p_RCW.checked = true;
  u.clearSent();
  u.ctx.wP();
  assert.deepStrictEqual(u.sent, ['$SET:RCW=1,WST=-15,BFS=1.5']);
});

/* Track Map: points only from the 90 deg side sensors, never invalid readings.
 * Firmware order: [Hard-Right, Front-Right, Right, Left, Front-Left, Hard-Left]. */
function mapFrames(u, s6) {
  const f = (t, s) => u.rx([t, ...s, 0, 0.5, 0.5, 0, 0].join(','));
  f(1000, [9999, 9999, 9999, 9999, 9999, 9999]); /* first frame only seeds the clock */
  f(1040, s6);
  return Array.from(u.ctx.wl, a => a.length);
}

test('map: 90 and 45 deg side sensors plotted by default, front sensors ignored', () => {
  const u = load();
  assert.deepStrictEqual(mapFrames(u, [500, 500, 500, 500, 500, 500]), [1, 0, 1, 1, 0, 1]);
});

test('map: 9999, 0, 8190, 8191, <20 and >=2000 mm are never plotted', () => {
  for (const bad of [9999, 0, 8190, 8191, 19, 2000, 2500, -5]) {
    const u = load();
    assert.deepStrictEqual(mapFrames(u, [bad, 500, bad, bad, 500, bad]), [0, 0, 0, 0, 0, 0], 'value ' + bad);
  }
  const u = load();
  assert.deepStrictEqual(mapFrames(u, [20, 500, 500, 500, 500, 1999]), [1, 0, 1, 1, 0, 1], 'range edges are valid');
});

test('map: all-sensors toggle adds valid front points, still drops invalid ones', () => {
  const u = load();
  u.ctx.mAs(true);
  assert.deepStrictEqual(mapFrames(u, [500, 400, 600, 0, 700, 8190]), [1, 1, 1, 0, 1, 0]);
  u.ctx.mAs(false);
  assert.deepStrictEqual(Array.from(u.ctx.wl, a => a.length), [0, 0, 0, 0, 0, 0], 'toggle clears old points');
  assert.deepStrictEqual(mapFrames(u, [500, 500, 500, 500, 500, 500]), [1, 0, 1, 1, 0, 1]);
});

test('map: wall points land at the exact side positions (hard-right -y, hard-left +y)', () => {
  const near = (p, e) => assert.ok(Math.abs(p[0] - e[0]) < 1e-6 && Math.abs(p[1] - e[1]) < 1e-6,
    JSON.stringify(p) + ' vs ' + JSON.stringify(e));
  const u = load();
  mapFrames(u, [1000, 9999, 9999, 9999, 9999, 1000]);
  const x = u.ctx.mx, y = u.ctx.my;
  assert.strictEqual(u.ctx.mh, 0);
  near(u.ctx.wl[0][0], [x + 0.253, y - 0.12 - 1.0]);
  near(u.ctx.wl[5][0], [x + 0.253, y + 0.12 + 1.0]);
});

test('map: 45 deg sensors land at the exact point (Right-45 -y side, Left-45 +y side)', () => {
  const near = (p, e) => assert.ok(Math.abs(p[0] - e[0]) < 1e-6 && Math.abs(p[1] - e[1]) < 1e-6,
    JSON.stringify(p) + ' vs ' + JSON.stringify(e));
  const u = load();
  mapFrames(u, [9999, 9999, 1000, 1000, 9999, 9999]);
  const x = u.ctx.mx, y = u.ctx.my, c = Math.SQRT1_2;
  near(u.ctx.wl[2][0], [x + 0.253 + c, y - 0.09 - c]);
  near(u.ctx.wl[3][0], [x + 0.253 + c, y + 0.09 + c]);
});

test('map: 4-sensor layout plots only its two outer 45 deg sensors by default', () => {
  const u = load();
  const f = (t, s) => u.rx([t, ...s, 0, 0.5, 0.5, 0, 0].join(','));
  f(1000, [9999, 9999, 9999, 9999]);
  f(1040, [500, 500, 500, 500]);
  assert.strictEqual(u.ctx.sn, 4);
  assert.deepStrictEqual(Array.from(u.ctx.wl, a => a.length), [1, 0, 0, 1]);
});

test('map: "All sensors" choice is persisted in localStorage', () => {
  const u = load();
  const saved = {};
  u.ctx.localStorage.setItem = (k, v) => { saved[k] = v; };
  u.ctx.mAs(true);
  assert.deepStrictEqual(saved, { mapAll: '1' });
});

test('header shows the ESP bridge version from the WS hello line', () => {
  const u = load();
  /* precondition: the badge ships hidden and empty (harness does not parse HTML) */
  assert.ok(/id="espV"[^>]*class="hid"/.test(fs.readFileSync(path.join(__dirname, '../../main/web_ui.cpp'), 'utf8')));
  assert.strictEqual(u.el('espV').textContent, '');
  u.el('espV').classList.add('hid');
  u.rx('# Umbreon WiFi Bridge \u2014 connected, ESP=1.0.3 (abc1234) dev+dirty');
  assert.strictEqual(u.el('espV').textContent, 'ESP 1.0.3');
  assert.ok(u.el('espV').title.includes('1.0.3 (abc1234) dev+dirty'), u.el('espV').title);
  assert.ok(!/hid/.test(u.el('espV').className));
});

test('header ESP version follows #ESPVER reply and is separate from the car FW', () => {
  const u = load();
  u.rx('$BOOT:FW=2.0.27 (7035b65)');
  u.rx('#ESPVER:1.2.0 (def5678) dev');
  assert.strictEqual(u.el('espV').textContent, 'ESP 1.2.0');
  assert.ok(u.el('fwV').textContent.indexOf('2.0.27') >= 0, u.el('fwV').textContent);
});

test('ESP heap suffix is split from the version and shown in the tooltip', () => {
  const u = load();
  u.rx('# Umbreon WiFi Bridge \u2014 connected, ESP=1.1.0 (abc1234) dev heap=23456/19000');
  assert.strictEqual(u.el('espV').textContent, 'ESP 1.1.0');
  assert.ok(u.el('espV').title.includes('heap free 23456 min 19000'), u.el('espV').title);
  assert.ok(!u.el('espV').title.includes('heap='), u.el('espV').title);
  u.rx('#ESPVER:1.1.0 (abc1234) dev heap=20000/18000');
  assert.ok(u.el('espV').title.includes('free 20000 min 18000'), u.el('espV').title);
});

test('ESP version line in the #WIFISTATUS block is shown and not sent to the car', () => {
  const u = load();
  u.rx('# ESP: 1.0.0 (abc1234) dev');
  assert.strictEqual(u.el('espV').textContent, 'ESP 1.0.0');
  assert.strictEqual(u.sent.length, 0);
});

test('generated table in web_ui.cpp is up to date with settings_params.def', () => {
  const r = require('child_process').spawnSync('python3',
    [path.join(__dirname, '../../../tools/gen_settings.py'), '--check'], { encoding: 'utf8' });
  assert.strictEqual(r.status, 0, r.stderr);
});

let failed = 0;
for (const [name, fn] of tests) {
  try { fn(); console.log('PASS ' + name); } catch (e) { failed++; console.log('FAIL ' + name + '\n     ' + e.message.split('\n')[0]); }
}
console.log(`${tests.length - failed}/${tests.length} web UI tests passed`);
process.exit(failed ? 1 : 0);
