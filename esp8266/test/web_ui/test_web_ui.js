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

let failed = 0;
for (const [name, fn] of tests) {
  try { fn(); console.log('PASS ' + name); } catch (e) { failed++; console.log('FAIL ' + name + '\n     ' + e.message.split('\n')[0]); }
}
console.log(`${tests.length - failed}/${tests.length} web UI tests passed`);
process.exit(failed ? 1 : 0);
