'use strict';
/* Minimal browser fake to run the web UI script embedded in main/web_ui.cpp
 * under node: Proxy-based DOM elements, a scripted WebSocket and manual
 * timers. Used by test_web_ui.js. */
const fs = require('fs');
const path = require('path');
const vm = require('vm');

function extractScript() {
  const src = fs.readFileSync(path.join(__dirname, '../../main/web_ui.cpp'), 'utf8');
  const m = [...src.matchAll(/<script>([\s\S]*?)<\/script>/g)];
  if (!m.length) throw new Error('no <script> in web_ui.cpp');
  return m.map(x => x[1]).join('\n');
}

function makeElement(id, registry, tagName) {
  const classes = new Set();
  const listeners = {};
  let elId = id;
  let html = '';
  const descendants = el => el.children.flatMap(c => [c, ...descendants(c)]);
  const base = {
    tagName: tagName || '',
    get id() { return elId; },
    set id(v) { elId = v; if (registry) registry[v] = base; },
    get innerHTML() { return html; },
    set innerHTML(v) { html = v; if (v === '') base.children.length = 0; },
    textContent: '', value: '', checked: false, disabled: false,
    title: '', type: '', min: '', max: '', step: '', children: [],
    style: new Proxy({}, { get: (t, k) => (k in t ? t[k] : ''), set: (t, k, v) => ((t[k] = v), true) }),
    classList: {
      add: c => classes.add(c), remove: c => classes.delete(c),
      contains: c => classes.has(c),
      toggle: c => (classes.has(c) ? (classes.delete(c), false) : (classes.add(c), true)),
    },
    get className() { return [...classes].join(' '); },
    set className(v) { classes.clear(); String(v).split(/\s+/).filter(Boolean).forEach(c => classes.add(c)); },
    addEventListener: (ev, fn) => ((listeners[ev] = listeners[ev] || []).push(fn)),
    dispatch: (ev, arg) => (listeners[ev] || []).forEach(fn => fn(arg || { preventDefault() {}, pointerId: 1, clientX: 0, clientY: 0 })),
    appendChild: c => (base.children.push(c), c), removeChild() {}, insertBefore: c => c,
    setPointerCapture() {}, releasePointerCapture() {}, focus() {}, blur() {}, click() {},
    scrollTop: 0, scrollHeight: 0, clientHeight: 0, width: 200, height: 200,
    getBoundingClientRect: () => ({ left: 0, top: 0, width: 200, height: 200 }),
    getContext: () => new Proxy({}, { get: (t, k) => (k in t ? t[k] : () => ({ width: 0 })), set: (t, k, v) => ((t[k] = v), true) }),
    querySelector: () => makeElement('q'),
    /* Only what the settings panel uses: 'input' and 'input:not([disabled])'. */
    querySelectorAll: sel => (/^input/.test(sel)
      ? descendants(base).filter(e => e.tagName === 'input' &&
          !(/:not\(\[disabled\]\)/.test(sel) && e.disabled))
      : []),
    setAttribute() {}, getAttribute: () => null, remove() {},
  };
  return base;
}

function load() {
  const els = {};
  const sent = [];
  let now = 0, seq = 0;
  const timers = new Map();
  const addTimer = (fn, ms, every) => { const id = ++seq; timers.set(id, { fn, at: now + Math.max(0, ms | 0), every }); return id; };
  const document = {
    getElementById: id => (els[id] = els[id] || makeElement(id, els)),
    createElement: tag => makeElement('<' + tag + '>', els, tag),
    addEventListener() {}, body: makeElement('body'), documentElement: makeElement('html'),
    querySelector: () => makeElement('q'), querySelectorAll: () => [], hidden: false,
  };
  class FakeWS {
    constructor() { this.readyState = 1; FakeWS.last = this; setTimeout0(() => this.onopen && this.onopen()); }
    send(c) { sent.push(c); }
    close() {}
  }
  function setTimeout0(fn) { addTimer(fn, 0); }
  class FakeDate extends Date {
    constructor(...a) { if (a.length) super(...a); else super(1765400000000 + now); }
    static now() { return 1765400000000 + now; }
  }
  const ctx = {
    console, document, WebSocket: FakeWS, Math, JSON, Date: FakeDate,
    setTimeout: (fn, ms) => addTimer(fn, ms, 0), clearTimeout: id => timers.delete(id),
    setInterval: (fn, ms) => addTimer(fn, ms, ms || 1), clearInterval: id => timers.delete(id),
    location: { hostname: 'test', host: 'test', protocol: 'http:' },
    navigator: { clipboard: { writeText: () => Promise.resolve() } },
    localStorage: { getItem: () => null, setItem() {}, removeItem() {} },
    alert() {}, confirm: () => true, prompt: () => null,
    requestAnimationFrame: fn => addTimer(fn, 16, 0), parseInt, parseFloat, isNaN, isFinite,
    Blob: function () {}, URL: { createObjectURL: () => '', revokeObjectURL() {} },
    devicePixelRatio: 1, innerWidth: 1000, innerHeight: 800,
  };
  ctx.window = ctx;
  ctx.self = ctx;
  vm.createContext(ctx);
  vm.runInContext(extractScript(), ctx, { filename: 'web_ui.js' });
  const api = {
    ctx, els, sent, el: id => document.getElementById(id),
    advance(ms) {
      const end = now + ms;
      for (;;) {
        let next = null;
        for (const [id, t] of timers) if (t.at <= end && (!next || t.at < next[1].at)) next = [id, t];
        if (!next) break;
        const [id, t] = next;
        now = t.at;
        if (t.every) t.at = now + t.every; else timers.delete(id);
        t.fn();
      }
      now = end;
    },
    rx(line) { FakeWS.last.onmessage({ data: line }); },
    clearSent() { sent.length = 0; },
  };
  api.advance(0);
  return api;
}

module.exports = { load };
