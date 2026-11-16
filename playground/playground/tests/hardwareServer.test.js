import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'node:http';
import { once, on } from 'node:events';
import { WebSocket } from 'ws';
import { attachHardwareServer } from '../hardwareServer.js';

test('hardware websocket rejects foreign origins, polls six read-only, excludes second controller', async t => {
  const calls = []; const http = createServer();
  const bridge = attachHardwareServer(http, { pollMs: 20, ioFactory: () => ({
    close() {}, async call(op) { calls.push(op); if (op === 'read') return Array.from({ length: 6 }, (_, i) => ({ id: i + 1, position: 2048 + i, voltage: 6.7, status: 0, torque: 0 })); return true; },
  }) });
  await new Promise(resolve => http.listen(0, '127.0.0.1', resolve));
  t.after(async () => { bridge.close(); await new Promise(resolve => http.close(resolve)); });
  const host = `127.0.0.1:${http.address().port}`;
  const bad = new WebSocket(`ws://${host}/hardware-ws`, { origin: 'https://foreign.example' });
  bad.on('error', () => {}); const [, response] = await once(bad, 'unexpected-response');
  assert.equal(response.statusCode, 403); bad.terminate();
  async function client() {
    const ws = new WebSocket(`ws://${host}/hardware-ws`, { origin: `http://${host}` });
    const messages = on(ws, 'message'); await once(ws, 'open');
    const next = async () => JSON.parse((await messages.next()).value[0].toString());
    const until = async predicate => { for (let i = 0; i < 100; i++) { const value = await next(); if (predicate(value)) return value; } throw new Error('no message'); };
    await next(); return { ws, until };
  }
  const a = await client(); a.ws.send(JSON.stringify({ id: 1, op: 'connect' }));
  assert.equal((await a.until(m => m.type === 'result')).ok, true);
  const state = await a.until(m => m.type === 'state' && m.connected);
  assert.equal(state.samples.length, 6); assert.equal(state.armed, null);
  const b = await client(); b.ws.send(JSON.stringify({ id: 2, op: 'arm', args: { id: 1, supported: true } }));
  assert.equal((await b.until(m => m.type === 'result')).ok, false);
  assert.ok(calls.every(op => ['connect', 'read'].includes(op)));
  a.ws.terminate(); b.ws.terminate();
});

test('a user command waits for the current read and takes priority over subsequent polls', async t => {
  const http = createServer(); let reads = 0; let transactions = 0; let maximumConcurrent = 0; const operations = [];
  let unblockRead; const blocked = new Promise(resolve => { unblockRead = resolve; });
  let readStarted; const started = new Promise(resolve => { readStarted = resolve; });
  const bridge = attachHardwareServer(http, { pollMs: 5, ioFactory: () => ({ close() {}, async call(op) {
    operations.push(op); transactions++; maximumConcurrent = Math.max(maximumConcurrent, transactions);
    try {
      if (op === 'read') {
        if (++reads === 2) { readStarted(); await blocked; }
        return Array.from({ length: 6 }, (_, i) => ({ id: i + 1, position: 2048, voltage: 6.7, status: 0, torque: 0 }));
      }
      return true;
    } finally { transactions--; }
  } }) });
  await new Promise(resolve => http.listen(0, '127.0.0.1', resolve));
  t.after(async () => { unblockRead(); bridge.close(); await new Promise(resolve => http.close(resolve)); });
  const host = `127.0.0.1:${http.address().port}`;
  const ws = new WebSocket(`ws://${host}/hardware-ws`, { origin: `http://${host}` });
  const messages = on(ws, 'message'); await once(ws, 'open');
  const result = async id => { for (;;) { const m = JSON.parse((await messages.next()).value[0].toString()); if (m.type === 'result' && m.id === id) return m; } };
  ws.send(JSON.stringify({ id: 1, op: 'connect' })); assert.equal((await result(1)).ok, true);
  await started;
  ws.send(JSON.stringify({ id: 2, op: 'release', args: { supported: true } }));
  await new Promise(resolve => setTimeout(resolve, 15));
  assert.equal(operations.includes('release'), false);
  unblockRead(); assert.equal((await result(2)).ok, true);
  assert.equal(operations[3], 'release'); assert.equal(maximumConcurrent, 1);
  ws.terminate();
});
