import assert from 'node:assert/strict';
import test from 'node:test';
import { connectRobot } from '../src/wsClient.js';

function fixture(t) {
  let socket;
  globalThis.location = { protocol: 'http:', host: 'localhost' };
  globalThis.WebSocket = class {
    static OPEN = 1;
    readyState = 1;
    constructor() { socket = this; }
    send() {}
    close() { this.readyState = 3; this.onclose(); }
  };
  t.after(() => {
    delete globalThis.location;
    delete globalThis.WebSocket;
    delete globalThis.createImageBitmap;
  });
  const state = {};
  const client = connectRobot(patch => Object.assign(state, patch));
  t.after(client.close);
  const receive = data => socket.onmessage({ data, target: socket });
  function frame(rev, type = 1) {
    const frame = new ArrayBuffer(30);
    const header = new DataView(frame);
    header.setUint8(0, type);
    header.setUint32(1, rev, true);
    return receive(frame);
  }

  globalThis.createImageBitmap = async () => ({ close() { this.closed = true; } });
  return { state, client, receive, sendMap: frame, sendMask: rev => frame(rev, 3),
    disconnect: () => socket.close() };
}

test('only a confirmed reset can clear a map, including a frame still decoding', async t => {
  const { client, state, sendMap, receive } = fixture(t);
  await sendMap(1);
  assert.equal(state.map.revision, 1);
  client.send({type: 'reset_map'});
  await receive(JSON.stringify({error: 'SLAM unavailable'}));
  assert.equal(state.map.revision, 1);

  let finish;
  globalThis.createImageBitmap = () => new Promise(resolve => { finish = resolve; });
  const decoding = sendMap(2);
  await receive(JSON.stringify({map_rev: 2, map_ready: false}));
  assert.equal(state.map, null);
  let disposed = false;
  finish({close() { disposed = true; }});
  await decoding;
  assert.equal(disposed, true);
  assert.equal(state.map, null);

  globalThis.createImageBitmap = async () => ({close() {}});
  await sendMap(3);
  assert.equal(state.map.revision, 3);
});

test('reset preserves the mask on failure but discards it and pending decodes on confirmation', async t => {
  const { client, state, sendMap, sendMask, receive } = fixture(t);
  client.send({type: 'clearance', enabled: true});
  await sendMap(1);
  await sendMask(1);
  const original = state.mask.bitmap;
  client.send({type: 'reset_map'});
  await receive(JSON.stringify({error: 'SLAM unavailable'}));
  assert.equal(state.mask.bitmap, original);
  assert.ok(!original.closed);
  const decode = globalThis.createImageBitmap;
  let finish;
  globalThis.createImageBitmap = () => new Promise(resolve => { finish = resolve; });
  const pending = sendMask(1);
  await receive(JSON.stringify({map_rev: 1, map_ready: false}));
  assert.equal(state.mask, null);
  assert.equal(original.closed, true);
  const late = await decode();
  finish(late);
  await pending;
  assert.equal(late.closed, true);
  globalThis.createImageBitmap = decode;
  await sendMask(1);
  assert.equal(state.mask, null);
  await sendMap(2);
  await sendMask(2);
  assert.equal(state.mask.revision, 2);
});

test('a restarted server can reuse a revision without reusing the old bitmap', async t => {
  const { client, state, sendMap, sendMask, disconnect } = fixture(t);
  let reconnect;
  t.mock.method(globalThis, 'setTimeout', callback => { reconnect = callback; });
  client.send({type: 'clearance', enabled: true});
  await sendMap(1);
  await sendMask(1);
  const old = state.mask.bitmap;
  disconnect();
  assert.equal(old.closed, true);
  reconnect();
  await sendMap(1);
  assert.equal(state.mask, null);
  client.send({type: 'clearance', enabled: true});
  await sendMask(1);
  assert.notEqual(state.mask.bitmap, old);
  client.send({type: 'clearance', enabled: false});
  await sendMask(1);
  assert.equal(state.mask, null);
});

test('mask may decode first, but a stale threshold update cannot replace it', async t => {
  const { client, state, sendMap, sendMask } = fixture(t);
  client.send({type: 'clearance', enabled: true});
  const decode = globalThis.createImageBitmap;
  let finishMap, finishOld;
  globalThis.createImageBitmap = () => new Promise(resolve => { finishMap = resolve; });
  const map = sendMap(1);
  globalThis.createImageBitmap = () => new Promise(resolve => { finishOld = resolve; });
  const old = sendMask(1);
  globalThis.createImageBitmap = decode;
  await sendMask(1);
  const latest = state.mask.bitmap;
  const stale = await decode();
  finishOld(stale);
  finishMap(await decode());
  await Promise.all([map, old]);
  assert.equal(stale.closed, true);
  assert.equal(state.mask.bitmap, latest);
  assert.equal(state.mask.revision, state.map.revision);
});
