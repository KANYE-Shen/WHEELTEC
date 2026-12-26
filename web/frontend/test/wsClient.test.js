import assert from 'node:assert/strict';
import test from 'node:test';
import { connectRobot } from '../src/wsClient.js';

test('only a confirmed reset can clear a map, including a frame still decoding', async t => {
  let socket;
  globalThis.location = { protocol: 'http:', host: 'localhost' };
  globalThis.WebSocket = class {
    static OPEN = 1;
    readyState = 1;
    constructor() { socket = this; }
    send() {}
    close() {}
  };
  t.after(() => {
    delete globalThis.location;
    delete globalThis.WebSocket;
    delete globalThis.createImageBitmap;
  });
  let state = {};
  const client = connectRobot(patch => { state = { ...state, ...patch }; });
  const receive = data => socket.onmessage({ data, target: socket });
  function sendMap(rev) {
    const frame = new ArrayBuffer(30);
    const header = new DataView(frame);
    header.setUint8(0, 1);
    header.setUint32(1, rev, true);
    return receive(frame);
  }

  globalThis.createImageBitmap = async () => ({ close() {} });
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
  client.close();
});
