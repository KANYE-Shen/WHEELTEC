export function connectRobot(onUpdate) {
  let socket;
  let reconnectTimer;
  let closed = false;
  let cameraUrl = null;
  let mapBitmap = null;

  const connect = () => {
    if (closed) return;
    let mapRevision = 0;
    const protocol = location.protocol === 'https:' ? 'wss' : 'ws';
    socket = new WebSocket(`${protocol}://${location.host}/ws`);
    socket.binaryType = 'arraybuffer';
    socket.onopen = () => onUpdate({ connected: true });
    socket.onclose = () => {
      if (closed) return;
      mapBitmap?.close();
      mapBitmap = null;
      if (cameraUrl) URL.revokeObjectURL(cameraUrl);
      cameraUrl = null;
      onUpdate({ connected: false, map: null, telemetry: null, cameraUrl: null });
      if (!closed) reconnectTimer = setTimeout(connect, 1400);
    };
    socket.onerror = () => socket.close();
    socket.onmessage = async ({ data, target }) => {
      if (closed || target !== socket) return;
      if (typeof data === 'string') {
        const msg = JSON.parse(data);
        if (msg.error || msg.snapshot || msg.switched) {
          const modeLabel = msg.switched?.mode === 'mapping' ? '建图模式' : '定位导航模式';
          const text = msg.error || (msg.snapshot ? '已保存飞行快照：' + msg.snapshot : '已切换至' + modeLabel);
          onUpdate({ notice: text });
        } else if (msg.map_ready === false) {
          // The server confirms a reset or switch for every viewer. Discard late PNGs.
          mapRevision = Math.max(mapRevision, msg.map_rev);
          mapBitmap?.close();
          mapBitmap = null;
          onUpdate({ telemetry: msg, map: null });
        } else onUpdate({ telemetry: msg });
        return;
      }
      if (!(data instanceof ArrayBuffer) || data.byteLength < 2) return;
      const view = new DataView(data);
      if (view.getUint8(0) === 1 && data.byteLength > 29) {
        const revision = view.getUint32(1, true);
        if (revision <= mapRevision) return;
        const bitmap = await createImageBitmap(new Blob([data.slice(29)], { type: 'image/png' }));
        if (closed || target !== socket || target.readyState !== WebSocket.OPEN || revision <= mapRevision) { bitmap.close(); return; }
        mapRevision = revision;
        mapBitmap?.close();
        mapBitmap = bitmap;
        onUpdate({ map: {
          revision,
          width: view.getUint32(5, true),
          height: view.getUint32(9, true),
          resolution: view.getFloat32(13, true),
          origin: [view.getFloat32(17, true), view.getFloat32(21, true), view.getFloat32(25, true)],
          bitmap
        } });
      } else if (view.getUint8(0) === 2) {
        if (cameraUrl) URL.revokeObjectURL(cameraUrl);
        cameraUrl = URL.createObjectURL(new Blob([data.slice(1)], { type: 'image/jpeg' }));
        onUpdate({ cameraUrl });
      }
    };
  };

  connect();
  return {
    send(message) {
      if (socket?.readyState !== WebSocket.OPEN) return false;
      if (message.type === 'camera' && !message.enabled) {
        if (cameraUrl) URL.revokeObjectURL(cameraUrl);
        cameraUrl = null;
        onUpdate({cameraUrl});
      }
      socket.send(JSON.stringify(message));
      return true;
    },
    close() {
      closed = true;
      clearTimeout(reconnectTimer);
      socket?.close();
      mapBitmap?.close();
      mapBitmap = null;
      if (cameraUrl) URL.revokeObjectURL(cameraUrl);
    }
  };
}
