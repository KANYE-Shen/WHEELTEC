import { useEffect, useLayoutEffect, useRef, useState } from 'react';
import { Crosshair, Layers, LocateFixed, Move, Navigation, ScanEye, ZoomIn, ZoomOut } from 'lucide-react';

const FOOTPRINT = [[-.150, -.118], [-.150, .119], [.146, .119], [.146, -.118]];

export default function MapCanvas({ map, mask, send, telemetry, tool, onTool, onTarget }) {
  const canvasRef = useRef(null);
  const view = useRef({ width: 1, height: 1, zoom: 1, panX: 0, panY: 0, scale: 1 });
  const drag = useRef(null);
  const [preview, setPreview] = useState(null);
  const [showMask, setShowMask] = useState(false);
  const mapping = telemetry?.mode === 'mapping';
  const stats = telemetry?.explore;
  const active = mapping && showMask;
  const overlay = active && map && mask?.revision === map.revision &&
    mask.clearance === Math.fround(stats?.clearance_m) && mask.stop === Math.fround(stats?.stop_m)
    ? mask.bitmap : null;
  useEffect(() => {
    if (!active) return;
    send({ type: 'clearance', enabled: true });
    return () => send({ type: 'clearance', enabled: false });
  }, [active, send]);
  const [viewRevision, resized] = useState(0);

  useLayoutEffect(() => {
    const canvas = canvasRef.current;
    const observer = new ResizeObserver(([entry]) => {
      view.current.width = entry.contentRect.width;
      view.current.height = entry.contentRect.height;
      resized(value => value + 1);
    });
    observer.observe(canvas);
    return () => observer.disconnect();
  }, []);

  useEffect(() => {
    if (!map?.bitmap) {
      drag.current = null;
      setPreview(null);
      return;
    }
    view.current.zoom = 1;
    view.current.panX = 0;
    view.current.panY = 0;
    resized(value => value + 1);
  }, [!!map?.bitmap]);

  const localToScreen = (x, y) => {
    const v = view.current;
    const [ox, oy, yaw] = map.origin;
    const dx = x - ox;
    const dy = y - oy;
    const lx = Math.cos(yaw) * dx + Math.sin(yaw) * dy;
    const ly = -Math.sin(yaw) * dx + Math.cos(yaw) * dy;
    return [v.width / 2 + v.panX + (lx - map.width * map.resolution / 2) * v.scale,
      v.height / 2 + v.panY - (ly - map.height * map.resolution / 2) * v.scale];
  };

  const screenToLocal = (sx, sy) => {
    const v = view.current;
    const [ox, oy, yaw] = map.origin;
    const lx = (sx - v.width / 2 - v.panX) / v.scale + map.width * map.resolution / 2;
    const ly = -(sy - v.height / 2 - v.panY) / v.scale + map.height * map.resolution / 2;
    return [ox + Math.cos(yaw) * lx - Math.sin(yaw) * ly,
      oy + Math.sin(yaw) * lx + Math.cos(yaw) * ly];
  };

  useEffect(() => {
    const canvas = canvasRef.current;
    const ctx = canvas.getContext('2d');
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const { width, height } = view.current;
    canvas.width = Math.round(width * dpr);
    canvas.height = Math.round(height * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, width, height);
    ctx.fillStyle = '#111718';
    ctx.fillRect(0, 0, width, height);
    if (!map?.bitmap) return;

    const v = view.current;
    v.scale = Math.max(.01, Math.min((width - 48) / (map.width * map.resolution),
      (height - 48) / (map.height * map.resolution))) * v.zoom;
    ctx.save();
    ctx.translate(width / 2 + v.panX, height / 2 + v.panY);
    ctx.scale(v.scale * map.resolution, -v.scale * map.resolution);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(map.bitmap, -map.width / 2, -map.height / 2, map.width, map.height);
    if (overlay) ctx.drawImage(overlay, -map.width / 2, -map.height / 2, map.width, map.height);
    ctx.restore();

    const path = telemetry?.plan || [];
    if (path.length > 1) {
      ctx.beginPath();
      path.forEach(([x, y], index) => {
        const [sx, sy] = localToScreen(x, y);
        if (index) ctx.lineTo(sx, sy); else ctx.moveTo(sx, sy);
      });
      ctx.strokeStyle = '#8bd18d';
      ctx.lineWidth = 2.5;
      ctx.lineJoin = 'round';
      ctx.stroke();
    }

    const gaze = telemetry?.gaze;
    if (gaze?.length >= 5) {
      const [x, y, yaw, fov, range] = gaze;
      const halfAngle = fov / 2;
      const center = localToScreen(x, y);
      ctx.beginPath();
      for (let i = 0; i <= 28; i++) {
        const angle = yaw - halfAngle + (2 * halfAngle * i / 28);
        const [sx, sy] = localToScreen(x + range * Math.cos(angle), y + range * Math.sin(angle));
        if (i) ctx.lineTo(sx, sy); else ctx.moveTo(sx, sy);
      }
      ctx.lineTo(...center);
      ctx.closePath();
      ctx.fillStyle = 'rgba(42, 190, 194, .12)';
      ctx.fill();
      ctx.strokeStyle = 'rgba(73, 216, 217, .66)';
      ctx.lineWidth = 1.3;
      ctx.stroke();
    }

    const goal = telemetry?.nav?.goal;
    if (goal) {
      const [x, y] = localToScreen(goal[0], goal[1]);
      ctx.beginPath(); ctx.arc(x, y, 8, 0, Math.PI * 2);
      ctx.strokeStyle = '#f2ae57'; ctx.lineWidth = 2; ctx.stroke();
      ctx.beginPath(); ctx.moveTo(x - 12, y); ctx.lineTo(x + 12, y);
      ctx.moveTo(x, y - 12); ctx.lineTo(x, y + 12); ctx.stroke();
    }

    const pose = telemetry?.pose;
    if (pose?.length >= 3) {
      const [x, y, yaw] = pose;
      const corners = FOOTPRINT.map(([fx, fy]) => localToScreen(
        x + fx * Math.cos(yaw) - fy * Math.sin(yaw),
        y + fx * Math.sin(yaw) + fy * Math.cos(yaw)));
      ctx.beginPath();
      corners.forEach(([sx, sy], index) => index ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy));
      ctx.closePath();
      ctx.fillStyle = 'rgba(231, 236, 226, .86)'; ctx.strokeStyle = '#161c1c'; ctx.lineWidth = 2;
      ctx.fill(); ctx.stroke();
      const [cx, cy] = localToScreen(x, y);
      const [hx, hy] = localToScreen(x + .23 * Math.cos(yaw), y + .23 * Math.sin(yaw));
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(hx, hy);
      ctx.strokeStyle = '#de704f'; ctx.lineWidth = 3; ctx.stroke();
    }

    if (preview) {
      const [sx, sy] = localToScreen(...preview.start);
      const [ex, ey] = localToScreen(...preview.end);
      ctx.beginPath(); ctx.moveTo(sx, sy); ctx.lineTo(ex, ey);
      ctx.strokeStyle = tool === 'navigate' ? '#e6a851' : '#54d2d0';
      ctx.lineWidth = 2; ctx.setLineDash([6, 4]); ctx.stroke(); ctx.setLineDash([]);
      ctx.beginPath(); ctx.arc(sx, sy, 6, 0, Math.PI * 2); ctx.fillStyle = ctx.strokeStyle; ctx.fill();
    }
  }, [map, overlay, telemetry, preview, tool, viewRevision]);

  const fit = () => {
    view.current.zoom = 1; view.current.panX = 0; view.current.panY = 0;
    resized(value => value + 1);
  };
  const zoom = factor => {
    view.current.zoom = Math.max(.5, Math.min(8, view.current.zoom * factor));
    resized(value => value + 1);
  };
  const pointerDown = event => {
    if (!map?.bitmap) return;
    const rect = event.currentTarget.getBoundingClientRect();
    const point = [event.clientX - rect.left, event.clientY - rect.top];
    drag.current = { point, startPan: [view.current.panX, view.current.panY], world: screenToLocal(...point) };
    event.currentTarget.setPointerCapture(event.pointerId);
    if (tool !== 'pan') setPreview({ start: drag.current.world, end: drag.current.world });
  };
  const pointerMove = event => {
    if (!drag.current) return;
    const rect = event.currentTarget.getBoundingClientRect();
    const point = [event.clientX - rect.left, event.clientY - rect.top];
    if (tool === 'pan') {
      view.current.panX = drag.current.startPan[0] + point[0] - drag.current.point[0];
      view.current.panY = drag.current.startPan[1] + point[1] - drag.current.point[1];
      resized(value => value + 1);
    } else setPreview(current => current && { ...current, end: screenToLocal(...point) });
  };
  const pointerUp = event => {
    if (!drag.current) return;
    const rect = event.currentTarget.getBoundingClientRect();
    const end = screenToLocal(event.clientX - rect.left, event.clientY - rect.top);
    const start = drag.current.world;
    if (tool !== 'pan') {
      const delta = Math.hypot(end[0] - start[0], end[1] - start[1]);
      const yaw = delta > .08 ? Math.atan2(end[1] - start[1], end[0] - start[0])
        : (telemetry?.pose?.[2] ?? 0);
      onTarget(tool, start[0], start[1], yaw);
    }
    drag.current = null;
    setPreview(null);
  };
  const names = [
    ['navigate', Navigation, '点选导航'],
    ['initialpose', LocateFixed, '初始位姿'],
    ['pan', Move, '平移地图']
  ];

  return <section className="map-shell" aria-label="机器人栅格地图">
    <div className="map-tools">
      <div className="toolset" role="group" aria-label="地图交互模式">
        {names.map(([name, Icon, label]) => <button key={name} className={tool === name ? 'tool active' : 'tool'}
          onClick={() => onTool(name)} aria-label={label} aria-pressed={tool === name} title={label}>
          <Icon size={17} /><span>{label}</span>
        </button>)}
      </div>
      <div className="map-actions">
        {mapping && <button className={'tool mask-toggle' + (active ? ' active' : '')}
          aria-pressed={active} title="显示探索器的通行与观察点净空，不改变规划参数"
          onClick={() => setShowMask(v => !v)}><Layers size={16}/>净空</button>}
        {telemetry?.nav?.status === 'NAVIGATING' && <span className="live-route"><ScanEye size={15} /> 实时路径规划中</span>}
        <button className="icon-button" aria-label="缩小地图" title="缩小地图" onClick={() => zoom(.8)}><ZoomOut size={18} /></button>
        <button className="icon-button" aria-label="放大地图" title="放大地图" onClick={() => zoom(1.25)}><ZoomIn size={18} /></button>
        <button className="icon-button" aria-label="适配窗口" title="适配窗口" onClick={fit}><Crosshair size={18} /></button>
      </div>
    </div>
    {active && map?.bitmap && <div className="mask-key">
      {overlay ? <>
        <strong>探索净空</strong>
        <span><i/>通行受限 &lt; {Math.round(mask.clearance * 100)} cm</span>
        <span><i/>选点受限 &lt; {Math.round(mask.stop * 100)} cm</span>
        {stats.candidate_count != null && <span>候选格 {stats.candidate_count}</span>}
      </> : '等待净空图层…'}
    </div>}
    <div className="map-stage">
      <canvas ref={canvasRef} onPointerDown={pointerDown} onPointerMove={pointerMove}
        onPointerUp={pointerUp} onPointerCancel={() => { drag.current = null; setPreview(null); }} onWheel={event => {
          event.preventDefault(); zoom(event.deltaY < 0 ? 1.12 : .89);
        }} aria-label="占用栅格地图画布" />
      {!map?.bitmap && <div className="map-empty"><div className="map-empty-mark"><Crosshair size={24} /></div>
        {telemetry?.mode === 'mapping' ? <>
          <strong>开机默认待命，避免误扫桌面</strong>
          <span>请将小车放到平地，再点<wbr/>「开始全自动建图」或「清空重绘」</span>
        </> : <><strong>等待地图数据…</strong><span>连接小车后自动加载当前实时地图</span></>}
      </div>}
      {map?.bitmap && <div className="map-coordinate">{map.width} × {map.height} 格 <i /> {map.resolution.toFixed(2)} m/格</div>}
    </div>
  </section>;
}
