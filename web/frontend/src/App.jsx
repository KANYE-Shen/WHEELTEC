import { useEffect, useRef, useState } from 'react';
import { OctagonAlert, Camera, CircleStop, Compass, HardDriveDownload, Map, Navigation,
  ScanLine, Save, Gamepad2, Wifi, WifiOff, X } from 'lucide-react';
import MapCanvas from './MapCanvas.jsx';
import { connectRobot } from './wsClient.js';

const directions = { w: 'Forward', a: 'Left', s: 'Reverse', d: 'Right' };
const metric = n => Number.isFinite(n) ? n.toFixed(2) + ' m' : '—';

function Teleop({ send, enabled }) {
  const held = useRef(new Set());
  const [pressed, setPressed] = useState([]);
  const [fast, setFast] = useState(true);
  const speed = fast ? { vx: .45, wz: 1.20 } : { vx: .25, wz: .70 };
  const speedRef = useRef(speed);
  speedRef.current = speed;
  function transmit() {
    const has = key => Number(held.current.has(key));
    const { vx, wz } = speedRef.current;
    send.current({ type: 'teleop', vx: vx * (has('w') - has('s')), wz: wz * (has('a') - has('d')) });
  }
  function change(key, down) {
    const keys = held.current;
    if (!enabled || keys.has(key) === down) return;
    if (down) keys.add(key); else keys.delete(key);
    setPressed([...keys]);
    transmit();
  }
  useEffect(() => {
    function release() {
      if (held.current.size) {
        held.current.clear();
        setPressed([]);
        transmit();
      }
    }
    if (!enabled) { release(); return; }
    function press(e) {
      if (!e.repeat && !e.ctrlKey && !e.altKey && !e.metaKey && directions[e.key.toLowerCase()])
        change(e.key.toLowerCase(), true);
    }
    const lift = e => change(e.key.toLowerCase(), false);
    const interval = setInterval(() => { if (held.current.size) transmit(); }, 100);
    window.addEventListener('keydown', press);
    window.addEventListener('keyup', lift);
    window.addEventListener('blur', release);
    return () => {
      clearInterval(interval);
      window.removeEventListener('keydown', press);
      window.removeEventListener('keyup', lift);
      window.removeEventListener('blur', release);
      release();
    };
  }, [enabled]);
  return <section className="drive">
    <div><h2><Gamepad2/>Manual drive</h2><p>Hold to move</p>
      <small>{speed.vx.toFixed(2)} m/s · {speed.wz.toFixed(2)} rad/s</small>
      <div><button className="speed-btn" type="button" onClick={() => setFast(v => !v)}>
        {fast ? 'Fast (0.45)' : 'Slow (0.25)'}
      </button></div></div>
    <div className="pad">{Object.entries(directions).map(([key,label]) =>
      <button key={key} title={label} aria-label={label} disabled={!enabled} aria-pressed={pressed.includes(key)}
        onPointerDown={e => { e.currentTarget.setPointerCapture(e.pointerId); change(key,true); }}
        onLostPointerCapture={() => change(key,false)}>{key.toUpperCase()}</button>)}</div>
  </section>;
}

export default function App() {
  const [session, update] = useState({});
  const [maps, setMaps] = useState([]);
  const [tool, setTool] = useState('navigate');
  const [camera, setCamera] = useState(false);
  const [notice, setNotice] = useState('');
  const send = useRef(() => false);
  const { connected, telemetry: t, map, cameraUrl } = session;
  const ready = connected && !!t;
  const mode = t?.mode;
  const mapping = t?.mode === 'mapping';
  const enabled = ready && !t.estop;
  const nav = t?.nav || {};
  const explore = t?.explore || {};
  const coverage = Math.round((explore.astra_coverage_ratio || 0) * 100);
  const selected = mapping || !enabled ? 'pan' : tool;
  useEffect(() => {
    const connection = connectRobot(patch => {
      if (patch.notice) return setNotice(patch.notice);
      if (patch.connected === false) setCamera(false);
      update(old => ({ ...old, ...patch }));
    });
    send.current = connection.send;
    return connection.close;
  }, []);
  useEffect(() => {
    let live = true;
    async function refresh() {
      try {
        const response = await fetch('/api/maps');
        if (response.ok) {
          const result = await response.json();
          if (live) setMaps(result.maps || []);
        }
      } catch { /* Keep the console available during bridge reconnects. */ }
    }
    refresh();
    const timer = setInterval(refresh, 5000);
    return () => { live = false; clearInterval(timer); };
  }, [connected, mode, explore.saved_prefix]);
  useEffect(() => {
    if (!notice) return;
    const id = setTimeout(() => setNotice(''), 4500);
    return () => clearTimeout(id);
  }, [notice]);
  const command = (type, values={}) => send.current({type, ...values});
  const toggleStop = () => command('estop', {engaged: !t?.estop});
  useEffect(() => {
    function space(e) {
      if (e.code !== 'Space') return;
      e.preventDefault();
      if (!e.repeat && ready) toggleStop();
    }
    window.addEventListener('keydown', space);
    return () => window.removeEventListener('keydown', space);
  }, [ready, t?.estop]);
  function toggleCamera() {
    if (command('camera', {enabled: !camera})) setCamera(!camera);
  }
  function target(kind, x, y, yaw) {
    if (!enabled || mapping || selected !== kind) return;
    command(kind === 'navigate' ? 'goal' : 'initialpose', {x, y, yaw});
    setTool('navigate');
  }
  return <main>
    <header>
      <div className="brand"><Compass size={28}/> WHEELTEC <span>mini_4wd</span></div>
      <div className={ready ? 'connected' : ''}>{ready ? <Wifi size={17}/> : <WifiOff size={17}/>}
        {ready ? (mapping ? 'Mapping' : 'Localization') : 'Reconnecting'}</div>
      <button className="estop" aria-pressed={!!t?.estop} onClick={toggleStop} disabled={!ready}>
        <OctagonAlert size={20}/>{t?.estop ? 'Release E-STOP' : 'E-STOP'} <kbd>Space</kbd>
      </button>
    </header>
    <div className="workspace">
      <div className="viewport">
        <MapCanvas map={map} telemetry={t} tool={selected} onTool={setTool} onTarget={target} />
        {camera && <div className="pip"><div>Astra RGB<button onClick={toggleCamera} aria-label="Close camera"><X size={16}/></button></div>
          {cameraUrl ? <img src={cameraUrl} alt="Astra live view"/> : <p>Waiting for camera…</p>}</div>}
        <footer><span>X <b>{metric(t?.pose?.[0])}</b></span><span>Y <b>{metric(t?.pose?.[1])}</b></span>
          <span>Yaw <b>{t?.pose ? Math.round(t.pose[2]*180/Math.PI)+'°' : '—'}</b></span>
          <span className="hint">{selected === 'pan' ? 'Drag to pan' : 'Drag to set position and heading'}</span></footer>
      </div>
      <aside>
        <section className={ready && mapping ? 'active' : ''}>
          <h2><Map/>Auto-map <label>{explore.state || 'Stage 1'}</label></h2>
          <div className="row">Astra coverage <b>{mapping ? coverage+'%' : '—'}</b></div>
          <progress max="100" value={coverage}/>
          <div className="row"><span>Frontiers <b>{explore.frontier_count ?? '—'}</b></span><span>Gaze sweeps <b>{explore.gaze_count ?? '—'}</b></span></div>
          <div className="actions"><button className="accent" disabled={!enabled || !mapping} onClick={() => command('explore',{action:'start'})}><ScanLine size={16}/>Start auto-map</button>
            <button disabled={!ready || !mapping} onClick={() => command('explore',{action:'stop'})}>Stop</button>
            <button title="Save map" aria-label="Save map" disabled={!ready || !mapping} onClick={() => command('explore',{action:'save_map'})}><Save size={16}/></button></div>
          {ready && t?.can_switch_mode && !mapping && <button className="save-map" onClick={() => command('switch_mode', {mode: 'mapping'})}>Switch to Stage 1 Mapping</button>}
          {explore.saved_prefix && <p>Saved: {explore.saved_prefix}</p>}
        </section>
        <section className={ready && !mapping ? 'active' : ''}>
          <h2><Navigation/>Navigate <label>{ready && !mapping ? nav.status : 'Stage 2'}</label></h2>
          <div className="row">Distance remaining <b>{nav.status === 'NAVIGATING' ? metric(nav.distance_remaining) : '—'}</b></div>
          <button disabled={!ready || nav.status !== 'NAVIGATING'} onClick={() => command('cancel')}><CircleStop size={16}/>Cancel goal</button>
          {maps.length > 0 && <div className="map-list">{maps.slice(-4).reverse().map(name => {
            const active = !mapping && t?.active_map === name;
            return <div className="map-item" key={name}><span>{name}</span>
              {t?.can_switch_mode && <button className={active ? 'active' : ''} disabled={!ready}
                onClick={() => command('switch_mode', {mode: 'localization', map_name: name})}>
                {active ? 'Active' : 'Navigate'}
              </button>}</div>;
          })}</div>}
        </section>
        <Teleop send={send} enabled={enabled}/>
        <section>
          <button onClick={toggleCamera} disabled={!ready} aria-pressed={camera}><Camera size={17}/>Camera <span className="switch"/></button>
          <button onClick={() => command('snapshot')} disabled={!ready}><HardDriveDownload size={17}/>Save flight snapshot</button>
          <small>Last 60 s · {t?.recorder?.samples ?? 0} samples</small>
        </section>
      </aside>
    </div>
    {notice && <output role="status">{notice}</output>}
  </main>;
}
