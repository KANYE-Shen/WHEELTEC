import { useEffect, useLayoutEffect, useRef, useState } from 'react';
import { ShieldCheck, ChevronDown, ChevronUp, Terminal, OctagonAlert, Camera, CircleStop, Compass, HardDriveDownload, Map, Navigation,
  RotateCcw, ScanLine, Save, Gamepad2, TriangleAlert, Wifi, WifiOff, X } from 'lucide-react';
import MapCanvas from './MapCanvas.jsx';
import { connectRobot } from './wsClient.js';

const directions = { w: '前进 (W)', a: '左转 (A)', s: '后退 (S)', d: '右转 (D)' };
const metric = n => Number.isFinite(n) ? n.toFixed(2) + ' m' : '—';

const preflightChecks = [
  ['tf', 'TF 坐标树'], ['lidar', '激光雷达'], ['camera', 'Astra 深度相机'], ['nav2', 'Nav2 导航栈'],
  ['battery', '动力电池'], ['clock', '系统时钟'], ['disk', '存储空间'], ['dds', 'DDS 热点隔离'],
];

function Preflight({ telemetry: t, ready, send }) {
  const [healing, setHealing] = useState(false);
  const checks = t?.preflight?.checks;
  const voltage = t?.diagnostics?.battery_v;
  const battery = Number.isFinite(voltage) && { ok: voltage >= 10.8, detail: voltage.toFixed(1) + 'V' };
  useEffect(() => {
    if (!healing) return;
    const timer = setTimeout(() => setHealing(false), 6000);
    return () => clearTimeout(timer);
  }, [healing]);
  function heal() {
    send.current({ type: 'self_heal', client_ms: Date.now() });
    setHealing(true);
  }
  return <>
    <button className="preflight-btn" data-ok={!!t?.preflight?.ok} popovertarget="preflight" title="整备自检">
      <ShieldCheck size={17}/>{t?.preflight?.ready_label || '自检中…'}<ChevronDown size={14}/>
    </button>
    <section className="preflight-panel" id="preflight" popover="auto" aria-label="整备自检">
      <h2>整备自检</h2>
      <dl>{preflightChecks.map(([key, label]) => {
        const check = checks?.[key] ?? (key === 'battery' ? battery : null);
        return <div key={key} data-ok={check?.ok && !check.warn}>
          <dt>{label}</dt><dd>{check?.detail || '自检中…'}</dd>
        </div>;
      })}</dl>
      <p>开机已自动隔离 WiFi 组播并清理残留锁；时钟采用无感偏移对齐，严禁建图中途跳变系统时间。</p>
      <div className="actions"><button className="accent" disabled={!ready || healing} onClick={heal}>
        {healing ? '正在重整自愈…' : '一键自愈重整（不移动底盘）'}
      </button></div>
    </section>
  </>;
}

const EXPLORE_STATE_ZH = {
  IDLE: '待命',
  STARTUP_SWEEP: '初始环视',
  EXPLORING: '探索中',
  GAZING: '深度补扫',
  ALIGNING: '对准视角',
  RECOVERING: '智能脱困中',
  RETURNING: '返航中',
  SAVING: '保存地图中',
  COMPLETED: '建图完成',
  STOPPED: '已停止',
};

const NAV_STATUS_ZH = {
  IDLE: '待命',
  NAVIGATING: '导航中',
  SUCCEEDED: '已到达',
  CANCELED: '已取消',
  FAILED: '未到达',
};

const strategies = [
  '常规探索策略', 'L1 脱困：清图 + 放宽阈值', 'L2 脱困：主动退离拐角', 'L3 激进脱困：大角切出 + 屏蔽死角',
];

const surfaceWarnings = {
  desk_edge: '前方地面落差超过 15 厘米，可能靠近桌边或台阶。请移至平地再启动。',
  airborne: '检测到小车被抬起或倾斜，请放回平地后再启动。',
  needs_reset: '小车已被搬动。开始建图时会自动归零重绘，也可手动清空旧图。',
};

function Situation({ explore, diagnostics: d, onReset, canReset }) {
  const surface = d?.surface_status;
  const level = Math.min(explore.recovery_level || 0, 3);
  const reason = d?.blocked_reason?.trim();
  const decision = explore.decision?.trim();
  const judgment = reason && decision && !decision.includes(reason) ? `${reason}；${decision}` : decision || reason;
  const speed = (value, unit) => Number.isFinite(value) ? `${value.toFixed(2)} ${unit}` : '—';
  return <section className="situation" aria-label="实时车况与探索策略">
    {surface && surface !== 'floor_ok' && <div className="surface-warning" role="alert">
      <TriangleAlert size={18} aria-hidden="true"/>
      <span>{d.surface_warning?.trim() || surfaceWarnings[surface]}</span>
      {surface === 'needs_reset' && <button disabled={!canReset} onClick={onReset}>立即清空旧图</button>}
    </div>}
    <div className="readings">
      <span>前净空 <b>{metric(d?.front_clear_m)}</b></span>
      <span>最近障碍 <b>{metric(d?.min_scan_m)}</b></span>
      <span title="下发的线速度 / 角速度">车速 <b>{speed(d?.cmd_vx, 'm/s')} / {speed(d?.cmd_wz, 'rad/s')}</b></span>
      <span>行人 <b>{d?.persons ?? '—'}</b></span>
    </div>
    <div className="strategy">
      <strong data-level={level}>{strategies[level]}</strong>
      {judgment && <span><b>当前判断：</b>{judgment}</span>}
    </div>
  </section>;
}

function DecisionTerminal({ logs = [], onClear }) {
  const [open, setOpen] = useState(true);
  const [alertsOnly, setAlertsOnly] = useState(false);
  const [follow, setFollow] = useState(true);
  const list = useRef(null);
  const entries = alertsOnly ? logs.filter(log => log.level !== 'info' || log.tag === '脱困') : logs;
  const newest = entries.at(-1)?.id;
  useLayoutEffect(() => {
    if (!open || !follow) return;
    const el = list.current;
    const scrollToLatest = () => { el.scrollTop = el.scrollHeight; };
    scrollToLatest();
    window.addEventListener('resize', scrollToLatest);
    return () => window.removeEventListener('resize', scrollToLatest);
  }, [open, follow, alertsOnly, newest]);
  function trackScroll({ currentTarget: el }) {
    setFollow(el.scrollHeight - el.clientHeight - el.scrollTop < 5);
  }
  return <section className="terminal" aria-label="实时决策与状态监看终端">
    <div className="terminal-bar">
      <h2><Terminal size={17}/>实时决策与状况监看 <small>{entries.length} 条</small></h2>
      {open && <div className="terminal-controls">
        <div role="group" aria-label="日志筛选">
          <button aria-pressed={!alertsOnly} onClick={() => { setAlertsOnly(false); setFollow(true); }}>全部</button>
          <button aria-pressed={alertsOnly} onClick={() => { setAlertsOnly(true); setFollow(true); }}>仅看异常与脱困</button>
        </div>
        <button aria-pressed={follow} onClick={() => setFollow(!follow)}>{follow ? '自动滚动' : '回到最新'}</button>
        <button disabled={!logs.length} onClick={() => { setFollow(true); onClear(); }}>清空</button>
      </div>}
      <button className="terminal-toggle" aria-expanded={open} onClick={() => setOpen(!open)}>
        {open ? <><ChevronDown size={16}/>收起</> : <><ChevronUp size={16}/>展开</>}
      </button>
    </div>
    <div hidden={!open} className="terminal-lines" ref={list} onScroll={trackScroll} tabIndex={0}>
      {!entries.length && <span>{logs.length ? '暂无异常与脱困事件' : '等待小车决策与传感器事件…'}</span>}
      {entries.map(({ id, time, level, tag, msg }) =>
        <div className="terminal-line" key={id} data-level={level}>
          <time>[{time}]</time><b data-tag={tag}>[{tag}]</b><span>{msg}</span>
        </div>)}
    </div>
  </section>;
}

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
    <div><h2><Gamepad2/>手动遥控</h2><p>按住 WASD 或按钮移动</p>
      <small>{speed.vx.toFixed(2)} m/s · {speed.wz.toFixed(2)} rad/s</small>
      <div><button className="speed-btn" type="button" onClick={() => setFast(v => !v)}>
        {fast ? '高速挡 (0.45)' : '低速挡 (0.25)'}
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
  const canReset = ready && mapping;
  const enabled = ready && !t.estop;
  const nav = t?.nav || {};
  const explore = t?.explore || {};
  const coverage = Math.round((explore.astra_coverage_ratio || 0) * 100);
  const selected = mapping || !enabled ? 'pan' : tool;
  useEffect(() => {
    const connection = connectRobot(patch => {
      if (patch.notice) return setNotice(patch.notice);
      if (patch.connected === false) setCamera(false);
      update(old => {
        if (patch.connected === false) return patch;
        // Ignore a pre-reset bitmap that finished decoding after the operator cleared it.
        if (patch.map && patch.map.revision <= old.clearedRev) return old;
        // A normal PNG can still be decoding when its first telemetry packet arrives.
        const revision = old.map?.revision;
        if (patch.telemetry?.map_rev > revision && old.telemetry?.map_rev > revision)
          return { ...old, ...patch, map: null, clearedRev: revision };
        return { ...old, ...patch };
      });
    });
    send.current = connection.send;
    return connection.close;
  }, []);
  useEffect(() => {
    if (connected) send.current({ type: 'sync_clock', client_ms: Date.now() });
  }, [connected]);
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
  function resetMap() {
    command('reset_map');
    update(old => ({
      ...old, map: null,
      clearedRev: Math.max(old.map?.revision ?? 0, old.telemetry?.map_rev ?? 0),
    }));
  }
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
  const exploreLabel = EXPLORE_STATE_ZH[explore.state] || explore.state || '阶段一';
  const navLabel = ready && !mapping ? (NAV_STATUS_ZH[nav.status] || nav.status || '待命') : '阶段二';
  const hintText = selected === 'pan'
    ? '按住拖动可平移地图 · 滚轮缩放'
    : (selected === 'initialpose' ? '在地图上点击/拖拽箭头校准小车初始位姿' : '在地图上点击或拖拽箭头设定导航目标点与朝向');

  return <main>
    <header>
      <div className="brand"><Compass size={28}/> WHEELTEC <span>mini_4wd 智能控制台</span></div>
      <div className={ready ? 'connected' : ''}>{ready ? <Wifi size={18}/> : <WifiOff size={18}/>}
        {ready ? (mapping ? '阶段一：自主建图模式' : '阶段二：定位导航模式') : '正在连接小车…'}</div>
      <Preflight telemetry={t} ready={ready} send={send}/>
      <button className="estop" aria-pressed={!!t?.estop} onClick={toggleStop} disabled={!ready}>
        <OctagonAlert size={20}/>{t?.estop ? '解除急停' : '紧急停车'} <kbd>空格键</kbd>
      </button>
    </header>
    <div className="workspace">
      <div className="viewport">
        <MapCanvas map={map} telemetry={t} tool={selected} onTool={setTool} onTarget={target} />
        {camera && <div className="pip"><div>Astra 实时彩色画面<button onClick={toggleCamera} aria-label="关闭相机"><X size={17}/></button></div>
          {cameraUrl ? <img src={cameraUrl} alt="Astra 实时画面"/> : <p>等待相机画面传输…</p>}</div>}
        <footer><span>X <b>{metric(t?.pose?.[0])}</b></span><span>Y <b>{metric(t?.pose?.[1])}</b></span>
          <span>朝向 <b>{t?.pose ? Math.round(t.pose[2]*180/Math.PI)+'°' : '—'}</b></span>
          <span className="hint">{hintText}</span></footer>
        <Situation explore={explore} diagnostics={t?.diagnostics} onReset={resetMap} canReset={canReset}/>
        <DecisionTerminal logs={t?.logs} onClear={() => command('clear_logs')}/>
      </div>
      <aside>
        <section className={ready && mapping ? 'active' : ''}>
          <h2><Map/>自主探索建图 <label>{exploreLabel}</label></h2>
          <div className="row">深度相机盲区补扫率 <b>{mapping ? coverage+'%' : '—'}</b></div>
          <progress max="100" value={coverage}/>
          <div className="row"><span>待探边界 <b>{explore.frontier_count ?? '—'}</b></span><span>主动凝视 <b>{explore.gaze_count ?? '—'}</b></span></div>
          <div className="actions mapping-actions"><button className="accent" disabled={!enabled || !mapping} onClick={() => command('explore',{action:'start'})}><ScanLine size={17}/>开始全自动建图</button>
            <button disabled={!ready || !mapping} onClick={() => command('explore',{action:'stop'})}>停止</button>
            <button title="保存当前地图" aria-label="保存当前地图" disabled={!ready || !mapping} onClick={() => command('explore',{action:'save_map'})}><Save size={17}/>保存</button>
            <button className="reset-map" title="清除桌面/旧残留地图并将当前地面位置设为新原点" disabled={!canReset} onClick={resetMap}><RotateCcw size={17}/>清空重绘</button>
          </div>
          {ready && t?.can_switch_mode && !mapping && <button className="save-map" onClick={() => command('switch_mode', {mode: 'mapping'})}>切换至阶段一：重新建图</button>}
          {explore.saved_prefix && <p>已存地图：{explore.saved_prefix}</p>}
        </section>
        <section className={ready && !mapping ? 'active' : ''}>
          <h2><Navigation/>定点导航与地图库 <label>{navLabel}</label></h2>
          <div className="row">距目标剩余距离 <b>{nav.status === 'NAVIGATING' ? metric(nav.distance_remaining) : '—'}</b></div>
          <button disabled={!ready || nav.status !== 'NAVIGATING'} onClick={() => command('cancel')}><CircleStop size={17}/>取消当前导航</button>
          {maps.length > 0 && <div className="map-list">{maps.slice(-4).reverse().map(name => {
            const active = !mapping && t?.active_map === name;
            return <div className="map-item" key={name}><span>{name}</span>
              {t?.can_switch_mode && <button className={active ? 'active' : ''} disabled={!ready}
                onClick={() => command('switch_mode', {mode: 'localization', map_name: name})}>
                {active ? '当前使用中' : '载入并导航'}
              </button>}</div>;
          })}</div>}
        </section>
        <Teleop send={send} enabled={enabled}/>
        <section className="utility-actions">
          <button onClick={toggleCamera} disabled={!ready} aria-pressed={camera}><Camera size={18}/>{camera ? '关闭相机画面' : '开启相机画面'} <span className="switch"/></button>
          <button onClick={() => command('snapshot')} disabled={!ready}><HardDriveDownload size={18}/>导出飞行记录快照</button>
          <small>最近 60 秒黑匣子 · 已缓存 {t?.recorder?.samples ?? 0} 帧</small>
        </section>
      </aside>
    </div>
    {notice && <output role="status">{notice}</output>}
  </main>;
}
