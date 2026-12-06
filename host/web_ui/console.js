'use strict';

const el = id => document.getElementById(id);
const token = document.querySelector('meta[name="plate-session"]').content;
const modes = {
  click: ['定点', '定点控制', '启动后在框内点选目标，或使用预设点。'],
  circle: ['圆', '圆周轨迹', '球在板心稳住后启动，沿圆周运行一圈并回中。'],
  eight: ['八字', '八字轨迹', '球在板心稳住后启动，走完宽 16.4 厘米的大八字并回中。'],
  u: ['手绘', '手绘轨迹', '在画面灰圈内拖画一笔，松手后启动。'],
};
const modeButtons = [...document.querySelectorAll('[data-mode]')];
const plane = el('camera-plane');
const video = el('video');
const stroke = el('ink-line');
let state = {};
let mode = 'click';
let initialized = false;
let videoStarted = false;
let videoLoaded = false;
let points = null;
let drawRevision = 0;
let localMessage = '';
let messageUntil = 0;
let lastPaint = 0;

function message(text) {
  localMessage = text;
  messageUntil = performance.now() + 3100;
  el('status').textContent = text;
}

async function send(action, payload = {}) {
  try {
    const response = await fetch('/api/action', {
      method: 'POST',
      headers: {'Content-Type': 'application/json', 'X-Plate-Token': token},
      body: JSON.stringify({action, ...payload}),
    });
    if (!response.ok) {
      const result = await response.json();
      message(result.message);
      return false;
    }
    return true;
  } catch {
    message('控制程序未连接');
    return false;
  }
}

function showMode(next) {
  mode = next;
  for (const button of modeButtons) button.setAttribute('aria-pressed', String(button.dataset.mode === mode));
  el('mode-hint').textContent = modes[mode][2];
  el('start').textContent = `启动${modes[mode][0]}`;
  el('preset-right').hidden = mode !== 'click';
  el('preset-center').hidden = mode !== 'click';
  el('clear').hidden = mode !== 'u';
  render();
}

for (const button of modeButtons) {
  button.addEventListener('click', () => {
    points = null;
    drawRevision += 1;
    stroke.setAttribute('points', '');
    showMode(button.dataset.mode);
    send('select', {mode});
  });
}

function signed(n, decimals) { return `${n >= 0 ? '+' : ''}${n.toFixed(decimals)}`; }
function pair(values, decimals) { return values ? values.map(n => signed(n,decimals)).join(' / ') : '—'; }
function reading(value, decimals) { return typeof value === 'number' ? value.toFixed(decimals) : '—'; }
function setDisabled(id, disabled) { el(id).disabled = Boolean(disabled); }

function render() {
  const s = state;
  const selection = s.run && s.stage !== 'point' ? s.stage : mode;
  const runningName = modes[s.stage]?.[0] || '定点';
  el('mode-heading').textContent = modes[selection]?.[1] || '预设定点';
  const runState = el('run-state');
  runState.textContent = s.run ? `${runningName}运行中` : s.active ? '板心保持' : s.armed ? '等待起步' : '待机';
  runState.classList.toggle('running', Boolean(s.run));
  runState.classList.toggle('holding', Boolean(s.active && !s.run));
  el('camera-state').textContent = s.camera ? '相机在线' : '相机等待';
  el('camera-state').classList.toggle('online', Boolean(s.camera));
  el('serial-state').textContent = s.serial ? `${s.port} 在线` : s.port ? `${s.port} 等待回传` : '串口未连接';
  el('serial-state').classList.toggle('online', Boolean(s.serial));
  el('ball-position').textContent = pair(s.ball,0);
  el('target-position').textContent = pair(s.target,0);
  el('tracking-error').textContent = reading(s.error,1);
  el('ball-speed').textContent = reading(s.speed,0);
  el('servo-pose').textContent = pair(s.pose,1);
  if (performance.now() >= messageUntil) el('status').textContent = s.status || '正在连接控球程序';
  const canCalibrate = !s.active && !s.armed;
  const choosingCorners = Number.isInteger(s.picking);
  const canEditStroke = s.camera && s.canDraw && mode === 'u';
  const canAim = s.camera && mode === 'click' && s.presets;
  plane.classList.toggle('interactive', canEditStroke || canAim || choosingCorners);
  el('stage-cue').textContent = choosingCorners ? `标定 · 点选第 ${Math.min(s.picking+1,4)} 角` :
    canEditStroke ? (s.draft > 1 ? '笔迹已就绪' : '在灰圈内拖画') :
    canAim ? '在方框内点选目标' : s.run ? '闭环跟踪中' : s.active ? '板心保持' : '';

  setDisabled('start', !s.camera || !s.serial || s.armed || choosingCorners ||
    (s.run && (s.stage !== 'click' || mode === 'click')) || (mode === 'u' && s.draft < 2));
  setDisabled('preset-right', !canAim);
  setDisabled('preset-center', !canAim);
  setDisabled('clear', !canEditStroke || !s.draft);
  setDisabled('export', !s.rows);
  setDisabled('level-apply', !canCalibrate || !s.serial);
  setDisabled('calibrate', !canCalibrate || !s.camera);
  setDisabled('exit', s.active || s.armed || s.ball != null);

  if (s.level) {
    for (const [index, id] of [[0,'level-x'],[1,'level-y']]) {
      const field = el(id);
      if (document.activeElement !== field && field.dataset.sync !== String(s.level[index])) {
        field.value = s.level[index].toFixed(1);
        field.dataset.sync = String(s.level[index]);
      }
    }
  }
  for (const axis of ['p','d']) {
    const slider = el(`gain-${axis}`);
    const value = s[`k${axis}`];
    slider.disabled = !s.serial;
    if (typeof value === 'number' && !gainTimers.has(axis)) {
      slider.value = value;
      el(`read-${axis}`).textContent = value.toFixed(2);
    }
  }

  if (s.camera && !videoStarted) {
    videoStarted = true;
    video.src = '/camera.mjpg';
  }
  video.hidden = !(s.camera && videoLoaded);
  el('video-empty').hidden = !video.hidden;
}

video.addEventListener('load', () => { videoLoaded = true; render(); });
video.addEventListener('error', () => { videoStarted = false; videoLoaded = false; });
el('start').addEventListener('click', () => send('start', {mode}));
el('stop').addEventListener('click', () => send('stop'));
el('preset-right').addEventListener('click', () => send('right'));
el('preset-center').addEventListener('click', () => send('center'));
el('clear').addEventListener('click', () => send('clear'));
el('calibrate').addEventListener('click', () => send('calibrate'));
el('export').addEventListener('click', () => send('export'));
el('exit').addEventListener('click', () => send('exit'));
el('level-form').addEventListener('submit', event => {
  event.preventDefault();
  send('level', {x: el('level-x').valueAsNumber, y: el('level-y').valueAsNumber});
});
window.addEventListener('keydown', event => {
  if (event.key === 'Escape') {
    event.preventDefault();
    send('stop');
  }
});

const gainTimers = new Map();
for (const axis of ['p','d']) {
  const slider = el(`gain-${axis}`);
  const change = () => {
    const value = slider.valueAsNumber;
    if (!Number.isFinite(value)) return;
    el(`read-${axis}`).textContent = value.toFixed(2);
    clearTimeout(gainTimers.get(axis));
    gainTimers.set(axis, setTimeout(async () => {
      await send('gain', {axis,value});
      if (slider.valueAsNumber === value) gainTimers.delete(axis);
    }, 105));
  };
  slider.addEventListener('input', change);
  slider.addEventListener('change', change);
}

function normalized(event) {
  const box = plane.getBoundingClientRect();
  return [Math.min(1,Math.max(0,(event.clientX-box.left)/box.width)),
    Math.min(1,Math.max(0,(event.clientY-box.top)/box.height))];
}

function appendPoint(event) {
  const p = normalized(event);
  const last = points.at(-1);
  if (points.length < 600 && Math.hypot(last[0]-p[0],last[1]-p[1]) > .004) points.push(p);
  stroke.setAttribute('points', points.map(([x,y]) => `${x*1000},${y*562.5}`).join(' '));
}

plane.addEventListener('pointerdown', event => {
  if (event.button !== 0 || !state.camera || !videoLoaded) return;
  if (Number.isInteger(state.picking) || (mode === 'click' && state.presets)) {
    send('point', {point: normalized(event)});
  } else if (mode === 'u' && state.canDraw) {
    plane.setPointerCapture(event.pointerId);
    drawRevision += 1;
    points = [normalized(event)];
    stroke.setAttribute('points', '');
  }
});
plane.addEventListener('pointermove', event => { if (points !== null) appendPoint(event); });
plane.addEventListener('pointerup', async event => {
  if (points === null) return;
  appendPoint(event);
  const draft = points;
  const revision = drawRevision;
  points = null;
  if (draft.length > 1) await send('stroke', {points: draft});
  setTimeout(() => { if (revision === drawRevision) stroke.setAttribute('points', ''); }, 230);
});
plane.addEventListener('pointercancel', () => { points = null; stroke.setAttribute('points', ''); });

function chart(canvas, axis) {
  const {width,height} = canvas.getBoundingClientRect();
  if (width < 65 || height < 30) return;
  const scale = Math.min(2,window.devicePixelRatio || 1);
  const pixelW = Math.round(width*scale);
  const pixelH = Math.round(height*scale);
  if (canvas.width !== pixelW || canvas.height !== pixelH) {
    canvas.width = pixelW;
    canvas.height = pixelH;
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(scale,0,0,scale,0,0);
  ctx.clearRect(0,0,width,height);
  const left = 30;
  const right = width-2;
  const center = height/2;
  const px = (height-17)/200;
  ctx.font = '10px Consolas, monospace';
  for (const n of [80,0,-80]) {
    const y = center-n*px;
    ctx.setLineDash(n === 0 ? [] : [3,4]);
    ctx.strokeStyle = '#d9d0c2';
    ctx.beginPath(); ctx.moveTo(left,y); ctx.lineTo(right,y); ctx.stroke();
    ctx.fillStyle = '#6d655a';
    ctx.fillText(n > 0 ? `+${n}` : String(n),1,y+3);
  }
  ctx.setLineDash([]);
  const samples = state.trace || [];
  if (!samples.length) return;
  const latest = samples.at(-1)[0];
  for (const [column,color] of [[3+axis,'#a94728'],[1+axis,'#236548']]) {
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    let connected = false;
    for (const sample of samples) {
      if (latest-sample[0] > 8) continue;
      const n = sample[column];
      if (n === null) { connected = false; continue; }
      const x = right-(latest-sample[0])*(right-left)/8;
      const y = center-Math.min(100,Math.max(-100,n))*px;
      if (connected) ctx.lineTo(x,y);
      else { ctx.moveTo(x,y); connected = true; }
    }
    ctx.stroke();
  }
}

function paint() {
  chart(el('trace-x'),0);
  chart(el('trace-y'),1);
}
new ResizeObserver(paint).observe(el('trace-x'));

async function poll() {
  try {
    const response = await fetch('/api/state', {cache: 'no-store', signal: AbortSignal.timeout(1100)});
    if (!response.ok) throw new Error('controller disconnected');
    state = await response.json();
    if (!initialized && modes[state.selected]) {
      initialized = true;
      showMode(state.selected);
    } else render();
    if (performance.now()-lastPaint > 220) { paint(); lastPaint = performance.now(); }
  } catch {
    state = {};
    message('控制程序已断开，可重新打开网页控制台');
    render();
  }
  setTimeout(poll,175);
}

poll();
