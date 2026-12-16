'use strict';
const $ = (id) => document.getElementById(id);
const esc = (v) =>
  String(v ?? '').replace(
    /[&<>"']/g,
    (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c],
  );
const icons = {
  fixture: 'M7 3h10l5 6v6l-5 6H7l-5-6V9zm0 0L5 9l7 4 7-4-2-6M5 9l2 7 5 5 5-5 2-7m-7 4v8',
  lab: 'M8 3h8M10 3v6L4 19a1.5 1.5 0 0 0 1.3 2h13.4a1.5 1.5 0 0 0 1.3-2L14 9V3M8 14h8M10 17h.1M14 18h.1',
  live: 'M3 12h4l3-9 4 18 3-9h4',
  noise: 'M3 11v2m4-7v12m5-16v20m5-16v12m4-7v2',
  fit: 'M3 7h5m4 0h9M3 17h10m4 0h4M8 4h4v6H8zM13 14h4v6h-4z',
  poses: 'm12 2 9 5v10l-9 5-9-5V7zm0 10L3 7m9 5 9-5m-9 5v10',
  report: 'M6 3h9l4 4v14H5V3zm8 0v5h5M9 16v-3m3 3v-6m3 6v-2',
  files: 'M2 6a2 2 0 0 1 2-2h5l3 3h8a2 2 0 0 1 2 2v9a2 2 0 0 1-2 2H4a2 2 0 0 1-2-2zm1 4h18',
  chip: 'M5 5h14v14H5zM9 9h6v6H9zM9 2v3m6-3v3M9 19v3m6-3v3M2 9h3m-3 6h3m14-6h3m-3 6h3',
  record: 'M20 12a8 8 0 1 1-16 0 8 8 0 0 1 16 0M15 12a3 3 0 1 1-6 0 3 3 0 0 1 6 0',
  stop: 'M5 5h14v14H5z',
  check: 'm4 12 5 5L20 6',
  clock: 'M21 12a9 9 0 1 1-18 0 9 9 0 1 1 18 0M12 7v5l4 2',
  temp: 'M14.5 14V5a2.5 2.5 0 1 0-5 0v9a4.5 4.5 0 1 0 5 0M12 10v8m6-13h2m-2 4h1',
  plug: 'M8 3v5m8-5v5M6 8h12v3a6 6 0 0 1-12 0zm6 9v4',
  shield: 'm12 2 8 3v6c0 5-3 9-8 11-5-2-8-6-8-11V5zm-4 10 3 3 5-6',
  help: 'M21 12a9 9 0 1 1-18 0 9 9 0 1 1 18 0M9 9a3 3 0 1 1 4 3c-1 .5-1 1-1 2m0 3h.01',
  x: 'm6 6 12 12M6 18 18 6',
  reset: 'M3 11a9 9 0 1 1 2 7m-2-14v7h7',
  mouse: 'M6 9a6 6 0 0 1 12 0v6a6 6 0 0 1-12 0zM12 7v3',
  magnet: 'M4 4h5v10a3 3 0 0 0 6 0V4h5v10a8 8 0 0 1-16 0zM4 9h5m6 0h5',
  packets: 'm2 7 10-5 10 5-10 5zm0 5 10 5 10-5M2 17l10 5 10-5',
  download: 'M12 3v12m-5-5 5 5 5-5M4 15v5h16v-5',
  upload: 'M12 16V3m-5 5 5-5 5 5M4 15v5h16v-5',
  pause: 'M8 5v14m8-14v14',
  play: 'M6 4v16l13-8z',
  angle: 'M4 19 17 4M4 19h17m-6 0a11 11 0 0 0-4-8',
  arrow: 'M3 12h18m-7-7 7 7-7 7',
};
const icon = (key) =>
  `<svg class="ico" viewBox="0 0 24 24" aria-hidden="true"><path d="${icons[key]}"></path></svg>`;
const btn = (act, label, key, cls = '') =>
  `<button class="${cls}" data-act="${act}">${key ? icon(key) : ''}${label}</button>`;
const link = (type, id, file, label, cls = '') =>
  `<a class="${cls}" href="/download/${type}/${id}/${file}" download>${icon('download')} ${label}</a>`;
const views = {
  live: '实时监控',
  noise: '静置测试',
  poses: '多姿态采集',
  fixture: '夹具引导',
  lab: '标定实验',
  fit: '参数辨识',
  report: '独立验证',
};
const sources = { demo: '演示', device: '真机', example: '合成', import: '导入' };
const roles = { static: '静置', train: '训练', test: '验证', live: '自由' };
const fmt = (v, n = 2) => (Number.isFinite(v) ? v.toFixed(n) : '—');
const sig = (v) => (Number.isFinite(v) ? Number(v.toPrecision(5)) : '—');
const duration = (t) =>
  [Math.floor(t / 3600), Math.floor(t / 60) % 60, Math.floor(t % 60)]
    .map((n) => String(n).padStart(2, '0'))
    .join(':');
const colors = ['#ff7f77', '#4cdfbf', '#72a7ff'];
const keys = ['X', 'Y', 'Z'];
const app = {
  source: '',
  epoch: -1,
  frames: [],
  orientation: null,
  offline: false,
  rec: null,
  lib: { sessions: [], reports: [] },
  saved: null,
  view: 'live',
  selected: {},
  result: null,
  guide: 'train',
  span: 10,
  frozen: null,
  chartMode: 'a',
  busy: false,
  model: null,
};
const val = (id, v) => {
  const el = $(id);
  if (el && el.textContent !== String(v)) el.textContent = v;
};
function toast(msg) {
  clearTimeout(app.timer);
  $('toast').hidden = false;
  val('toast', msg);
  app.timer = setTimeout(() => ($('toast').hidden = true), 4000);
}
async function api(name, data) {
  const res = await fetch(
    '/api/' + name,
    data === undefined
      ? {}
      : {
          method: 'POST',
          headers: { 'Content-Type': 'application/json', 'X-DevTool': '1' },
          body: JSON.stringify(data),
        },
  );
  const answer = await res.json();
  if (!res.ok) throw new Error(answer.error || '请求失败');
  return answer;
}
function failure(e) {
  const target = $('drawer').open ? $('dialogError') : $('actionError');
  if (target) {
    target.hidden = false;
    target.textContent = e.message;
    target.scrollIntoView({ block: 'nearest' });
  } else toast(e.message);
}
function clearError() {
  for (const id of ['actionError', 'dialogError']) if ($(id)) $(id).hidden = true;
}
async function library() {
  app.lib = await api('library');
  val('libraryCount', app.lib.sessions.length || '');
}
const session = (id) => app.lib.sessions.find((s) => s.id === id);
const latest = () => app.frozen || app.frames;
function label(s) {
  return `[${sources[s.source]}] ${s.name} · ${s.count} 帧`;
}
function selector(key, caption) {
  const records = app.lib.sessions.filter((s) => s.status === 'ready');
  const selected = records.find((s) => s.id === app.selected[key]) || records.find((s) => s.role === key);
  app.selected[key] = selected?.id;
  return `<label>${caption}<select data-field="${key}" id="${key}Select"><option value="">选择一份记录…</option>${records.map((s) => `<option value="${s.id}" ${s === selected ? 'selected' : ''}>${esc(label(s))}</option>`).join('')}</select></label>`;
}
function summary() {
  const items = [
    ['live', '采样频率', 'freq', 'Hz'],
    ['clock', '往返延迟', 'latency', 'ms'],
    ['temp', '传感器温度', 'temperature', '°C'],
    ['packets', '接收帧数', 'count', '帧'],
  ];
  return `<section class="card summary">${items.map(([key, label, id, unit]) => `<div class="stat"><span class="eyebrow">${icon(key)}${label}</span><div class="readout"><span class="num" id="${id}">—</span><span class="unit">${unit}</span></div></div>`).join('')}</section>`;
}
function modelCard() {
  return `<section class="card modelCard"><div class="heading"><h2>${icon('poses')}三维姿态</h2>
 <button class="icon" title="复位观察视角" aria-label="复位观察视角" data-act="reset">${icon('reset')}</button></div>
 <div class="viewport"><canvas id="model" aria-label="IMU 立体视图，可拖动查看"></canvas>
 <span class="viewHint">${icon('mouse')}拖动旋转视角</span></div>
 <div class="attitude">${['横滚 Roll', '俯仰 Pitch', '航向 Yaw'].map((v, i) => `<div class="angle"><small><i class="axis${i} dot"></i>${v}</small><span class="num" id="rpy${i}">—</span></div>`).join('')}</div></section>`;
}
const legend = (k) =>
  `<span class="legend">${keys.map((key, i) => `<span class="axis${i}"><b>${key}</b><i id="${k}${i}">—</i></span>`).join('')}</span>`;
const plot = (id, name, unit) =>
  `<div class="plot"><div class="heading"><h3>${name} <span class="unit">${unit}</span></h3>${legend(id)}</div><div class="trace"><canvas id="${id}Chart" aria-label="${name}时序曲线"></canvas></div></div>`;
const live = () => `${summary()}<div class="monitor">${modelCard()}
 <section class="card signalCard"><div class="heading"><h2>${icon('live')}六轴信号</h2>
 <div class="inline"><div class="segment">${[5, 10, 15].map((n) => btn('span' + n, n + ' s', '', n === app.span ? 'selected' : '')).join('')}</div>
 <button class="icon" id="pause" data-act="pause" title="冻结显示，继续采集" aria-label="暂停或继续显示">${icon('pause')}</button></div></div>
 ${plot('a', '加速度', 'g')}${plot('w', '角速度', '°/s')}</section></div>
 <section class="card captureBar"><div class="inline"><span class="eyebrow">${icon('magnet')}磁场 <small>原始值</small></span>${legend('m')}</div>
 <div class="row"><span class="watch" id="liveNote"></span>${btn('record', '开始记录', 'record', 'solid')}</div></section>`;
function plotLines(id, rows, key, span, options = {}) {
  const can = $(id);
  if (!can) return;
  const w = can.clientWidth,
    h = can.clientHeight;
  if (!w || !h) return;
  const ctx = can.getContext('2d'),
    pr = Math.min(devicePixelRatio || 1, 2);
  if (can.width !== Math.round(w * pr) || can.height !== Math.round(h * pr)) {
    can.width = Math.round(w * pr);
    can.height = Math.round(h * pr);
  }
  ctx.setTransform(pr, 0, 0, pr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const edge = options.log || options.trend ? 63 : 38,
    left = edge,
    top = 9,
    bottom = h - 21,
    right = w - 9;
  const end = rows.at(-1)?.t || 0,
    start = end - span;
  const data = rows.filter((f) => f.t >= start - 1e-5);
  let lo = Infinity,
    hi = -Infinity;
  for (const f of data)
    for (const x of f[key])
      if (Number.isFinite(x)) {
        lo = Math.min(lo, x);
        hi = Math.max(hi, x);
      }
  if (options.log) {
    lo = Math.floor(lo);
    hi = Math.ceil(hi);
    if (!isFinite(lo) || lo === hi) {
      lo = -4;
      hi = 0;
    }
  } else if (options.trend && key !== 'tempLine') {
    hi = Math.max(Math.abs(lo), Math.abs(hi), 0.001) * 1.12;
    lo = -hi;
  } else if (key === 'tempLine') {
    lo = Math.floor((lo - 0.05) * 10) / 10;
    hi = Math.ceil((hi + 0.05) * 10) / 10;
  } else {
    const max = Math.max(Math.abs(lo), Math.abs(hi));
    const range =
      (key === 'a'
        ? [0.1, 0.25, 0.5, 1.2, 1.5, 2, 4, 8, 16, 32]
        : [0.5, 1, 2, 5, 10, 20, 40, 60, 90, 120, 180, 360, 720, 1500, 2100]
      ).find((n) => n >= max) || 1;
    hi = range;
    lo = -range;
  }
  if (!isFinite(lo) || !isFinite(hi)) {
    lo = 0;
    hi = 1;
  }
  const X = (t) => left + ((t - start) * (right - left)) / span,
    Y = (v) => bottom - ((v - lo) * (bottom - top)) / (hi - lo);
  ctx.font = '10px ui-monospace, Menlo, monospace';
  ctx.textBaseline = 'middle';
  ctx.lineWidth = 1;
  for (let j = 0; j <= 4; j++) {
    const y = top + (j / 4) * (bottom - top);
    ctx.strokeStyle = j === 2 ? '#344252' : '#23303d';
    ctx.setLineDash(j === 2 ? [] : [3, 4]);
    ctx.beginPath();
    ctx.moveTo(left, y);
    ctx.lineTo(right, y);
    ctx.stroke();
    const v = hi - ((hi - lo) * j) / 4;
    ctx.textAlign = 'right';
    ctx.fillStyle = '#8190a4';
    ctx.fillText(
      options.log
        ? (10 ** v).toExponential(0)
        : options.trend && key !== 'tempLine'
          ? Math.abs(v) < 0.001 && v !== 0
            ? v.toExponential(1)
            : String(+v.toPrecision(3))
          : String(+v.toFixed(3)),
      left - 7,
      y,
    );
  }
  const divs = w < 400 ? 4 : 5;
  for (let j = 0; j <= divs; j++) {
    const x = left + ((right - left) * j) / divs;
    ctx.strokeStyle = '#222e3a';
    ctx.setLineDash([3, 4]);
    ctx.beginPath();
    ctx.moveTo(x, top);
    ctx.lineTo(x, bottom);
    ctx.stroke();
    ctx.textAlign = j === divs ? 'right' : j === 0 ? 'left' : 'center';
    const t = span * (j / divs - 1);
    ctx.fillText(
      options.log
        ? String(+(2 ** (t + end)).toPrecision(2)) + 's'
        : options.trend
          ? String(+(t + end).toFixed(1)) + 's'
          : j === divs
            ? '0s'
            : String(+t.toFixed(2)) + 's',
      x,
      h - 6,
    );
  }
  ctx.setLineDash([]);
  const gap = options.log ? 1.1 : options.trend ? (span * 2.1) / Math.max(1, data.length - 1) : 0.09;
  for (let j = 0; j < (data[0]?.[key].length || 0); j++) {
    ctx.strokeStyle = options.single || colors[j];
    ctx.lineWidth = 1.7;
    ctx.lineJoin = 'round';
    ctx.beginPath();
    let prev = -Infinity;
    for (const f of data) {
      const v = f[key][j];
      if (!Number.isFinite(v)) {
        prev = -Infinity;
        continue;
      }
      const x = X(f.t),
        y = Y(v);
      if (f.t - prev > gap) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
      prev = f.t;
    }
    ctx.stroke();
    ctx.fillStyle = ctx.strokeStyle;
    for (const f of options.log ? data : data.slice(-1)) {
      if (!Number.isFinite(f[key][j])) continue;
      ctx.beginPath();
      ctx.arc(X(f.t), Y(f[key][j]), 2.6, 0, Math.PI * 2);
      ctx.fill();
    }
  }
}
function refreshPlots() {
  const list = latest(),
    f = list.at(-1);
  if ($('model')) app.model?.draw(...(f?.rpy || [0, 0, 0]));
  if (app.view === 'live' || app.view === 'poses') {
    for (const k of ['a', 'w', 'm', 'rpy'])
      for (let i = 0; i < 3; i++)
        val(k + i, f ? fmt(f[k][i], k === 'a' ? 3 : k === 'm' ? 0 : 2) + (k === 'rpy' ? '°' : '') : '—');
    plotLines('aChart', list, 'a', app.span);
    plotLines('wChart', list, 'w', app.span);
  }
  if (app.view === 'noise') {
    plotLines(
      'thermal',
      app.frames.filter((x) => x.temp != null).map((x) => ({ t: x.t, tempLine: [x.temp] })),
      'tempLine',
      15,
      { single: '#53e5c0' },
    );
  }
}
function renderStatus() {
  const f = app.frames.at(-1),
    rec = app.rec,
    source = app.source,
    demo = source === 'demo';
  const status = source === 'device' ? (f ? '真机已连接' : '连接中') : demo ? '演示数据' : '未连接';
  val('status', ['fit', 'lab', 'report'].includes(app.view) ? '监控源 · ' + status : status);
  $('status').className = 'tag ' + (demo ? 'demo' : f ? 'live' : '');
  const sourceText = source === 'device' ? '断开设备' : '连接设备';
  if ($('source').textContent.trim() !== sourceText) $('source').innerHTML = icon('plug') + sourceText;
  $('source').disabled = !!rec;
  $('demo').hidden = source !== 'off';
  $('globalStop').hidden = !rec;
  if (rec) val('globalStop', `停止 · ${duration(rec.duration)}`);
  const first = app.frames.at(-Math.min(app.frames.length, 101));
  const hz = first && f.t > first.t ? (f.id - first.id) / (f.t - first.t) : null;
  val('freq', fmt(hz, 1));
  val('latency', demo ? '—' : fmt(f?.rtt));
  val('temperature', fmt(f?.temp, 1));
  val('count', f ? Math.max(0, f.id).toLocaleString('en-US') : '—');
  val(
    'liveNote',
    app.frozen
      ? '显示已暂停，后台仍在采集'
      : rec
        ? `已记录 ${rec.count} 帧`
        : demo
          ? '模拟信号 · 未读取串口'
          : f
            ? 'Modbus RTU · 只读'
            : '等待数据源',
  );
  for (const id of ['record', 'startStatic', 'startPose']) {
    const el = document.querySelector(`[data-act="${id}"]`);
    if (!el) continue;
    el.disabled =
      !f ||
      !!(
        rec &&
        ((id === 'startPose' && !['train', 'test'].includes(rec.role)) ||
          (id === 'startStatic' && rec.role !== 'static'))
      );
    const name = rec
      ? '停止并保存'
      : id === 'record'
        ? '开始记录'
        : id === 'startPose'
          ? '开始采集'
          : '开始静置记录';
    if (el.textContent.trim() !== name) el.innerHTML = icon(rec ? 'stop' : 'record') + name;
    el.className = rec ? 'danger' : 'solid';
  }
  val('progressTime', duration(rec?.duration || 0));
  val('progressCount', `${rec?.count || 0} 帧`);
  val('progressTemp', rec?.temp_span != null ? fmt(rec.temp_span) + ' °C' : '—');
  if (app.view === 'poses') updateGuide(f, rec);
  if (app.view === 'fixture') fixtureGuide.update();
}

const exampleButton = () => btn('examples', '载入合成样例', 'play', 'secondary');
const block = (n, title) => `<div class="blockHead"><span class="count">0${n}</span><h2>${title}</h2></div>`;
const empty = (title, body, key) => `<div class="empty">${icon(key)}<h2>${title}</h2><p>${body}</p></div>`;
const notes = (items) => `<div class="notes">${items.map((t) => `<span>· ${esc(t)}</span>`).join('')}</div>`;
const reportButtons = (r) =>
  `<div class="row">${link('report', r.id, 'report.zip', '下载完整报告', 'btn solid')}${link('report', r.id, 'report.md', '摘要 MD', 'btn secondary')}${r.kind === 'drift' ? link('report', r.id, 'trend.csv', '趋势 CSV', 'btn secondary') : r.kind === 'fit' ? link('report', r.id, 'corrected.csv', '修正数据 CSV', 'btn secondary') : link('report', r.id, 'allan.csv', 'Allan CSV', 'btn secondary')}</div>`;
function noise() {
  return `<div class="split">
  <section class="card pad flow">${block(1, '记录静置数据')}
  <p>将传感器平放在稳定的台面上，让线缆自然松弛。等待温度稳定，保持同一姿态，整个过程避免振动。</p>
  <div class="heading"><span class="bigNum" id="progressTime">00:00:00</span><span id="progressCount" class="tag thin"></span></div>
  <div class="heading"><h3>温度 <span class="unit">°C · 最近 15 s</span></h3><small>记录温差 <span class="mono" id="progressTemp">—</span></small></div>
  <div class="trace"><canvas id="thermal"></canvas></div>
  <div class="split"><label>记录时长<select id="seconds"><option value="60">1 分钟 · 快速检查</option><option value="10">10 秒 · 试采</option><option value="600">10 分钟</option><option value="1800">30 分钟</option><option value="3600">1 小时</option><option value="0">手动停止</option></select></label>
  <label>记录名称<input id="staticName" maxlength="64" placeholder="自动命名"></label></div>
  ${btn('startStatic', '开始静置记录', 'record', 'solid')}</section>
  <section class="card pad flow">${block(2, '分析静置记录')}
  <p>趋势分析支持非等间隔记录。Allan 偏差要求至少 64 帧，时间间隔相对平均值的偏差须在 ±1% 内。短时采集适合检查数据质量。</p>
  ${selector('static', '静置记录')}<div id="timeQuality"></div>
  <div class="row">${btn('runNoise', '计算噪声', 'noise', 'solid')}${btn('runDrift', '温度趋势', 'temp', 'secondary')}${exampleButton()}</div>
  <hr><p>用记录库中的 SI 格式 CSV 分析已有数据。采样时间来自源文件，分析不会插值或拼接。长时测试期间请保持电脑唤醒。</p>
  ${btn('library', '打开记录库', 'files', 'ghost')}
  </section></div><div id="noiseOutput" class="stack"></div>`;
}
function quality() {
  const el = $('timeQuality');
  if (!el) return;
  const s = session(app.selected.static);
  if (!s) {
    el.innerHTML = '<p>尚未选择数据。可以先录制，或使用合成样例体验计算。</p>';
    return;
  }
  const [a, b] = s.best,
    canCrop = b - a >= 64 && !s.regular;
  el.innerHTML = `<div class="flow"><div class="recordMeta">${fmt(s.duration, 2)} 秒 · ${fmt(s.hz, 2)} Hz · 温差 ${fmt(s.temp_span)} °C</div>
 <div class="strip ${s.regular && s.count >= 64 ? '' : 'warning'}">${s.count < 64 ? '不足 64 帧' : s.regular ? '间隔符合 ±1% 要求' : '全段采样间隔不均'}　${fmt(s.min_dt_ms, 2)}–${fmt(s.max_dt_ms, 2)} ms
 ${!s.regular ? `<br>最长等间隔片段为 ${b - a} 帧${!canCrop ? '，请重新采集。' : '。'}` : ''}</div>
 ${canCrop ? `<label class="inline"><input type="checkbox" id="crop">仅 Allan 分析使用第 ${a + 1}–${b} 帧，保留原始时间戳</label>` : ''}
 ${s.zero === s.count ? '<small>角速度全零，无法推断陀螺仪底噪。</small>' : ''}</div>`;
}
function noiseOutput(report) {
  if (report.kind === 'drift') return trendOutput(report);
  const data = report.result;
  return `<section class="card pad flow"><div class="heading"><h2>重叠 Allan 偏差 ${report.sim ? '<span class="tag demo">模拟数据</span>' : ''}</h2>
 <div class="segment">${btn('allanA', '加速度', '', app.chartMode === 'a' ? 'selected' : '')}${btn('allanG', '角速度', '', app.chartMode === 'g' ? 'selected' : '')}</div></div>
 <div class="heading"><small>横轴为平均时间 τ (s) · 双对数坐标 · <span id="allanUnit"></span></small><div class="legend">${keys.map((x, i) => `<b class="axis${i}">● ${x}</b>`).join('')}</div></div>
 <div class="trace" style="min-height:210px"><canvas id="allan"></canvas></div>
 <div class="tableWrap"><table><thead><tr><th>通道</th><th>均值</th><th>标准差</th><th>最小偏差</th><th>对应 τ (s)</th><th>短时斜率</th></tr></thead>
 <tbody>${data.stats.map((a) => `<tr><td>${esc(a.axis.toUpperCase())} <small>${a.axis[0] === 'a' ? 'm/s²' : 'rad/s'}</small></td>${['mean', 'stddev', 'min_adev', 'tau_at_min_s', 'short_slope'].map((k) => `<td>${sig(a[k])}</td>`).join('')}</tr>`).join('')}</tbody></table></div>
 ${notes(data.warnings)}${reportButtons(report)}</section>`;
}
function drawAllan(r) {
  if (r?.kind === 'drift' && $('trenda')) return drawTrend(r);
  if (!$('allan') || r?.kind !== 'noise') return;
  const data = r.result.allan.map((row) => ({
    t: Math.log2(row.tau_s),
    values: ['x', 'y', 'z'].map((k) => Math.log10(row[app.chartMode + k])),
  }));
  const y = data.some((f) => f.values.some(Number.isFinite));
  val('allanUnit', y ? (app.chartMode === 'a' ? 'm/s²' : 'rad/s') : '曲线全为零，对数坐标无法绘制');
  plotLines('allan', data, 'values', data.at(-1).t - data[0].t, { log: true });
}
function poses() {
  const guide = app.guide,
    count = guide === 'train' ? 24 : 10;
  return `<div class="toolbar"><div class="segment">${btn('train', '训练采集', '', guide === 'train' ? 'selected' : '')}${btn('test', '独立验证采集', '', guide === 'test' ? 'selected' : '')}</div>
 ${btn('fixtureOpen', '3D 打印夹具引导', 'fixture', 'secondary')}</div>
 <div class="strip" id="poseFixtureStatus" hidden>夹具引导采集中。<a href="#fixture">查看目标面和放稳进度 →</a></div>
 <div class="split">${modelCard()}<section class="card pad flow">
 <div class="heading"><h2>方向覆盖</h2><span class="tag thin" id="progressCount"></span></div>
 <div class="heading"><div><b class="bigNum" id="poseCount">0</b><span class="muted"> / ${count} 个方向</span></div><span id="progressTime" class="mono"></span></div>
 <div class="progress"><div id="coverage"></div></div>
 <div class="poses">${['+X', '−X', '+Y', '−Y', '+Z', '−Z'].map((x, i) => `<span id="pos${i}">${x}</span>`).join('')}</div>
 <p>${guide === 'train' ? '交替绕三轴平缓翻转，覆盖正负六面和多个斜向。无需按固定顺序。' : '请用另一段连续动作，改变顺序和速度，尽量选择新的倾斜方向。'}</p>
 <div class="flow" style="gap:8px"><strong class="mint" id="guideNext"></strong><div class="strip" id="guideTip">每次放稳 2–4 秒，保持数据连续。</div></div>
 <div class="row">${btn('startPose', '开始采集', 'record', 'solid')}${btn('labNext', '标定实验', 'lab', 'secondary')}${btn('fitNext', '参数辨识', 'arrow', 'ghost')}</div>
 </section></div>
 <section class="card pad flow"><h2>如何获得有效的多姿态数据</h2>${notes(['翻转时保持 USB 连接，避免线缆绷紧。水平转圈不足以约束三个轴。', '实时计数按静止至少 2 秒、方向相距约 10° 初筛。高亮表示靠近对应轴 5° 以内，六面法请对齐每个面。最终以离线检测为准。', '训练建议 24 个方向，独立验证建议 8–12 个方向。达到建议数量后请手动停止。标定磁力计时，请远离磁吸件，在同一位置做三维旋转。'])}</section>`;
}
function updateGuide(f, r) {
  $('poseFixtureStatus').hidden = !r?.guide;
  const active = r && ['train', 'test'].includes(r.role);
  const s = active ? r : session(app.selected[app.guide]);
  const n = s?.poses || 0,
    target = app.guide === 'train' ? 24 : 10;
  val('poseCount', n);
  $('coverage').style.width = Math.min(100, (n * 100) / target) + '%';
  document.querySelectorAll('[data-act="train"],[data-act="test"]').forEach((b) => (b.disabled = !!r));
  for (let i = 0; i < 6; i++) $('pos' + i).classList.toggle('checked', experiments.onFace(s, i));
  const needsFaces = app.guide === 'train' && [0, 1, 2, 3, 4, 5].some((i) => !experiments.onFace(s, i));
  const tip = !active
    ? r
      ? '有其他任务正在记录。'
      : s
        ? `上次选择 · ${s.name}，可继续采集新记录。`
        : '开始采集后，每次放稳 2–4 秒。'
    : n >= target
      ? needsFaces
        ? '已达到建议数量。若要做六面法，请先补全未亮的面。'
        : '已达到建议数量，可停止并保存。'
      : r.still >= 2
        ? '姿态稳定。请平缓转向一个未覆盖的方向。'
        : r.still > 0
          ? `保持静止　${fmt(r.still, 1)} / 2.0 秒`
          : '正在移动或尚未稳定，请放稳设备。';
  val('guideTip', tip);
  const names = ['+X', '−X', '+Y', '−Y', '+Z', '−Z'];
  const next = [4, 1, 2, 0, 3, 5].find((i) => !$('pos' + i).classList.contains('checked'));
  const advice =
    n >= target && !needsFaces
      ? '已达到建议数量'
      : app.guide === 'test'
        ? '换一个此前没用过的斜向姿态'
        : next !== undefined
          ? '尝试让 ' + names[next] + ' 轴竖直朝上'
          : '请尝试新的斜向，交替改变旋转轴';
  if (r?.guide) {
    val('guideNext', '夹具路线 · 已完成 ' + r.guide.done + ' 面');
    val('guideTip', '这里显示通用方向初筛。请按夹具引导的顺序和计时翻面。');
    return;
  }
  val('guideNext', app.source === 'demo' ? '演示模式 · 自动模拟翻转' : advice);

  if (!active && s) {
    val('progressTime', duration(s.duration));
    val('progressCount', `${s.count} 帧`);
  }
}
function fit() {
  return `<div class="split"><section class="card pad flow">${block(1, '选择独立记录')}
 <p>用训练记录拟合参数，再用未参与拟合的动作验证。请选择完整的六轴运动日志，保留转动过程。</p>
 ${selector('train', '训练记录')}${selector('test', '独立验证记录')}
 <div id="fitInfo"></div>
 <div class="row">${btn('runFit', '开始辨识', 'fit', 'solid')}${exampleButton()}</div>
 </section><section class="card pad flow"><h2>计算流程</h2>
 ${[
   ['静止段提取', '检测稳定窗口，按重力方向提取各段均值。'],
   ['加速度计椭球拟合', '估计三轴零偏和对称校正矩阵。至少 12 个分散方向。'],
   ['陀螺仪自校正', '利用完整翻转序列估计三轴零偏和比例。'],
   ['独立验证', '比较新动作中的重力模长和终点倾角误差。'],
 ]
   .map(
     ([h, p], i) =>
       `<div><h3 class="inline"><span class="count">0${i + 1}</span>${h}</h3><p style="margin:6px 0 0 39px">${p}</p></div>`,
   )
   .join('')}
 <div class="strip">结果保存在本机。不会将校正参数写回传感器，也不会改变实时监控读数。</div>
 </section></div><section class="card pad flow"><div class="heading"><h2>最近的辨识结果</h2>${btn('reportNext', '全部报告', 'arrow', 'ghost')}</div>
 ${
   app.lib.reports
     .filter((r) => r.kind === 'fit')
     .slice(0, 3)
     .map(historyRow)
     .join('') || '<p>还没有辨识结果。可加载内置样例，用真实算法运行一次合成数据。</p>'
 }</section>`;
}
function updateFit() {
  const a = session(app.selected.train),
    b = session(app.selected.test);
  const sim = (s) => ['demo', 'example'].includes(s.source);
  const msg =
    !a || !b
      ? '选择两份数据，或载入合成样例。'
      : a.id === b.id
        ? '请为验证选择不同的记录。'
        : sim(a) !== sim(b)
          ? '请勿混用模拟和实测数据。'
          : null;
  $('fitInfo').innerHTML = msg
    ? `<p>${msg}</p>`
    : `<div class="strip ${sim(a) ? 'warning' : ''}">${sim(a) ? '包含模拟记录，结果仅用于演示。' : '请确认两段记录来自同一设备的独立运动。'}<br>训练 ${fmt(a.hz, 1)} Hz · 验证 ${fmt(b.hz, 1)} Hz</div>`;
  document.querySelector('[data-act="runFit"]').disabled = !!msg || app.busy;
}
function reportSource(r) {
  if (r.sim) return '模拟数据 · 仅作演示';
  return r.inputs.some((s) => s.source === 'import') ? '包含导入记录' : '真机记录';
}
function reportTitle(r) {
  return { fit: '多姿态辨识', drift: '温度趋势', calibration: '标定实验', noise: '静置分析' }[r.kind];
}
function historyRow(r) {
  return `<div class="heading"><div><strong>${reportTitle(r)}</strong>　<small>${r.created.slice(0, 19).replace('T', ' ')} · ${reportSource(r)}</small></div>${btn('history' + r.id, '查看', 'arrow', 'secondary')}</div>`;
}
function bars(metric, title, unit) {
  const x = metric.test;
  const max = Math.max(x.raw, x.bias || 0, x.corrected, 1e-12);
  const pass = x.corrected < Math.min(x.raw, x.bias ?? Infinity);
  return `<section class="card pad flow"><h2>${title} <span class="unit">${unit}</span></h2>
 <div class="heading"><span class="bigNum">${sig(x.corrected)}</span><span class="tag ${pass ? 'live' : 'demo'}">${pass ? `较原始下降 ${fmt((1 - x.corrected / x.raw) * 100, 1)}%` : '需复核'}</span></div>
 ${[
   ['raw', '原始'],
   ['bias', '仅扣零偏'],
   ['corrected', '修正后'],
 ]
   .filter(([k]) => Number.isFinite(x[k]))
   .map(
     ([k, l]) =>
       `<div><div class="heading"><span class="muted">${l}</span><span class="mono">${sig(x[k])}</span></div><div class="bar ${k === 'corrected' ? 'good' : ''}"><div style="width:${(100 * x[k]) / max}%"></div></div></div>`,
   )
   .join('')}
 <small>训练集 RMSE　${sig(metric.train.raw)} → ${sig(metric.train.corrected)}</small></section>`;
}
function validation() {
  const all = app.lib.reports;
  if (!all.length)
    return `<section class="card">${empty('还没有分析报告', '在参数辨识中选择训练和验证数据，或先进行静置分析。', 'report')}<div class="row" style="justify-content:center;padding-bottom:28px">${btn('fitNext', '前往辨识', 'arrow', 'solid')}${exampleButton()}</div></section>`;
  const r = all.find((x) => x.id === app.result) || all[0];
  app.result = r.id;
  const v = r.result;
  return `<section class="card pad flow"><div class="heading"><h2>分析报告</h2><span class="tag ${r.sim ? 'demo' : 'live'}">${reportSource(r)}</span></div>
 <select data-field="report" aria-label="选择历史报告">${all.map((t) => `<option value="${t.id}" ${t.id === r.id ? 'selected' : ''}>${reportTitle(t)} · ${t.created.slice(0, 19).replace('T', ' ')} · ${esc(t.inputs[0].name)}</option>`).join('')}</select>
 ${r.inputs.map((s, i) => `<div class="recordMeta longtext"><strong>${r.inputs.length === 1 ? '静置' : i ? '验证' : '训练'}</strong> ${esc(label(s))} · ${fmt(s.hz, 2)} Hz ${v.train_rests != null ? ` · ${i ? v.test_rests : v.train_rests} 个静止段` : ''}</div>`).join('')}</section>
 ${
   r.kind === 'calibration'
     ? experiments.results(r)
     : r.kind !== 'fit'
       ? noiseOutput(r)
       : `<div class="split">${bars(v.accel, '验证集 · 加速度模长 RMSE', 'm/s²')}${bars(v.gyro, '验证集 · 终点倾角 RMSE', '°')}</div>
 <section class="card pad flow"><h2>验证说明与导出</h2>${notes([...v.warnings, '终点倾角衡量重力方向的一致性，无法验证绝对航向、安装外参或磁力计精度。', '报告包含校正参数、处理后的验证数据和独立评分。校正只应用于离线副本。'])}
 ${reportButtons(r)}<div class="row">${link('report', r.id, 'accel_profile.csv', '加速度参数 CSV')}　${link('report', r.id, 'gyro_profile.csv', '陀螺仪参数 CSV')}</div></section>`
 }`;
}

function showDialog(title, html) {
  val('dialogTitle', title);
  $('dialogContent').innerHTML = `<div id="dialogError" class="error" hidden></div>${html}`;
  if (!$('drawer').open) $('drawer').showModal();
}
function openLibrary() {
  const items = app.lib.sessions;
  showDialog(
    '记录库',
    `<div class="toolbar"><p>${items.length} 份本地记录 · CSV</p><div class="row">${exampleButton()}${btn('import', '导入 CSV', 'upload', 'solid')}</div></div>
 <div>${
   items
     .map(
       (
         s,
       ) => `<div class="entry"><div class="row"><span class="tag ${['demo', 'example'].includes(s.source) ? 'demo' : 'live'}">${sources[s.source]}</span>
 <strong class="longtext">${esc(s.name)}</strong>${s.status === 'partial' ? '<span class="amber">未完整结束</span>' : ''}</div>
 <div class="recordMeta">${s.created.slice(0, 19).replace('T', ' ')} · ${roles[s.role]} · ${s.count} 帧 · ${fmt(s.hz, 2)} Hz · ${fmt(s.duration, 1)} s</div>
 <div class="row">${link('record', s.id, 'samples.csv', '六轴 SI')}${experiments.hasField(s) ? link('record', s.id, 'frames.csv', '完整记录') : ''}
 ${s.status === 'ready' ? btn('select' + s.id, '用于' + (s.role === 'static' ? '静置分析' : s.role === 'train' ? '训练' : s.role === 'test' ? '验证' : '静置分析'), 'arrow', 'ghost') : ''}</div></div>`,
     )
     .join('') || empty('暂无记录', '开始采集后，保存的记录将出现在这里。', 'files')
 }</div>`,
  );
}
function render() {
  const page = location.hash.slice(1);
  app.view = Object.hasOwn(views, page) ? page : 'live';
  document.title = views[app.view] + ' · IMU Lab';
  val('title', views[app.view]);
  document.querySelectorAll('nav a').forEach((a) => {
    a.classList.toggle('active', a.hash === '#' + app.view);
    if (a.classList.contains('active')) a.setAttribute('aria-current', 'page');
    else a.removeAttribute('aria-current');
  });
  app.model?.observer?.disconnect();
  fixtureGuide.unmount();
  app.frozen = null;
  if (['train', 'test'].includes(app.rec?.role)) app.guide = app.rec.role;
  $('page').innerHTML =
    '<div class="error" id="actionError" hidden></div>' +
    { live, noise, poses, fixture: fixtureGuide.page, lab: experiments.page, fit, report: validation }[app.view]();
  app.model = $('model') ? new InstrumentModel($('model')) : null;
  if (app.view === 'fixture') fixtureGuide.mount();
  if (app.view === 'fit') updateFit();
  if (app.view === 'lab') experiments.update();
  quality();
  if (app.view === 'noise' && app.noiseReport) $('noiseOutput').innerHTML = noiseOutput(app.noiseReport);
  renderStatus();
  refreshPlots();
  drawAllan(activeReport());
  experiments.mount(activeReport());
}
function activeReport() {
  return app.view === 'noise' ? app.noiseReport : app.lib.reports.find((r) => r.id === app.result);
}
function go(page) {
  $('drawer').close();
  if (location.hash === '#' + page) render();
  else location.hash = page;
}
async function runAnalysis(kind) {
  const p =
    kind !== 'fit'
      ? { kind, static: app.selected.static, crop: kind === 'noise' && !!$('crop')?.checked }
      : { kind, train: app.selected.train, test: app.selected.test };
  if (kind !== 'fit' && !p.static) throw Error('请先选择静置记录。');
  const target = document.querySelector(
    kind === 'drift'
      ? '[data-act="runDrift"]'
      : kind === 'noise'
        ? '[data-act="runNoise"]'
        : '[data-act="runFit"]',
  );
  const original = target.innerHTML;
  app.busy = true;
  target.disabled = true;
  target.textContent = kind === 'drift' ? '正在分析…' : '正在计算，首次需要编译…';
  try {
    const result = await api('analyze', p);
    app.result = result.id;
    await library();
    if (kind !== 'fit' && p.static === app.selected.static) {
      app.noiseReport = result;
      if (app.view === 'noise') {
        $('noiseOutput').innerHTML = noiseOutput(result);
        drawAllan(result);
        $('noiseOutput').scrollIntoView({ behavior: 'smooth', block: 'start' });
      }
    } else if (kind === 'fit' && app.view === 'fit') go('report');
    toast('计算完成，报告已保存在本机');
  } finally {
    app.busy = false;
    if (app.view === 'lab') experiments.update();
    if (app.view === 'fit') updateFit();
    target.disabled = false;
    target.innerHTML = original;
  }
}
async function record(role, limit, name, guided = false) {
  const r = await api('start', { role, limit, name, guided });
  app.orientation = null;
  app.rec = r;
  renderStatus();
  toast(r.source === 'demo' ? '正在记录演示数据' : '只读采集已开始');
}
async function stopRecording() {
  const result = await api('stop', {});
  app.rec = null;
  await processSaved(result.id);
  renderStatus();
}
async function processSaved(uid) {
  if (!uid || uid === app.processed) return;
  app.processed = uid;
  await library();
  const s = session(uid);
  if (!s) return;
  if (s.status !== 'ready') {
    toast('记录未完整结束，可在记录库导出已保存的部分。');
    return;
  }
  if (s.role !== 'live') app.selected[s.role] = s.id;
  if (s.role === 'static') app.noiseReport = null;
  if (s.source === 'demo' && s.role !== 'live' && app.source === 'demo' && !app.rec)
    await changeSource('demo');
  if (['noise', 'poses', 'fixture', 'fit', 'lab'].includes(app.view)) {
    render();
  }
  toast(`已保存 · ${s.count} 帧 · ${fmt(s.duration, 1)} s`);
}
async function changeSource(source) {
  app.frozen = null;
  await api('source', { source });
  app.epoch = -1;
  app.frames = [];
  if ($('pause')) $('pause').innerHTML = icon('pause');
}
async function action(a) {
  clearError();
  if (a.startsWith('fixture')) return fixtureGuide.action(a);
  if (a === 'close') return $('drawer').close();
  if (a === 'help')
    return showDialog(
      '使用指南',
      `<p>启动时先显示演示数据。通过 USB 数据线接入 WT931C，点击「连接设备」，确认顶部显示「真机已连接」。</p>
 <div class="strip">USB 串口设置为 9600 8N1。仅向地址 0x50 发送 Modbus 功能码 03，连续读取时钟和传感器寄存器，不提供配置写入操作。</div>
 ${notes(['实时监控可拖动观察视角，暂停只冻结姿态和曲线，记录仍继续。', '静置测试要求同一姿态、温度稳定且采样间隔偏差不超过 ±1%。完整记录始终保留。', '使用 3D 打印夹具时，打开「夹具引导」查看装配与走线，按朝上面号翻转，每面放稳 3 秒。', '多姿态训练与验证请分两轮独立采集，交替转动三个轴。每次停留 2–4 秒，保留转动过程。', '已有数据可在记录库导入 SI 制 CSV。标定实验支持完整记录和九轴样例。参数辨识使用 Wheel Robotics SysID 离线工具，首次运行需要 C++17 编译器。', '演示模式会根据静置、训练、验证切换模拟轨迹。合成样例可立即运行。', '关闭页面并不会中止正在进行的记录。请先停止并保存，再退出服务。未录制时，真机连接会在页面离线 30 秒后释放。'])}
 <p>记录仅保存在本机，可在记录库下载。惯性工具从当前仓库编译，算法来源见 <a href="https://github.com/ra1mj/sysid_wheel_robotics/tree/8d0f1dd6398ee8119f6a47cded90e8b2fcbb8d25/imu" target="_blank" rel="noreferrer">Wheel Robotics SysID ↗</a></p>`,
    );
  if (a === 'source') return changeSource(app.source === 'device' ? 'off' : 'device');
  if (a === 'demo') return changeSource('demo');
  if (a === 'library') {
    await library();
    return openLibrary();
  }
  if (a === 'import')
    return showDialog(
      '导入传感器记录',
      `<p>支持实验台导出的完整记录 frames.csv（含磁场），或以下六轴 SI 格式 CSV（最后一列温度可省略）。时间为单调递增秒，加速度为保留重力的 m/s²，角速度为 rad/s，温度为 °C。</p>
 <code class="strip longtext">time,ax,ay,az,gx,gy,gz,temperature</code>
 <label>文件<input type="file" accept=".csv,text/csv" id="upload"></label>
 <label>记录用途<select id="importRole"><option value="static">静置分析</option><option value="train">训练</option><option value="test">独立验证</option></select></label>
 <div class="row">${btn('confirmImport', '导入到记录库', 'upload', 'solid')}${btn('library', '返回')}</div>`,
    );
  if (a === 'confirmImport') {
    const file = $('upload').files[0];
    if (!file) throw Error('请选择 CSV 文件。');
    if (file.size > 30 * 1024 * 1024) throw Error('文件太大，请导入 30 MiB 以内的记录。');
    const role = $('importRole').value;
    const imported = await api('import', { role, name: file.name, csv: await file.text() });
    app.selected[role] = imported.id;
    await library();
    app.noiseReport = null;
    go(role === 'static' ? 'noise' : app.view === 'lab' ? 'lab' : 'fit');
    return;
  }
  if (a === 'nineSample') {
    Object.assign(app.selected, await api('examples', { nine_axis: true }));
    await library();
    go('lab');
    toast('已选择两段九轴合成记录，未改变监控源。');
    return;
  }
  if (a === 'acquireTrain' || a === 'acquireTest') {
    app.guide = a === 'acquireTrain' ? 'train' : 'test';
    return go('poses');
  }
  if (a === 'resetCloud') return experiments.reset();
  if (a === 'runCalibration') return experiments.run();
  if (a === 'labNext') return go('lab');
  if (a === 'examples') {
    Object.assign(app.selected, await api('examples', {}));
    await library();
    app.noiseReport = null;
    if ($('drawer').open) openLibrary();
    else if (app.view === 'noise') render();
    else go('fit');
    toast('已选择合成样例，设备参数不会改变。');
    return;
  }
  if (a.startsWith('select')) {
    const s = session(a.slice(6)),
      role = s.role === 'live' ? 'static' : s.role;
    app.selected[role] = s.id;
    app.noiseReport = null;
    go(role === 'static' ? 'noise' : app.view === 'lab' ? 'lab' : 'fit');
    return;
  }
  if (a.startsWith('history')) {
    app.result = a.slice(7);
    go('report');
    return;
  }
  if (a === 'fitNext' || a === 'reportNext') {
    go(a.slice(0, -4));
    return;
  }
  if (a === 'reset') {
    app.model?.reset();
    return;
  }
  if (a === 'pause') {
    app.frozen = app.frozen ? null : app.frames.slice();
    $('pause').innerHTML = icon(app.frozen ? 'play' : 'pause');
    $('pause').title = app.frozen ? '继续实时显示' : '冻结显示，继续采集';
    return;
  }
  if (a.startsWith('span')) {
    app.span = Number(a.slice(4));
    document
      .querySelectorAll('[data-act^="span"]')
      .forEach((b) => b.classList.toggle('selected', b.dataset.act === a));
    refreshPlots();
    return;
  }
  if (a === 'stop' || (app.rec && ['record', 'startStatic', 'startPose'].includes(a))) {
    return stopRecording();
  }
  if (a === 'record') return record('live', 0, '');
  if (a === 'startStatic') return record('static', Number($('seconds').value), $('staticName').value);
  if (a === 'startPose') return record(app.guide, 0, '');
  if (a === 'train' || a === 'test') {
    app.guide = a;
    render();
    return;
  }
  if (a === 'runNoise' || a === 'runDrift' || a === 'runFit') {
    if (app.busy) return;
    if (a !== 'runFit') {
      $('noiseOutput').replaceChildren();
      app.noiseReport = null;
    }
    return runAnalysis(a === 'runFit' ? 'fit' : a === 'runDrift' ? 'drift' : 'noise');
  }
  if (a === 'allanA' || a === 'allanG') {
    app.chartMode = a === 'allanA' ? 'a' : 'g';
    document
      .querySelectorAll('[data-act^="allan"]')
      .forEach((b) => b.classList.toggle('selected', b.dataset.act === a));
    drawAllan(activeReport());
  }
}
document.addEventListener('click', async (e) => {
  const b = e.target.closest('button[data-act]');
  if (!b || b.dataset.running) return;
  b.dataset.running = 1;
  try {
    await action(b.dataset.act);
  } catch (err) {
    failure(err);
  } finally {
    delete b.dataset.running;
  }
});
document.addEventListener('change', (e) => {
  if (e.target.dataset.method) return experiments.toggle(e.target);
  const key = e.target.dataset.field;
  if (!key) return;
  clearError();
  if (key === 'report') {
    app.result = e.target.value;
    render();
    return;
  }
  app.selected[key] = e.target.value;
  if (key === 'static') {
    app.noiseReport = null;
    $('noiseOutput').replaceChildren();
    quality();
  }
  if (app.view === 'fit') updateFit();
  if (app.view === 'lab') experiments.update();
});
window.addEventListener('hashchange', () => {
  render();
  window.scrollTo(0, 0);
});
window.addEventListener('resize', () => {
  refreshPlots();
  drawAllan(activeReport());
  experiments.draw();
});
async function poll() {
  let next = 100;
  try {
    const after = app.frames.at(-1)?.id || 0;
    const r = await api(`state?epoch=${app.epoch}&after=${after}`);
    if (app.epoch !== r.epoch) {
      app.frames = [];
      app.epoch = r.epoch;
      app.frozen = null;
      if ($('pause')) $('pause').innerHTML = icon('pause');
    }
    app.frames.push(...r.frames);
    if (app.frames.length > 800) app.frames.splice(0, app.frames.length - 800);
    app.source = r.source;
    app.rec = r.recording;
    app.offline = false;
    app.orientation = r.orientation;
    if (r.source === 'off') {
      app.frames = [];
      app.frozen = null;
    }
    $('fault').hidden = !r.error;
    val('fault', r.error);
    if (app.saved === null && r.saved && !app.processed && !app.firstPoll) app.processed = r.saved;
    app.firstPoll = true;
    app.saved = r.saved;
    if (r.saved && r.saved !== app.processed) await processSaved(r.saved);
    renderStatus();
    if (!app.frozen) refreshPlots();
    if (document.hidden) next = 1000;
  } catch (e) {
    next = 1400;
    app.offline = true;
    app.orientation = null;
    if (app.view === 'fixture') fixtureGuide.update();
    $('fault').hidden = false;
    val('fault', '本地服务连接中断，请检查实验台进程。' + e.message);
    val('status', '已离线');
    $('status').className = 'tag';
  }
  setTimeout(poll, next);
}
async function init() {
  document
    .querySelectorAll('[data-icon]')
    .forEach((el) => el.insertAdjacentHTML('afterbegin', icon(el.dataset.icon)));
  $('nav').innerHTML = Object.entries(views)
    .map(
      ([key, title], i) =>
        `${i === 0 ? '<small>数据采集</small>' : key === 'lab' ? '<small>离线分析</small>' : ''}<a href="#${key}">${icon(key)}${title}</a>`,
    )
    .join('');
  await Promise.all([library(), fixtureGuide.load()]);
  render();
  poll();
}
init().catch(failure);

$('drawer').addEventListener('close', () => $('dialogContent').replaceChildren());

function trendOutput(r) {
  const d = r.result,
    n = d.points.filter((p) => p.stable).length;
  return `<section class="card pad flow"><div class="heading"><h2>温度与六轴趋势 ${r.sim ? '<span class="tag demo">模拟数据</span>' : ''}</h2>
 <small>稳定窗口 ${n} / ${d.points.length}</small></div>
 <div class="heading"><span>稳定窗口首尾温差　<b class="mono">${fmt(d.delta_temp, 3)} °C</b></span>
 <div class="legend">${keys.map((x, i) => `<b class="axis${i}">● ${x}</b>`).join('')}</div></div>
 ${d.points.some((p) => p.temp != null) ? '<div class="trace"><canvas id="trendTemp"></canvas></div>' : ''}
 <div class="tableWrap"><table><thead><tr><th>稳定窗首尾差</th><th>X</th><th>Y</th><th>Z</th></tr></thead><tbody>
 ${[
   ['a', '加速度 m/s²'],
   ['w', '角速度 rad/s'],
 ]
   .map(
     ([k, title]) =>
       `<tr><td>${title}</td>${keys.map((_, i) => `<td>${sig(d['delta_' + k]?.[i])}</td>`).join('')}</tr>`,
   )
   .join('')}
 </tbody></table></div>
 <p>曲线按记录时间分窗，六轴显示各窗均值相对首个稳定窗的变化。没有稳定窗时以首窗为参考。横轴为距记录起点的秒数。</p>
 <div class="split">${[
   ['a', '加速度变化 m/s²'],
   ['w', '角速度变化 rad/s'],
 ]
   .map(
     ([k, title]) =>
       `<div class="flow"><h3>${title}</h3><div class="trace" style="min-height:170px"><canvas id="trend${k}"></canvas></div></div>`,
   )
   .join('')}</div>
 ${notes(d.warnings)}${reportButtons(r)}</section>`;
}
function drawTrend(r) {
  const a = r.result.points,
    ref = a.find((p) => p.stable) || a[0];
  const series = a.map((p) => ({
    t: p.t,
    tempLine: [p.temp],
    a: p.a.map((v, i) => v - ref.a[i]),
    w: p.w.map((v, i) => v - ref.w[i]),
  }));
  const span = Math.max(0.1, series.at(-1).t);
  plotLines('trendTemp', series, 'tempLine', span, { single: '#53e5c0', trend: true });
  for (const k of ['a', 'w']) plotLines('trend' + k, series, k, span, { trend: true });
}
