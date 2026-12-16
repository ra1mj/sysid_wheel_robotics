'use strict';

// The two inputs share a single time base per recording. Visuals are only
// projections of validation data. Parameters and scores come from the server.
const experiments = (() => {
  const definitions = {
    six: ['六面法', '正负六面 · 每面尽量水平，偏差不超过 5°', 'poses'],
    ellipsoid: ['加速度计椭球拟合', '至少 12 个分散方向 · 建议 24 个', 'fit'],
    gyro: ['陀螺仪自标定', '保留连续翻转 · 交替绕三轴旋转', 'live'],
    mag: ['磁力计标定', '三维转动 · 比较硬铁与软铁修正', 'magnet'],
  };
  const enabled = new Set(Object.keys(definitions));
  const faceNames = ['+X', '-X', '+Y', '-Y', '+Z', '-Z'];
  const hasField = (s) => s && (s.magnetic ?? ['demo', 'device'].includes(s.source));
  const onFace = (s, i) =>
    s?.faces
      ? s.faces.includes(i)
      : !!s?.directions?.some((d) => d[i >> 1] * (i % 2 ? -1 : 1) >= Math.cos(Math.PI / 36));
  const simulated = (s) => ['demo', 'example'].includes(s.source);
  const name = (k) => definitions[k][0];
  const button = (a) => document.querySelector('[data-act="' + a + '"]');

  function page() {
    const past = app.lib.reports.filter((r) => r.kind === 'calibration');
    return `<div class="toolbar"><p>只在训练集估计参数，用另一段运动检验效果。所有修正都保存在本机。</p>
      ${btn('nineSample', '载入九轴样例', 'play', 'secondary')}</div>
      <div class="split labSetup">
      <section class="card pad flow">${block(1, '选择两段记录')}
      ${selector('train', '训练记录')}${selector('test', '独立验证记录')}
      <div id="labInput" class="flow" aria-live="polite"></div>
      <div class="row">${btn('acquireTrain', '采集训练', 'record', 'secondary')}${btn('acquireTest', '采集验证', 'record', 'secondary')}${btn('fixtureOpen', '夹具引导', 'fixture', 'ghost')}</div>
      </section>
      <section class="card pad flow"><div class="heading">${block(2, '选择标定算法')}<span id="labCount" class="tag thin"></span></div>
      <div class="labMethods">${Object.entries(definitions)
        .map(
          ([k, [title, hint, key]]) => `<label class="labOption">${icon(key)}
      <span><b>${title}</b><small>${hint}</small></span>
      <input type="checkbox" data-method="${k}" ${enabled.has(k) ? 'checked' : ''}></label>`,
        )
        .join('')}</div>
      <button class="solid labRun" data-act="runCalibration" disabled>${icon('lab')}开始标定实验</button></section></div>
      <section class="card pad flow"><div class="heading"><h2>${icon('shield')}采集提示</h2><span class="tag live">只读 · 离线修正</span></div>
      <div class="labTips"><div><b>训练 · 24 个方向</b><p>自由采集可先做正负六面，再加斜向。使用 3D 打印夹具时，按<a href="#fixture">逐面引导</a>操作，每面放稳 3 秒。</p></div>
      <div><b>验证 · 另录 8–12 个方向</b><p>使用夹具可按 10 面复测路线另录一轮。自由采集时尽量选新的倾角，改变顺序和转轴。</p></div>
      <div><b>磁场 · 在同一位置旋转</b><p>远离电脑、磁吸件和电机。围绕三轴缓慢翻转，保持两次采集的磁场环境一致。</p></div></div></section>
      ${past.length ? `<section class="card pad flow"><h2>最近的标定实验</h2>${past.slice(0, 3).map(historyRow).join('')}</section>` : ''}`;
  }

  function update() {
    if (!$('labInput')) return;
    const a = session(app.selected.train),
      b = session(app.selected.test);
    const invalid =
      !a || !b
        ? '请选择两段记录，或载入九轴样例体验完整流程。'
        : a.id === b.id
          ? '请为验证集另选一份独立记录。'
          : simulated(a) !== simulated(b)
            ? '请勿混用模拟数据和实测记录。'
            : '';
    const noMag = a && b && (!hasField(a) || !hasField(b));
    const msg =
      invalid || (simulated(a) ? '模拟记录仅用于验证算法流程。' : '请确认两次动作由同一设备独立采集。');
    const status = [msg];
    if (!invalid && noMag && enabled.has('mag'))
      status.push('缺少磁场列。请导入完整记录，或仅运行惯性算法。');
    if (
      !invalid &&
      enabled.has('six') &&
      a.count &&
      a.directions?.length &&
      faceNames.some((_, i) => !onFace(a, i))
    )
      status.push(
        '六面初筛缺少 ' + faceNames.filter((_, i) => !onFace(a, i)).join('、') + '。可继续检查其他算法。',
      );
    for (const item of [a,b]) {
      if (item?.guide && item.guide.done < (item.role === 'train' ? 24 : 10)) {
        status.push('夹具' + (item.role === 'train' ? '训练' : '复测') + '路线未走完，已完成 ' + item.guide.done + ' 面。请检查数据覆盖。');
      }
    }
    if (!enabled.size) status.push('请至少选择一种算法。');
    let preview = '';
    if (a && b && !invalid) {
      const info = [a, b]
        .map(
          (s, i) =>
            `<span>${i ? '验证' : '训练'} · ${fmt(s.hz, 1)} Hz · ${hasField(s) ? '九轴' : '六轴'}</span>`,
        )
        .join('');
      preview = `<div class="labInputMeta">${info}</div>`;
      if (enabled.has('six') && a.directions?.length) {
        preview += `<div class="flow labFaces"><small>训练朝向初筛 · 以离线静止段为准</small><div class="poses">${faceNames.map((k, i) => `<span class="${onFace(a, i) ? 'checked' : ''}">${k}</span>`).join('')}</div></div>`;
      }
    }
    $('labInput').innerHTML =
      preview +
      `<div class="strip ${(invalid && a && b) || (!invalid && (simulated(a) || status.length > 1)) ? 'warning' : ''}">${status.join('<br>')}</div>`;
    val('labCount', enabled.size + ' / 4');
    const run = button('runCalibration');
    run.disabled =
      !!invalid || app.busy || !enabled.size || (noMag && enabled.size === 1 && enabled.has('mag'));
    for (const e of document.querySelectorAll('.labSetup select, [data-method]')) e.disabled = app.busy;
    button('nineSample').disabled = app.busy;
    run.innerHTML = app.busy ? '正在分析，请稍候…' : icon('lab') + '开始标定实验';
  }

  function toggle(el) {
    if (el.checked) enabled.add(el.dataset.method);
    else enabled.delete(el.dataset.method);
    clearError();
    update();
  }

  async function run() {
    if (app.busy) return;
    const params = {
      kind: 'calibration',
      train: app.selected.train,
      test: app.selected.test,
      methods: [...enabled],
    };
    app.busy = true;
    update();
    try {
      const report = await api('analyze', params);
      await library();
      app.result = report.id;
      if (app.view === 'lab') go('report');
      toast(
        Object.keys(report.result.errors).length
          ? '部分算法未完成，请查看报告中的原因。'
          : '实验完成，已保存报告。',
      );
    } finally {
      app.busy = false;
      if (app.view === 'lab') update();
      if (app.view === 'fit') updateFit();
    }
  }

  const number = (v) => (Number.isFinite(v) ? String(Number(v.toPrecision(5))) : '—');
  const tuple = (v) => v.map(number).join('　');
  const metric = (r, k) => {
    const d = r.result[k];
    const type = k === 'mag' ? '磁场相对模长' : k === 'gyro' ? '终点倾角' : '重力模长';
    const unit = k === 'mag' ? '%' : k === 'gyro' ? '°' : 'm/s²';
    const mid = k === 'mag' ? d.sphere : d.bias_only;
    const pct = d.raw > 0 ? (1 - d.corrected / d.raw) * 100 : null;
    const pass = d.corrected < Math.min(d.raw, mid ?? Infinity) && (d.warnings || []).length === 0;
    const value = pass && pct !== null ? `较原始下降 ${pct < 0.01 ? '<0.01' : fmt(pct, 2)}%` : '需复核';
    const rows = [
      ['原始', d.raw],
      [k === 'mag' ? '仅硬铁' : '仅扣零偏', mid],
      ['修正后', d.corrected],
    ].filter(([, v]) => Number.isFinite(v));
    const top = Math.max(1e-15, ...rows.map(([, v]) => v));
    const param = (label, v) => `<div><small>${label}</small><div class="labValues">${v}</div></div>`;
    return `<section class="card pad flow labMetric">
      <div class="heading"><h2>${icon(definitions[k][2])}${name(k)}</h2>
      <span class="tag ${pass ? 'live' : 'demo'}">${esc(value)}</span></div>
      <div><small>验证集 · ${type} RMSE</small>
      <div class="bigNum">${number(d.corrected)} <span class="unit">${unit}</span></div></div>
      <div class="labBars">${rows.map(([n, v], i) => `<div><span>${n}</span><div class="bar ${i === rows.length - 1 ? 'good' : ''}"><div style="width:${(v / top) * 100}%"></div></div><span>${number(v)}</span></div>`).join('')}</div>
      ${k === 'gyro' ? `<small>倾角参考采用${name(d.accel_method)} · ${d.test_rests} 个验证静止段</small>` : ''}
      ${k === 'mag' ? `<small>方向覆盖 · 训练 ${d.train_coverage}/6　验证 ${d.test_coverage}/6</small>` : ''}
      ${d.warnings.length ? notes(d.warnings) : ''}
      <details><summary>查看参数与数据</summary><div class="flow">
      ${param((k === 'mag' ? '硬铁偏置 · 原始计数' : k === 'gyro' ? '零偏 · rad/s' : '零偏 · m/s²') + ' · XYZ', tuple(d.bias))}
      ${d.matrix ? param('校正矩阵 · 左乘去偏后的列向量', d.matrix.map(tuple).join('<br>')) : param('三轴比例 · 去偏后逐轴相除', tuple(d.scale))}
      ${k === 'mag' ? param('仅硬铁模型偏置 · 原始计数', tuple(d.sphere_bias)) : ''}
      ${k === 'six' ? '<small>参数 CSV 保存的是校正矩阵，对角线为上述比例的倒数。</small>' : ''}
      <div class="row">${link('report', r.id, k + '_profile.csv', '参数 CSV')}${link('report', r.id, k + '_corrected.csv', '修正数据 CSV')}</div>
      </div></details></section>`;
  };

  function results(r) {
    const d = r.result,
      done = d.methods.filter((k) => d[k]);
    const errors = new Map();
    for (const [k, why] of Object.entries(d.errors)) errors.set(why, [...(errors.get(why) || []), name(k)]);
    const diagnosis = [...errors]
      .map(
        ([why, names]) => `<div class="strip warning"><b>${names.join('、')}未完成</b><br>${esc(why)}</div>`,
      )
      .join('');
    const pair = d.six && d.ellipsoid;
    const best = pair && (d.six.corrected < d.ellipsoid.corrected ? '六面法' : '椭球法');
    const compare = pair
      ? Math.min(d.six.corrected, d.ellipsoid.corrected) >= d.six.raw
        ? '两种方法都没有降低验证误差，建议保留原始读数。'
        : d.six.corrected === d.ellipsoid.corrected
          ? '两种加速度算法的误差相同。'
          : `在同一组验证姿态上，${best}的重力模长误差更低。`
      : '';
    return `<section class="card pad flow">
       <div class="heading"><h2>验证集对比</h2><span class="tag ${errors.size ? 'demo' : 'live'}">完成 ${done.length} / ${d.methods.length}</span></div>
       ${compare ? `<div class="row"><strong>${compare}</strong>${link('report', r.id, 'accel_validation.csv', '各姿态误差 CSV')}</div>` : ''}
       <small>仅比较同一物理量的均方根误差，越低越好。重力方向和磁场模长均无法验证绝对航向。</small>
       ${diagnosis}
       <div class="row">${link('report', r.id, 'report.zip', '下载完整报告', 'btn solid')}${link('report', r.id, 'comparison.csv', '对比 CSV', 'btn secondary')}${link('report', r.id, 'report.md', '摘要 MD', 'btn secondary')}${btn('labNext', '返回标定实验', 'arrow', 'ghost')}</div>
     </section>
     <div class="split labResults">${done.map((k) => metric(r, k)).join('')}</div>
     ${
       d.mag
         ? `<section class="card pad flow">
     <div class="heading"><h2>${icon('magnet')}磁场点云</h2>${btn('resetCloud', '复位视角', 'reset', 'secondary')}</div>
     <div class="labClouds">${['原始 · 按训练模长归一化', '硬铁与软铁修正后'].map((title, i) => `<div><span>${title}</span><canvas id="cloud${i}" aria-label="${title}磁场三维点云" tabindex="0"></canvas></div>`).join('')}</div>
     <small>拖动任意点云或使用方向键，同步旋转视角。网格代表单位球，绘制 ${d.mag.points.length} 个验证样本，评分使用全部 ${d.mag.test_count} 帧。</small>
     </section>`
         : ''
     }`;
  }
  let view = null;
  function draw() {
    if (!view || !$('cloud0')) return;
    const { yaw, pitch, points, extent } = view;
    const cy = Math.cos(yaw),
      sy = Math.sin(yaw),
      cp = Math.cos(pitch),
      sp = Math.sin(pitch);
    for (const [i, key] of ['raw', 'corrected'].entries()) {
      const c = $('cloud' + i),
        w = c.clientWidth,
        h = c.clientHeight,
        r = (Math.min(w, h) * 0.445) / extent;
      const dpi = Math.min(devicePixelRatio || 1, 2);
      c.width = Math.round(w * dpi);
      c.height = Math.round(h * dpi);
      const ctx = c.getContext('2d');
      ctx.setTransform(dpi, 0, 0, dpi, 0, 0);
      const map = ([x, y, z]) => {
        const u = cy * x - sy * y,
          v = sy * x + cy * y;
        return [w / 2 + r * u, h / 2 - r * (cp * z + sp * v), cp * v - sp * z];
      };
      const circle = (x, y, radius, fill) => {
        ctx.beginPath();
        ctx.arc(x, y, radius, 0, 2 * Math.PI);
        ctx.fillStyle = fill;
        ctx.fill();
      };
      circle(w / 2, h / 2, r, '#142333');
      function stroke(path, color, width = 1) {
        ctx.strokeStyle = color;
        ctx.lineWidth = width;
        ctx.beginPath();
        for (const xyz of path) {
          const [x, y] = map(xyz);
          ctx.lineTo(x, y);
        }
        ctx.stroke();
      }
      for (let j = 0; j < 8; j++) {
        const lon = (j * Math.PI) / 8;
        stroke(
          Array.from({ length: 81 }, (_, i) => {
            const t = (i * Math.PI) / 40;
            return [Math.cos(t) * Math.cos(lon), Math.cos(t) * Math.sin(lon), Math.sin(t)];
          }),
          '#273c51',
        );
      }
      for (let j = -3; j <= 3; j++) {
        const lat = (j * Math.PI) / 8;
        stroke(
          Array.from({ length: 81 }, (_, i) => {
            const t = (i * Math.PI) / 40;
            return [Math.cos(t) * Math.cos(lat), Math.sin(t) * Math.cos(lat), Math.sin(lat)];
          }),
          '#273c51',
        );
      }
      for (const [idx, label] of keys.entries()) {
        const end = [0, 0, 0];
        end[idx] = 1.1;
        stroke([[0, 0, 0], end], colors[idx] + '77');
        const [x, y] = map(end);
        ctx.fillStyle = colors[idx];
        ctx.font = '11px ui-monospace,monospace';
        ctx.fillText(label, x + 2, y - 2);
      }
      for (const [x, y, z] of points.map((p) => map(p[key])).sort((a, b) => a[2] - b[2])) {
        const fill = i ? '#53e5c0' : '#ffb877';
        circle(x, y, z >= 0 ? 2.4 : 1.55, fill + (z >= 0 ? 'e6' : '74'));
      }
    }
  }
  function reset() {
    if (!view) return;
    view.yaw = -0.68;
    view.pitch = 0.37;
    draw();
  }
  function mount(report) {
    view = null;
    if (!$('cloud0')) return;
    const points = report.result.mag.points;
    const extent = Math.max(
      1.16,
      ...points.flatMap((p) => [Math.hypot(...p.raw), Math.hypot(...p.corrected)]),
    );
    view = { points, extent };
    reset();
    for (const c of [$('cloud0'), $('cloud1')]) {
      let start;
      c.onpointerdown = (e) => {
        c.setPointerCapture(e.pointerId);
        start = [e.clientX, e.clientY, view.yaw, view.pitch];
      };
      c.onpointermove = (e) => {
        if (!start || !c.hasPointerCapture(e.pointerId)) return;
        view.yaw = start[2] + (e.clientX - start[0]) * 0.012;
        view.pitch = start[3] - (e.clientY - start[1]) * 0.012;
        draw();
      };
      c.onlostpointercapture = () => {
        start = null;
      };
      c.onkeydown = (e) => {
        if (!['ArrowLeft', 'ArrowRight', 'ArrowUp', 'ArrowDown'].includes(e.key)) return;
        e.preventDefault();
        view.yaw += 0.14 * ((e.key === 'ArrowRight') - (e.key === 'ArrowLeft'));
        view.pitch += 0.14 * ((e.key === 'ArrowUp') - (e.key === 'ArrowDown'));
        draw();
      };
    }
  }
  return { page, update, toggle, run, results, draw, reset, mount, hasField, onFace };
})();
