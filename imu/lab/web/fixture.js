'use strict';

// The server owns session progress, including while the page is not visible.
// Browsing a step only changes the local illustration.
const fixtureGuide = (() => {
  let config,
    view,
    assembly = false,
    preview = 0,
    recentFace,
    key;
  const opposite = {};
  const cableFaces = ['7', '11', '15'];
  const faceName = (label) => label?.replace('-', '−') || '—';
  const dot = (a, b) => config.normals[a].reduce((v, x, i) => v + x * config.normals[b][i], 0);
  const adjacent = (a, b) => a !== b && dot(a, b) > 0.707;
  const button = (action) => document.querySelector(`[data-act="fixture${action}"]`);
  const steps = () => config[app.guide];
  const recording = () => (app.rec?.guide ? app.rec : null);
  const fromDemo = () => app.source === 'demo';

  async function load() {
    config = await api('fixture');
    const labels = Object.keys(config.normals);
    for (const name of labels) opposite[name] = labels.find((b) => dot(name, b) < -0.9999);
  }

  // A wrong placement may be several edges from the target. Do not send the
  // user through either reserved face, even for a shorter path.
  function route(from, to) {
    const paths = [[from]];
    const seen = new Set([from]);
    for (const path of paths) {
      if (path.at(-1) === to) return path;
      for (const label of config.train) {
        if (!seen.has(label) && adjacent(path.at(-1), label)) {
          paths.push([...path, label]);
          seen.add(label);
        }
      }
    }
    return [to];
  }

  function page() {
    if (!config) return '<div class="strip">正在载入夹具路线…</div>';
    if (recording()) app.guide = app.rec.role;
    if (preview >= steps().length) preview = 0;
    const toolbar = `<div class="toolbar fixtureTools">
      <div class="segment" aria-label="夹具路线">
      ${btn('fixtureTrain', '训练 · 24 面', '', app.guide === 'train' ? 'selected' : '')}
      ${btn('fixtureTest', '独立验证 · 10 面', '', app.guide === 'test' ? 'selected' : '')}
      </div>
      ${assembly ? btn('fixtureReady', '返回翻面引导', 'arrow', 'secondary') : btn('fixtureAssembly', '装配与走线', 'help', 'secondary')}
    </div>`;
    if (assembly) return toolbar + window.fixtureAssembly();
    return (
      toolbar +
      `
    <div class="fixtureBoard">
      <section class="card fixtureViewer">
        <div class="heading"><h2>${icon('fixture')}翻面示意</h2>
         <div class="row"><span id="fxMove" class="mono"></span>
         ${btn('fixtureReset', '<span class="fxSr">复位视角</span>', 'reset', 'icon')}</div></div>
        <canvas id="fxCanvas" aria-label="夹具翻面三维示意，可拖动查看"></canvas>
        <div class="fxViewerBar"><small>可拖动 · 视角随步骤调整</small>${btn('fixtureReplay', '演示翻面', 'play', 'secondary')}</div>
      </section>
      <section class="card fxTask">
        <div class="heading"><h2 id="fxStep"></h2><span class="tag" id="fxMode"></span></div>
        <div class="fxFaces">
          <div><small>目标朝上</small><b id="fxTarget" class="mint"></b></div>
          <div><small>贴桌面</small><b id="fxBase"></b></div>
          <div><small>识别朝上</small><b id="fxObserved"></b></div>
        </div>
        <div id="fxCommand" role="status"></div>
        <div id="fxAdvice"></div>
        <div class="fxHold">
          <div class="heading"><span id="fxAlignment"></span><span id="fxSeconds" class="mono"></span></div>
          <div class="progress"><div id="fxFill"></div></div>
        </div>
        <div class="row fxActions">${btn('fixtureStart', '开始采集', 'record', 'solid')}
        ${btn('fixtureContinue', '去独立验证', 'arrow', 'secondary')}
        ${btn('labNext', '标定实验', 'lab', 'secondary')}</div>
      </section>
    </div>
    <section class="card fxRoute">
      <div class="heading"><h2>逐面路线 <span class="tag thin" id="fxProgress"></span></h2>
      <div class="row" id="fxBrowse">${btn('fixturePrev', '上一步', '', 'secondary')}${btn('fixtureNext', '下一步', 'arrow', 'secondary')}</div>
      <small id="fxClock"></small></div>
      <div id="fxCells" class="fxCells ${app.guide}">${steps()
        .map(
          (name, i) =>
            `<button type="button" data-act="fixtureStep${i}" aria-label="第 ${i + 1} 步，${faceName(name)} 朝上"><span>${String(i + 1).padStart(2, '0')}</span><b>${faceName(name)}</b></button>`,
        )
        .join('')}</div>
      <p id="fxInfo"></p>
    </section>
    <section class="fxNotes">
      <div><h3>${icon('poses')}看朝上的标记</h3><p>数字下方有横线，跳过 A 和 B。${app.guide === 'test' ? '复测前让 +Z 朝上，在桌上水平转 180°。另录一轮，重用部分方向。' : '首面 +Z 朝上，Type-C 对准 −Y。保持连续录制，中途不用按键。'}</p></div>
      <div><h3>${icon('plug')}注意 B 口走线</h3><p>7、11、15 朝上时，出线口离桌面最近。先将软线拨到侧边，松手确认整面贴平。</p></div>
      <div><h3>${icon('angle')}如何判定</h3><p>按静止时的重力方向估计面号。偏差不超过 ${config.align}° 并连续放稳 ${config.seconds} 秒才计入。无法检测桌面接触或水平转角。</p></div>
    </section>`
    );
  }

  function mount() {
    if (!$('fxCanvas')) return;
    view = new window.FixtureView($('fxCanvas'), config.normals);
    key = recentFace = null;
  }
  function unmount() {
    view?.destroy();
    view = null;
  }
  function update() {
    if (app.view !== 'fixture' || !config) return;
    const rec = recording();
    if (rec && rec.role !== app.guide) {
      app.guide = rec.role;
      preview = 0;
      render();
      return;
    }
    for (const what of ['Train', 'Test']) if (button(what)) button(what).disabled = !!app.rec;
    if (!view) return;
    const seq = steps();
    const total = seq.length;
    const done = rec?.guide.done ?? 0;
    const finished = done >= total;
    const i = rec ? Math.min(done, total - 1) : preview;
    const target = seq[i],
      before = seq[i - 1],
      next = seq[i + 1];
    const demo = fromDemo();
    const waiting = !app.source || app.source === 'off' || !app.frames.length;
    const sample = waiting || app.offline || (demo && !rec) ? null : app.orientation;
    const face = sample?.face;
    const angle = sample?.angle;
    const hold = finished ? config.seconds : rec?.guide.hold || 0;
    const saved = session(app.selected[app.guide]) || app.lib.sessions.find(s=>s.role===app.guide && s.guide && s.status==='ready');
    const completed = !rec && saved?.guide?.done === total;
    const shown = faceName(target);
    const live = !!rec && !finished;
    if (!live) recentFace = null;
    else if (face) recentFace = face;
    const origin = finished ? target : live && recentFace ? recentFace : before || target;
    const path = route(origin, target);
    const from = path[0],
      to = path[1] || target;
    const move = from !== to;
    const degrees = move ? ((Math.acos(dot(from, to)) * 180) / Math.PI).toFixed(1).replace('.0', '') : '';
    const mode = app.offline
      ? '服务已离线'
      : rec
        ? demo
          ? '演示采集中'
          : '真机采集中'
        : demo
          ? '路线预览 · 演示'
          : '路线预览';
    val('fxMode', mode);
    $('fxMode').className = 'tag ' + (demo ? 'demo' : rec ? 'live' : 'blue');
    val('fxStep', finished ? '本轮已完成' : `第 ${i + 1} 步　/　${total}`);
    val('fxTarget', shown);
    val('fxBase', faceName(opposite[target]));
    val('fxObserved', faceName(face));
    $('fxObserved').className = face ? (face === target && angle <= config.align ? 'mint' : 'amber') : 'muted';
    val('fxProgress', rec ? `${done} / ${total} 已完成` : '预览');
    val('fxClock', rec ? `${duration(rec.duration)} · ${rec.count} 帧` : '');
    $('fxClock').hidden = !rec;
    $('fxBrowse').hidden = !!rec;
    button('Prev').disabled = i === 0;
    button('Next').disabled = i === total - 1;
    const stateKey = [rec?.id, done, i, from, to].join(':');
    if (key !== stateKey) {
      key = stateKey;
      view.set(from, to);
      val('fxMove', move ? `${faceName(from)} → ${faceName(to)}　${degrees}°` : `${shown} 朝上`);
      button('Replay').hidden = !move && (!!rec || !next);
      button('Replay').innerHTML = icon('play') + (move ? '演示翻面' : '预演下一步');
      for (const [j, b] of Array.from($('fxCells').children).entries()) {
        b.disabled = !!rec;
        b.classList.toggle('done', j < done);
        b.setAttribute('aria-current', j === i && !finished ? 'step' : 'false');
        b.querySelector('span').textContent = j < done ? '✓' : String(j + 1).padStart(2, '0');
      }
    }
    let command = i === 0 ? '先让 +Z 面朝上' : `将 ${shown} 面翻到上方`;
    let advice = move
      ? `沿底部 ${faceName(opposite[from])} 和 ${faceName(opposite[to])} 两面的共棱翻转 ${degrees}°。`
      : app.guide === 'test'
        ? '起始摆正后，在桌面水平转 180°，再开始新一轮记录。'
        : '只看朝上面号。让 −Z 贴桌，松手后检查有无晃动。';
    let warning = false;
    if (app.offline) {
      command = '与本地服务失去连接';
      advice = '暂停翻面，等待重新连接后核对进度。';
      warning = true;
    } else if (app.rec && !rec) {
      command = '另一项采集正在进行';
      advice = '本页可预览路线。结束当前录制后再开始夹具采集。';
    } else if (finished) {
      command = '全部放稳，请停止并保存';
      advice = app.guide === 'train' ? '保存后切换到独立验证，再录一轮。' : '保存后在标定实验中核对两段记录。';
    } else if (rec && face === target) {
      if (angle > config.align) {
        command = `已识别 ${shown}，请检查贴合`;
        advice = `偏差超过 ${config.align}°。检查线缆、桌面与安装方向，先不要翻面。`;
        warning = true;
      } else {
        command = `${shown} 已对准，保持静止`;
        advice = next
          ? `放稳后自动进入 ${faceName(next)} 面。等待提示再翻动。`
          : '这是最后一面，等待计时完成后再保存。';
      }
    } else if (rec && (face === 'A' || face === 'B')) {
      command = `${face} 是预留面，不计入采集`;
      advice = `先移到 ${faceName(to)} 面朝上，目标为 ${shown}。检查 B 口线缆。`;
      warning = true;
    } else if (rec && path.length > 2) {
      command = `先翻到 ${faceName(to)}，再到 ${shown}`;
      advice = `回到目标的路线　${path.map(faceName).join(' → ')}。中间面不计数。`;
      warning = true;
    } else if (rec && face && face === before) {
      command = `✓ ${faceName(before)} 已完成，翻到 ${shown} 面`;
    } else if (rec && face && face !== before) {
      command = `当前 ${faceName(face)}，请翻到 ${shown}`;
      warning = true;
    } else if (rec && !face && !move) {
      command = `让 ${shown} 面朝上并放稳`;
      advice = '尚未识别稳定面号。请检查底面是否贴平、传感器是否松动。';
    }
    if (!app.offline && !finished && [target, to, face].some((v) => cableFaces.includes(v))) {
      advice += '　注意 B 口，先把软线拨到侧面。';
      warning = true;
    }
    if (rec && move && !app.offline && !finished) advice += '　看图中绿色面号，向上翻。';
    val('fxCommand', command);
    val('fxAdvice', advice);
    $('fxAdvice').classList.toggle('amber', warning);
    val(
      'fxAlignment',
      face
        ? `与 ${faceName(face)} 面偏差 ${fmt(angle, 1)}°`
        : app.offline
          ? '已离线'
          : waiting
            ? '未连接设备'
            : demo && !rec
              ? '演示会自动翻面'
              : '等待稳定朝向',
    );
    val(
      'fxSeconds',
      finished ? '全部完成' : `放稳 ${fmt(Math.floor(hold * 10) / 10, 1)} / ${config.seconds} 秒`,
    );
    $('fxFill').style.width = `${(100 * hold) / config.seconds}%`;
    const start = button('Start');
    const caption = rec ? '停止并保存' : demo ? '开始演示采集' : '开始夹具采集';
    if (start.textContent.trim() !== caption) start.innerHTML = icon(rec ? 'stop' : 'record') + caption;
    start.className = rec ? (finished ? 'solid' : 'danger') : 'solid';
    start.disabled = app.offline || (!rec && (waiting || !!app.rec));
    button('Continue').hidden = app.guide !== 'train' || !completed || !!app.rec;
    const last =
      !app.rec && saved?.guide
        ? `上次${sources[saved.source]}记录完成 ${saved.guide.done} / ${total} 面。`
        : '';
    val(
      'fxInfo',
      rec
        ? finished
          ? '数据仍在录制，保存后可进入下一轮或标定实验。'
          : `${demo ? '正在模拟翻转。' : ''}严格按顺序计数，错面、晃动或采样中断会重计当前面。${next ? '下一面　' + faceName(next) : '最后一面'}`
        : last + `点击面号可预览，开始采集后从 +Z 重新计数。${demo ? '要用实物，请先点击「连接设备」。' : ''}`,
    );
  }

  async function action(a) {
    if (a === 'fixtureOpen') {
      preview = 0;
      assembly = false;
      go('fixture');
      return;
    }
    if (a === 'fixtureAssembly' || a === 'fixtureReady') {
      assembly = a === 'fixtureAssembly';
      render();
      window.scrollTo(0, 0);
      return;
    }
    if (a === 'fixtureReset') return view.reset();
    if (a === 'fixtureStart') {
      if (recording()) return stopRecording();
      if (app.rec || app.offline) return;
      preview = 0;
      await record(
        app.guide,
        0,
        '夹具 · ' + roles[app.guide] + ' · ' + new Date().toLocaleString('zh-CN'),
        true,
      );
      return;
    }
    if (a === 'fixtureReplay' && view.angle) return view.play();
    if (app.rec) return;
    if (a === 'fixtureTrain' || a === 'fixtureTest' || a === 'fixtureContinue') {
      app.guide = a === 'fixtureTrain' ? 'train' : 'test';
      preview = 0;
      render();
      return;
    }
    if (a.startsWith('fixtureStep')) preview = Number(a.substring('fixtureStep'.length));
    else if (a === 'fixturePrev') preview--;
    else if (a === 'fixtureNext' || a === 'fixtureReplay') preview++;
    else return;
    preview = Math.max(0, Math.min(steps().length - 1, preview));
    update();
    if (a === 'fixtureReplay' || a === 'fixtureNext') view.play();
  }
  return { load, page, mount, unmount, update, action };
})();
