'use strict';

(() => {
  const steps = [
    {
      name: '试配',
      image: 'fit',
      alt: '一对试配件，左边是带定位柱的底座，右边是带孔的上盖',
      caption: '01 试配件 · 左侧有柱，右侧有孔',
      title: '先用试配件检查松紧',
      tasks: [
        '清除毛刺，接好 Type-C 线。让 IMU 的 <b>+Z 朝上</b>，放进带定位柱的一侧，检查插头能否插到底。',
        '试合另一半。托座宽 30.8 mm，合盖净高 9 mm。若顶面有间隙，在中央加约 1 mm 的非磁性软垫，避开接口和安装耳。',
        '若左右晃动，在相对两侧对称加薄垫片。确认合盖平整、设备不晃，再取出 IMU。',
      ],
      note: '试配件只用来检查尺寸。正式装配时，直接把 IMU 放进 02 底座。',
    },
    {
      name: '理线',
      image: 'route',
      alt: '俯视底座，橙色线缆从中央的 Type-C 插头自然弯向左前方的 B 槽',
      caption: '02 底座 · 橙色表示 Type-C 线',
      title: '让软线从 B 口引出',
      tasks: [
        '俯视底座，把 B 槽转到左前方，两根定位柱靠后。让 <b>+Z 朝上，Type-C 朝向自己（−Y）</b>，对准各轴放入 IMU。',
        '插头留在壳内。把软线从接缝放进 7.2 mm 宽的槽，向下滑到 B 面直径 12 mm 的圆孔。',
        '壳内预留约 7 cm 软线，让它自然弯曲，避开定位柱和接缝。设计按插头伸出不超过 25 mm 估算。',
      ],
      note: '若护套顶住外壳、接头受力或线缆夹在接缝里，先重新理线或换短头软线，切勿强折。',
      warning: true,
    },
    {
      name: '合盖',
      image: 'closed',
      alt: '浅色上盖与蓝色底座对齐，四个侧面的贴胶带凹槽都跨过水平接缝',
      caption: '03 上盖 · 浅色上盖与蓝色底座对齐',
      title: '对齐定位柱，贴好四侧',
      tasks: [
        '把上盖的两个偏置孔对准底座定位柱，让四个导向舌进入上盖内侧，轻压合盖。检查接缝齐平、软线不受压。',
        '准备 <b>4 条约 18 × 30 mm 的薄胶带</b>。在 +X、−X、+Y、−Y 的凹槽中各贴一条，让长边跨过接缝。',
        '用指腹沿支撑面轻扫。胶带要完全落在 0.6 mm 深的凹槽内，不能翘边或高出支撑面。',
      ],
      note: '定位柱只负责对齐。贴牢后再翻面，避免夹具松开。磁场标定时请远离磁吸件。',
    },
    {
      name: '翻面',
      image: 'exit',
      alt: '底座的 B 面有一处圆形出线口，窄槽从圆孔向上连通到接缝',
      caption: 'B 口近景 · 圆孔与接缝间的通槽用于理线',
      title: '开录前先逐面试放',
      tasks: [
        '选坚硬、水平的非磁性桌面。<b>只读朝上的面号</b>，数字下方有横线。朝下的面贴桌支撑，跳过 A、B 两面。',
        '先让 +Z 朝上、−Z 贴桌。顺着棱慢慢翻面，保持 USB 连接和线缆松弛。每次松手后确认夹具不晃、不翘。',
        '采集时按引导停稳约 3 秒，等页面确认后再翻。整轮连续录制，保留转动过程。',
      ],
      note: '7、11、15 朝上时，B 孔中心距桌面仅约 8 mm。先把线拨到侧边，线缆顶桌时不要采集。',
      warning: true,
    },
  ];

  let selected = 0;
  const number = (i) => String(i + 1).padStart(2, '0');

  window.fixtureAssembly = () => `
    <section class="card fixtureAssembly" aria-label="装配与走线">
      <div class="assemblyHeader">
        <h2>装配与走线</h2>
        <small>模型示意 · 尺寸请以实物为准</small>
      </div>
      <div class="assemblySteps" role="group" aria-label="选择装配步骤">
        ${steps.map((s, i) => `<button type="button" data-assembly="${i}" aria-current="${i === selected ? 'step' : 'false'}"><span>${number(i)}</span>${s.name}</button>`).join('')}
      </div>
      <div class="assemblyPages" aria-live="polite">
        ${steps
          .map(
            (s, i) => `
          <div class="assemblyPage" ${i === selected ? '' : 'hidden'}>
            <figure>
              <img src="/fixture-${s.image}.png" alt="${s.alt}" width="1160" height="1030" />
              <figcaption>${s.caption}</figcaption>
            </figure>
            <div class="assemblyCopy">
              <h3>${s.title}</h3>
              <ul>${s.tasks.map((task) => `<li>${task}</li>`).join('')}</ul>
              <p class="strip${s.warning ? ' warning' : ''}">${s.note}</p>
            </div>
          </div>`,
          )
          .join('')}
      </div>
      <div class="assemblyControls">
        <button type="button" class="secondary" data-assembly="prev" ${selected === 0 ? 'disabled' : ''}>上一步</button>
        <button type="button" class="solid" data-assembly="next" ${selected === steps.length - 1 ? 'hidden' : ''}>下一步</button>
        <button type="button" class="solid" data-act="fixtureReady" ${selected === steps.length - 1 ? '' : 'hidden'}>进入翻面引导</button>
      </div>
    </section>`;

  document.addEventListener('click', (e) => {
    const target = e.target.closest('.fixtureAssembly [data-assembly]');
    if (!target) return;
    const panel = target.closest('.fixtureAssembly');
    const action = target.dataset.assembly;
    const current = Number(panel.querySelector('[aria-current="step"]').dataset.assembly);
    selected = action === 'next' ? current + 1 : action === 'prev' ? current - 1 : Number(action);
    const last = selected === steps.length - 1;
    panel.querySelectorAll('.assemblySteps button').forEach((button, i) => {
      button.setAttribute('aria-current', i === selected ? 'step' : 'false');
    });
    panel.querySelectorAll('.assemblyPage').forEach((page, i) => (page.hidden = i !== selected));
    panel.querySelector('[data-assembly="prev"]').disabled = selected === 0;
    panel.querySelector('[data-assembly="next"]').hidden = last;
    panel.querySelector('[data-act="fixtureReady"]').hidden = !last;
    if (target.hidden || target.disabled) {
      panel.querySelector('[aria-current="step"]').focus({ preventScroll: true });
    }
    if (panel.getBoundingClientRect().top < 0) panel.scrollIntoView({ block: 'start' });
  });
})();
