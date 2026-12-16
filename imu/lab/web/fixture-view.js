'use strict';

// The model uses fixture/build.py's coordinates and an orthographic camera.
// It explains one edge roll at a time; its viewing azimuth is not a sensor reading.
(() => {
  const { sin, cos, hypot, min, max, PI } = Math;
  const plus = (a, b) => a.map((x, i) => x + b[i]);
  const mul = (a, k) => a.map((x) => x * k);
  const minus = (a, b) => plus(a, mul(b, -1));
  const dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0);
  const unit = (a) => mul(a, 1 / (hypot(...a) || 1));
  const cross = ([a, b, c], [x, y, z]) => [b * z - c * y, c * x - a * z, a * y - b * x];
  const midpoint = (a, b) => mul(plus(a, b), 0.5);
  const vertices = [];
  for (const x of [-1, 1])
    for (const y of [-1, 1])
      for (const z of [-1, 1]) {
        for (let axis = 0; axis < 3; axis++)
          vertices.push([x, y, z].map((v, i) => v * (i === axis ? 1 : Math.SQRT2 - 1)));
      }

  function face(label, normal) {
    const n = unit(normal);
    const u = unit(cross(Math.abs(n[2]) > 0.99 ? [0, 1, 0] : [0, 0, 1], n));
    const v = cross(n, u);
    const h = max(...vertices.map((p) => dot(p, n)));
    const angle = (p) => Math.atan2(dot(p, v), dot(p, u));
    const points = vertices.filter((p) => h - dot(p, n) < 1e-5).sort((a, b) => angle(a) - angle(b));
    return { label, n, points, h, center: mul(n, h) };
  }

  function path(ctx, points, close = true) {
    ctx.beginPath();
    ctx.moveTo(...points[0]);
    for (let i = 1; i < points.length; i++) ctx.lineTo(...points[i]);
    if (close) ctx.closePath();
  }

  function table(c, project, scale, center, elevation) {
    const foot = project([center[0], 0, 0]);
    c.save();
    const grid = c.createRadialGradient(...foot, 0, ...foot, 2.35 * scale);
    grid.addColorStop(0, '#88bcdf5c');
    grid.addColorStop(1, '#88bcdf00');
    c.strokeStyle = grid;
    c.lineWidth = 0.8;
    c.beginPath();
    for (let i = -9; i <= 9; i++) {
      c.moveTo(...project([i * 0.44, -4, 0]));
      c.lineTo(...project([i * 0.44, 4, 0]));
      c.moveTo(...project([-4, i * 0.44, 0]));
      c.lineTo(...project([4, i * 0.44, 0]));
    }
    c.stroke();
    c.translate(...foot);
    c.scale(scale, scale * sin(elevation));
    const shadow = c.createRadialGradient(0, 0, 0, 0, 0, 1.5);
    shadow.addColorStop(0, '#000713');
    shadow.addColorStop(0.62, '#010715c0');
    shadow.addColorStop(1, '#020a1700');
    c.fillStyle = shadow;
    c.fillRect(-1.5, -1.5, 3, 3);
    c.restore();
  }

  // The target has to move up to replace the old top, not away from it.
  function arrow(c, start, end, outline, scale, alpha) {
    const along = unit(minus(end, start));
    let side = [-along[1], along[0]];
    if (side[1] > 0) side = mul(side, -1);
    const offset = max(...outline.map((p) => dot(minus(p, start), side))) + 0.1 * scale;
    const p = plus(start, mul(side, offset));
    const q = plus(end, mul(side, offset));
    const bend = plus(midpoint(p, q), mul(side, scale * 0.23));
    const back = mul(unit(minus(bend, q)), scale * 0.14);
    const wing = [-back[1] / 1.9, back[0] / 1.9];
    c.save();
    c.globalAlpha = alpha;
    c.shadowColor = '#42eabe8f';
    c.shadowBlur = 11;
    c.lineWidth = max(2.3, scale * 0.036);
    c.fillStyle = c.strokeStyle = '#74ffda';
    c.beginPath();
    c.moveTo(...p);
    c.quadraticCurveTo(...bend, ...plus(q, mul(back, 0.67)));
    c.stroke();
    path(c, [q, plus(plus(q, back), wing), minus(plus(q, back), wing)]);
    c.fill();
    c.restore();
  }

  function paint(c, f, projected, light, facing, active, target, s) {
    const contour = f.points.map(projected);
    const center = projected(f.center);
    const special = f.label === 'A' || f.label === 'B';
    const gradient = c.createLinearGradient(center[0], center[1] - 0.42 * s, center[0], center[1] + 0.42 * s);
    const material = f.n[2] < 0 ? [50, 88, 113] : [74, 98, 126];
    const shade = (k) => 'rgb(' + material.map((v) => Math.round(v * k * light)).join(',') + ')';
    gradient.addColorStop(0, target ? '#98ffe0' : active ? '#9bc8ff' : shade(1.08));
    gradient.addColorStop(1, target ? '#2ac7a2' : active ? '#568fe4' : shade(0.79));

    c.save();
    path(c, contour);
    c.fillStyle = gradient;
    c.fill();
    c.clip();
    // A seam bisects the eight equatorial faces. The slot reaches from
    // the seam on 18 to the middle of B.
    if (f.n[2] === 0) {
      const [a, b] = f.points.filter((p) => p[2] > 0);
      const low = (p) => [p[0], p[1], -p[2]];
      const seam = (p) => projected([p[0], p[1], 0]);
      path(c, [seam(a), seam(b), projected(low(b)), projected(low(a))]);
      c.fillStyle = active || target ? '#0925361c' : '#00335254';
      c.fill();
      path(c, [seam(a), seam(b)], false);
      c.strokeStyle = '#061a2e70';
      c.lineWidth = 1;
      c.stroke();
    }
    if (f.label === '18' || f.label === 'B') {
      const p = projected(f.center);
      const joint = projected([-Math.SQRT1_2, -Math.SQRT1_2, 1 - Math.SQRT2]);
      path(c, [p, joint], false);
      c.lineWidth = 0.088 * s;
      c.lineCap = 'butt';
      c.strokeStyle = '#091625';
      c.stroke();
      if (f.label === 'B') {
        c.fillStyle = '#091625';
        c.beginPath();
        c.arc(...p, 0.102 * s, 0, 2 * PI);
        c.fill();
      }
    }
    path(
      c,
      contour.map((p) => plus(center, mul(minus(p, center), 0.948))),
    );
    c.lineWidth = 1;
    c.strokeStyle = target ? '#e1fff691' : active ? '#c4e6ffe3' : '#cae5ff27';
    c.stroke();
    if (facing > 0.18) {
      const selected = active || target;
      const triangle = contour.length === 3;
      const fontSize = min(31, s * (triangle ? 0.18 : 0.24) * (selected ? 1.13 : 0.89));
      const number = /^\d/.test(f.label);
      const offset = f.label === '18' ? 0.21 : f.label === 'B' ? -0.205 : 0;
      const vertical = unit(plus([0, 0, 1], mul(f.n, -f.n[2])));
      const [x, y] = projected(plus(f.center, mul(vertical, offset)));
      c.globalAlpha = min(1, (facing - 0.18) / 0.32);
      c.textAlign = 'center';
      c.textBaseline = 'middle';
      c.font = 'bold ' + fontSize + 'px -apple-system, Arial, sans-serif';
      c.fillStyle = selected ? '#062239' : special ? '#f8c77b' : '#e2edfa';
      const text = f.label.replace('-', '−');
      c.fillText(text, x, y - (number ? 0.04 * fontSize : 0));
      if (number) {
        const w = c.measureText(text).width;
        c.fillRect(x - w / 2, y + 0.47 * fontSize, w, max(1, fontSize * 0.064));
      }
    }
    c.restore();
    path(c, contour);
    c.strokeStyle = '#0d1b2b';
    c.lineWidth = 1.45;
    c.stroke();
  }

  window.FixtureView = class {
    constructor(canvas, normals) {
      this.canvas = canvas;
      this.ctx = canvas.getContext('2d');
      this.faces = Object.fromEntries(Object.entries(normals).map(([key, n]) => [key, face(key, n)]));
      this.events = new AbortController();
      const on = (event, handler) => canvas.addEventListener(event, handler, { signal: this.events.signal });
      let drag;
      canvas.style.touchAction = 'none';
      canvas.style.cursor = 'grab';
      on('pointerdown', (e) => {
        if (e.button !== 0 || drag) return;
        drag = { id: e.pointerId, x: e.clientX, y: e.clientY, az: this.az, el: this.el };
        canvas.setPointerCapture(e.pointerId);
        canvas.style.cursor = 'grabbing';
      });
      on('pointermove', (e) => {
        if (!drag || drag.id !== e.pointerId) return;
        this.az = drag.az - (e.clientX - drag.x) * 0.011;
        this.el = min(1.5, max(0.12, drag.el + (e.clientY - drag.y) * 0.011));
        this.draw();
      });
      on('lostpointercapture', () => {
        drag = null;
        canvas.style.cursor = 'grab';
      });
      this.observer = new ResizeObserver(() => this.draw());
      this.observer.observe(canvas);
      this.set('+Z', '+Z');
    }

    set(from, to) {
      const target = this.faces[to] || this.faces['+Z'];
      const start = this.faces[from] || target;
      const common = start.points.filter((p) => target.points.includes(p));
      const initial = common.length === 2 ? start : target;
      if (this.from === initial && this.to === target) return;
      this.from = initial;
      this.to = target;
      const up = this.from.n;
      const ref = Math.abs(up[2]) > 0.99 ? [1, 0, 0] : [0, 0, 1];
      const across = this.from === target ? ref : target.n;
      const side = unit(cross(up, across));
      const forward = cross(side, up);
      this.basis = (p) => [dot(forward, p), dot(side, p), dot(up, p)];
      // The fixed pivot is the diametrically opposite edge, on the desk.
      this.angle = this.from === target ? 0 : Math.acos(dot(up, target.n));
      this.pivot = this.angle ? -this.basis(midpoint(...common))[0] : 0;
      this.reset();
    }

    reset() {
      cancelAnimationFrame(this.raf);
      this.az = 0.65;
      this.el = 0.78;
      this.progress = 0;
      this.draw();
    }

    play() {
      this.reset();
      if (!this.angle) return;
      const start = performance.now();
      const step = (now) => {
        const t = min(1, max(0, (now - start) / 1500));
        this.progress = t * t * (3 - 2 * t);
        this.draw();
        if (t < 1) this.raf = requestAnimationFrame(step);
      };
      this.raf = requestAnimationFrame(step);
    }

    draw() {
      const { canvas, ctx: c, from, to, az, el, pivot, angle, progress } = this;
      const w = canvas.clientWidth;
      const h = canvas.clientHeight;
      if (!w || !h || !from) return;
      const dpr = min(3, window.devicePixelRatio || 1);
      if (canvas.width !== Math.round(w * dpr)) canvas.width = Math.round(w * dpr);
      if (canvas.height !== Math.round(h * dpr)) canvas.height = Math.round(h * dpr);
      c.setTransform(dpr, 0, 0, dpr, 0, 0);
      c.clearRect(0, 0, w, h);
      c.lineJoin = 'round';
      const size = min(w / 3.38, h / 3.07);
      const eye = [sin(az) * cos(el), -cos(az) * cos(el), sin(el)];
      const right = [cos(az), sin(az), 0];
      const down = cross(right, eye);
      const turn = angle * progress;
      const project = (p) => [w * 0.5 + size * dot(p, right), h * 0.54 + size * dot(p, down)];
      // Keep the rolling edge at (x,z) = (0,-1) and the tabletop at z = -1.
      const world = ([x, y, z]) => [
        (x - pivot) * cos(turn) - (z + from.h) * sin(turn),
        y,
        (x - pivot) * sin(turn) + (z + from.h) * cos(turn) - 1,
      ];
      const projectWorld = ([x, y, z]) => project([x, y, z - 1]);
      const projected = (p) => project(world(this.basis(p)));
      const center = world([0, 0, 0]);
      table(c, projectWorld, size, center, el);
      const visible = new Set();
      for (const f of Object.values(this.faces)) {
        const n = minus(world(this.basis(f.n)), center);
        const facing = dot(n, eye);
        if (facing <= 1e-4) continue;
        if (facing > 0.25) visible.add(f);
        const light = 0.76 + 0.17 * facing - 0.24 * dot(n, down) - 0.14 * dot(n, right);
        paint(c, f, projected, light, facing, from === f, to === f, size);
      }
      if (angle && progress < 0.6 && visible.has(from) && visible.has(to))
        arrow(
          c,
          projected(to.center),
          projected(from.center),
          vertices.map(projected),
          size,
          1 - progress / 0.6,
        );
    }

    destroy() {
      cancelAnimationFrame(this.raf);
      this.observer.disconnect();
      this.events.abort();
    }
  };
})();
