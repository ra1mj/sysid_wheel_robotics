// Orthographic projection of a 30 × 30 × 8 mm enclosure. Artwork is drawn
// locally, including the print on the lid; no network or GPU is required.
(() => {
  'use strict';
  const { sin, cos, PI, hypot, max, min } = Math,
    rad = PI / 180;
  const colors = ['#ff7f77', '#4cdfbf', '#72a7ff'];

  function path(c, points, closed = true) {
    c.beginPath();
    c.moveTo(points[0][0], points[0][1]);
    for (let i = 1; i < points.length; i++) c.lineTo(points[i][0], points[i][1]);
    if (closed) c.closePath();
  }
  function gradient(c, x, y, a, b, stops) {
    const g = c.createLinearGradient(x, y, a, b);
    stops.forEach((stop, i) => g.addColorStop(i / (stops.length - 1), stop));
    return g;
  }
  function disk(c, x, y, r, fill) {
    c.beginPath();
    c.arc(x, y, r, 0, 2 * PI);
    c.fillStyle = fill;
    c.fill();
  }
  function oblong(c, x, y, w, h, r, fill) {
    c.beginPath();
    c.roundRect(x, y, w, h, r);
    c.fillStyle = fill;
    c.fill();
  }
  function surface(w, h) {
    const buffer = document.createElement('canvas');
    buffer.width = w;
    buffer.height = h;
    return buffer.getContext('2d');
  }

  // Two matching, half-turn-symmetric contours. The upper extrusion leaves
  // diagonal recesses for fastening the housing to a bracket.
  function contour(recess) {
    const points = [];
    const arc = (x, y, r, a, b, n) => {
      for (let i = 0; i <= n; i++) {
        const t = (a + ((b - a) * i) / n) * rad;
        points.push([x + r * cos(t), y + r * sin(t)]);
      }
    };
    arc(0.8, 0.8, 0.2, 0, 90, 10);
    if (recess) {
      arc(-0.573, 0.976, 0.024, 90, 180, 3);
      arc(-0.802, 0.802, 0.205, 0, -90, 10);
      arc(-0.976, 0.573, 0.024, 90, 180, 3);
    } else {
      arc(-0.8, 0.8, 0.2, 90, 180, 10);
    }
    return points.concat(points.map(([x, y]) => [-x, -y]));
  }
  const plate = contour(false),
    lid = contour(true);
  const silver = ['#636e7a', '#f3f8ff', '#828e9e', '#ccd7e1', '#55616e'];

  function paintFace(type) {
    const c = surface(900, 900);
    c.scale(3, 3);
    c.translate(150, 150);
    path(
      c,
      (type === 'lid' ? lid : plate).map(([x, y]) => [150 * x, -150 * y]),
    );
    c.clip();
    c.fillStyle = gradient(
      c,
      -120,
      -170,
      85,
      150,
      type === 'lid'
        ? ['#535a63', '#363d46', '#2d333b', '#22272e', '#181e24']
        : ['#313944', '#161c22', '#29303a'],
    );
    c.fillRect(-150, -150, 300, 300);
    let seed = 11;
    const random = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
    c.fillStyle = '#fff';
    for (let i = 0; i < 11500; i++) {
      c.globalAlpha = random() * 0.087;
      c.fillRect(random() * 308 - 158, random() * 300 - 150, random() * 15, 0.28);
    }
    c.globalAlpha = 1;
    c.lineWidth = 1.3;
    c.strokeStyle = '#ffffff35';
    c.stroke();
    if (type !== 'lid') {
      for (const n of [-1, 1]) {
        const p = n * 120,
          q = type === 'base' ? p : -p;
        disk(c, p, q, 26, '#090d12');
        disk(c, p, q, 23, gradient(c, p - 20, q - 22, p + 22, q + 18, silver));
        disk(c, p, q, 19.5, '#505964');
        disk(c, p, q, 18.3, gradient(c, p, q - 20, p, q + 19, ['#262e39', '#adb7c1', '#6c798a']));
        disk(c, p, q, 14.8, '#06090d');
      }
      if (type === 'base') return c.canvas;
      for (const n of [-1, 1]) {
        const p = n * 123;
        disk(c, p, p, 11, '#101419');
        disk(c, p, p, 8, gradient(c, p - 8, p - 5, p + 7, p + 8, silver));
        c.fillStyle = '#10161e';
        c.fillRect(p - 1.4, p - 5.5, 2.8, 11);
        c.fillRect(p - 5.5, p - 1.4, 11, 2.8);
      }
      c.fillStyle = '#a8b1bc';
      c.font = 'bold 25px Arial, sans-serif';
      c.textAlign = 'center';
      c.fillText('WT931C', 0, 8);
      return c.canvas;
    }

    c.textAlign = 'center';
    c.fillStyle = '#e7edf4';
    c.strokeStyle = '#d9e0e9';
    c.lineWidth = 1.4;
    c.font = 'bold 10px Arial, sans-serif';
    for (const n of [-1, 1]) {
      const x = n * 47;
      c.strokeRect(x - 39, -134, 78, 33);
      (n < 0 ? ['GND', '232T', '232R', 'VIN'] : ['GND', 'TX', 'RX', 'VIN']).forEach((name, i) => {
        c.save();
        c.translate(x - 29 + i * 19.2, -117.5);
        c.rotate(-PI / 2);
        c.fillText(name, 0, 3.5);
        c.restore();
      });
    }
    c.fillStyle = '#f7fafc';
    for (const shape of [
      [
        [-57, -63],
        [-35, -63],
        [-46, -47],
      ],
      [
        [-44, -44],
        [-31, -63],
        [-14, -63],
        [-35, -31],
      ],
      [
        [-31, -31],
        [-10, -63],
        [7, -63],
        [-14, -31],
      ],
      [
        [-10, -31],
        [11, -63],
        [28, -63],
        [7, -31],
      ],
      [
        [13, -66],
        [19, -75],
        [36, -75],
        [30, -66],
      ],
      [
        [24, -52],
        [31, -63],
        [57, -63],
        [50, -52],
        [45, -52],
        [31, -31],
        [14, -31],
        [28, -52],
      ],
    ]) {
      path(c, shape);
      c.fill();
    }
    c.lineWidth = 1.8;
    for (const y of [-13, 42]) {
      c.beginPath();
      c.moveTo(-154, y);
      c.lineTo(154, y);
      c.stroke();
    }
    c.font = 'bold 36px Arial, sans-serif';
    c.fillText('WT931C', 0, 27);
    c.lineWidth = 2;
    path(
      c,
      [
        [-14, 67],
        [-14, 113],
        [40, 113],
      ],
      false,
    );
    c.stroke();
    path(c, [
      [-14, 58],
      [-19, 77],
      [-9, 77],
    ]);
    c.fill();
    path(c, [
      [48, 113],
      [30, 108],
      [30, 118],
    ]);
    c.fill();
    disk(c, -14, 113, 3, '#f7fafc');
    for (const [x, y, w, h] of [
      [-14, 87, 12, 5],
      [11, 113, 5, 12],
    ]) {
      c.beginPath();
      c.ellipse(x, y, w, h, 0, 0, 1.75 * PI);
      c.stroke();
    }
    c.font = 'bold 15px Arial, sans-serif';
    c.fillText('X', 59, 118);
    c.fillText('Y', -1, 70);
    c.fillText('Z', -32, 118);
    return c.canvas;
  }

  function connector(usb) {
    const c = surface(660, 180);
    c.scale(2, 2);
    if (usb) {
      oblong(c, 55, 7, 220, 76, 37, '#080c11');
      oblong(c, 60, 9, 210, 72, 35, gradient(c, 108, 0, 165, 87, silver));
      oblong(c, 65, 13, 200, 64, 31, '#464f5b');
      oblong(c, 67, 16, 196, 58, 28, '#06090e');
      oblong(c, 98, 41, 134, 12, 5, '#647286');
      oblong(c, 98, 42, 134, 8, 4, '#28323d');
      c.fillStyle = '#d3ad6d';
      for (let i = 0; i < 12; i++) c.fillRect(107 + 10 * i, 43, 4, 2);
    } else {
      for (const x of [12, 174]) {
        oblong(c, x, 11, 144, 68, 6, '#596371');
        oblong(c, x + 3, 14, 138, 62, 4, '#080b10');
        for (let j = 0; j < 4; j++) {
          const a = x + 22 + 29 * j;
          oblong(c, a - 6, 28, 12, 34, 2, '#292d34');
          c.fillStyle = '#d4ac70';
          c.fillRect(a - 3, 35, 6, 16);
        }
      }
    }
    return c.canvas;
  }
  let art;
  function textures() {
    if (!art)
      art = {
        lid: paintFace('lid'),
        base: paintFace('base'),
        back: paintFace('back'),
        front: connector(true),
        rear: connector(false),
      };
    return art;
  }

  // The floor is independent of the sensor orientation. Cache it between
  // samples; a camera drag or layout change is the only reason to redraw.
  function floor(w, h, scale, angle, elevation, dpr) {
    const c = surface(Math.round(w * dpr), Math.round(h * dpr));
    c.scale(dpr, dpr);
    c.translate(w / 2, h * 0.61);
    const slope = 0.33 + 0.25 * sin(elevation);
    const pos = (x, y) => {
      const u = cos(angle) * x + sin(angle) * y,
        v = sin(angle) * x - cos(angle) * y;
      const k = scale / (1 - 0.067 * v);
      return [k * u, k * slope * v];
    };
    c.lineWidth = 0.8;
    c.strokeStyle = 'rgba(114,151,181,.24)';
    for (let i = -10; i <= 10; i++) {
      const l = i * 0.46;
      path(c, [pos(l, -5), pos(l, 5)], false);
      c.stroke();
      path(c, [pos(-5, l), pos(5, l)], false);
      c.stroke();
    }
    c.globalCompositeOperation = 'destination-in';
    const fade = c.createRadialGradient(0, 0, 0, 0, 0, min(w * 0.6, scale * 3.75));
    fade.addColorStop(0.3, '#fff');
    fade.addColorStop(1, '#fff0');
    c.fillStyle = fade;
    c.fillRect(-w, -h, w * 2, h * 2);
    c.globalCompositeOperation = 'source-over';
    for (const [r, opacity] of [
      [1.73, 0.16],
      [1.98, 0.35],
      [2.08, 0.14],
    ]) {
      const circle = [];
      for (let i = 0; i < 120; i++) circle.push(pos(r * cos((i * PI) / 60), r * sin((i * PI) / 60)));
      path(c, circle);
      c.strokeStyle = 'rgba(100,215,220,' + opacity + ')';
      c.stroke();
    }
    for (let i = 0; i < 120; i++) {
      const a = (i * PI) / 60,
        l = i % 15 === 0 ? 0.15 : i % 5 === 0 ? 0.085 : 0.04;
      path(c, [pos(1.98 * cos(a), 1.98 * sin(a)), pos((1.98 - l) * cos(a), (1.98 - l) * sin(a))], false);
      c.strokeStyle = i % 5 === 0 ? '#76ced59f' : '#7bb9c350';
      c.stroke();
    }
    c.scale(scale, scale * slope);
    const shadow = c.createRadialGradient(0, 0.23, 0.25, 0, 0.23, 1.72);
    shadow.addColorStop(0, '#010309ee');
    shadow.addColorStop(0.55, '#010309aa');
    shadow.addColorStop(1, '#0000');
    c.fillStyle = shadow;
    c.fillRect(-2, -2, 4, 4);
    return c.canvas;
  }

  function housing(c, basis, s) {
    const [X, Y, Z] = basis,
      tex = textures();
    // Coordinates are right, down, towards the camera. First draw the
    // extrusion on the far side, then its counterpart and the near cap.
    function project(x, y, z) {
      return [s * (x * X[0] + y * Y[0] + z * Z[0]), s * (x * X[1] + y * Y[1] + z * Z[1])];
    }
    function face(image, origin, u, v, w, h) {
      if (Math.abs(u[0] * v[1] - u[1] * v[0]) < 0.001) return;
      c.save();
      c.transform(s * u[0], s * u[1], -s * v[0], -s * v[1], origin[0], origin[1]);
      c.drawImage(image, -w / 2, -h / 2, w, h);
      c.restore();
    }
    function sides(points, z1, z2, r1, r2, finish) {
      // Edge normals include any bevel to catch a light from above left.
      const slope = (r1 - r2) / (z2 - z1);
      for (let i = 0; i < points.length; i++) {
        const [x, y] = points[i],
          [a, b] = points[(i + 1) % points.length];
        const len = hypot(a - x, b - y),
          nx = (b - y) / len,
          ny = (x - a) / len;
        const nz = slope * (nx * x + ny * y),
          mag = hypot(1, nz);
        const view = (nx * X[2] + ny * Y[2] + nz * Z[2]) / mag;
        if (view < 0) continue;
        const dx = (nx * X[0] + ny * Y[0] + nz * Z[0]) / mag;
        const dy = (nx * X[1] + ny * Y[1] + nz * Z[1]) / mag;
        const lit = max(0, -0.62 * dx - 0.69 * dy + 0.38 * view);
        const spec = Math.pow(max(0, -0.47 * dx - 0.43 * dy + 0.77 * view), 15);
        const k = Math.round((18 + 40 * lit + 75 * spec + 15 * (1 - view)) * finish);
        path(c, [
          project(x * r1, y * r1, z1),
          project(a * r1, b * r1, z1),
          project(a * r2, b * r2, z2),
          project(x * r2, y * r2, z2),
        ]);
        c.fillStyle = c.strokeStyle = 'rgb(' + k + ',' + (k + 5) + ',' + (k + 11) + ')';
        c.fill();
        c.stroke();
      }
    }
    function bottom() {
      sides(plate, -0.267, -0.242, 0.978, 1, 0.92);
      sides(plate, -0.242, -0.08, 1, 1, 0.93);
      sides(plate, -0.08, -0.062, 1, 1, 0.38);
      sides(plate, -0.062, -0.02, 1, 1, 1.08);
      if (Z[2] < 0)
        face(
          tex.back,
          project(0, 0, -0.267),
          X,
          Y.map((q) => -q),
          1.956,
          1.956,
        );
      else face(tex.base, project(0, 0, -0.02), X, Y, 2, 2);
    }
    function top() {
      sides(lid, -0.02, 0.23, 1, 1, 1.18);
      sides(lid, 0.23, 0.267, 1, 0.97, 1.64);
      if (Z[2] > 0) face(tex.lid, project(0, 0, 0.267), X, Y, 1.94, 1.94);
    }
    c.lineWidth = 0.73;
    c.lineJoin = 'round';
    if (Z[2] >= 0) {
      bottom();
      top();
    } else {
      top();
      bottom();
    }
    if (Y[2] < 0) face(tex.front, project(0, -1, 0), X, Z, 0.98, 0.267);
    else face(tex.rear, project(0, 1, 0.092), X, Z, 1.1, 0.28);
  }

  function axes(c, basis, s, w, h, near) {
    c.save();
    c.lineCap = 'round';
    for (let i = 0; i < 3; i++) {
      const [x, y, z] = basis[i],
        len = hypot(x, y);
      if (z >= 0 !== near || len < 0.035) continue;
      const u = x / len,
        v = y / len,
        color = colors[i];
      // Leave the center of the lid clear: offset the Z marker along its
      // projected direction to the unprinted area outside the wordmark.
      const start = s * (i === 2 ? len * 0.267 + 0.68 * Math.abs(z) : len);
      const label = min(
        s * len * (i === 2 ? 2.18 : 2.26),
        (w * 0.5 - 14) / Math.abs(u),
        (h * 0.48 - 14) / Math.abs(v),
      );
      if (label < start + 22) continue;
      const tip = label - 13,
        base = tip - 9;
      c.lineWidth = 1.8;
      c.strokeStyle = c.fillStyle = color;
      path(
        c,
        [
          [u * start, v * start],
          [u * base, v * base],
        ],
        false,
      );
      c.stroke();
      path(c, [
        [u * tip, v * tip],
        [u * base - 3.8 * v, v * base + 3.8 * u],
        [u * base + 3.8 * v, v * base - 3.8 * u],
      ]);
      c.fill();
      if (near) {
        disk(c, u * start, v * start, 4.4, '#0c141c');
        disk(c, u * start, v * start, 2.8, color);
      }
      c.textAlign = 'center';
      c.textBaseline = 'middle';
      c.font = 'bold 13px ui-monospace, monospace';
      c.fillStyle = color;
      c.fillText('XYZ'[i], label * u, label * v);
    }
    c.restore();
  }

  window.InstrumentModel = class {
    constructor(canvas) {
      this.canvas = canvas;
      this.ctx = canvas.getContext('2d');
      this.pose = [0, 0, 0];
      this.reset();
      canvas.style.touchAction = 'none';
      canvas.style.cursor = 'grab';
      let drag = null;
      canvas.addEventListener('pointerdown', (e) => {
        if (e.button !== 0 || drag) return;
        drag = [e.pointerId, e.clientX, e.clientY, this.az, this.el];
        canvas.setPointerCapture(e.pointerId);
        canvas.style.cursor = 'grabbing';
      });
      canvas.addEventListener('pointermove', (e) => {
        if (drag && drag[0] === e.pointerId) {
          this.az = drag[3] + (e.clientX - drag[1]) * 0.009;
          this.el = max(0.09, min(1.51, drag[4] + (e.clientY - drag[2]) * 0.009));
          this.draw(...this.pose);
        }
      });
      canvas.addEventListener('lostpointercapture', () => {
        drag = null;
        canvas.style.cursor = 'grab';
      });
      if (window.ResizeObserver) {
        this.observer = new ResizeObserver(() => this.draw(...this.pose));
        this.observer.observe(canvas);
      }
    }
    reset() {
      this.az = 29 * rad;
      this.el = 43 * rad;
      this.draw(...this.pose);
    }
    draw(roll = 0, pitch = 0, yaw = 0) {
      const { canvas, ctx: c, az, el } = this;
      const w = canvas.clientWidth,
        h = canvas.clientHeight;
      this.pose = [roll, pitch, yaw].map((v) => (Number.isFinite(v) ? v : 0));
      if (!w || !h) return;
      const dpr = min(3, window.devicePixelRatio || 1);
      const s = min(w * 0.232, h * 0.337);
      const key = [w, h, dpr, az, el].join('/');
      if (this.key !== key) {
        canvas.width = Math.round(w * dpr);
        canvas.height = Math.round(h * dpr);
        this.ground = floor(w, h, s, az, el, dpr);
        this.key = key;
      }
      c.setTransform(1, 0, 0, 1, 0, 0);
      c.clearRect(0, 0, canvas.width, canvas.height);
      c.drawImage(this.ground, 0, 0);
      c.setTransform(dpr, 0, 0, dpr, (w * dpr) / 2, (h * dpr) / 2);
      // Rz(yaw) · Ry(pitch) · Rx(roll), then orbit the viewing camera.
      const [r, p, y] = this.pose.map((v) => v * rad);
      const yawView = y - az;
      function basisVector(x, y, z) {
        const u = cos(r) * y - sin(r) * z,
          v = sin(r) * y + cos(r) * z;
        const a = cos(p) * x + sin(p) * v,
          b = -sin(p) * x + cos(p) * v;
        const far = sin(yawView) * a + cos(yawView) * u;
        return [
          cos(yawView) * a - sin(yawView) * u,
          -sin(el) * far - cos(el) * b,
          -cos(el) * far + sin(el) * b,
        ];
      }
      const basis = [basisVector(1, 0, 0), basisVector(0, 1, 0), basisVector(0, 0, 1)];
      axes(c, basis, s, w, h, false);
      housing(c, basis, s);
      axes(c, basis, s, w, h, true);
    }
  };
})();
