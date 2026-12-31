'use strict';

// Playwright runs this function in a blank window. The input is a local C++ log.
module.exports = function mountReplay(json) {
  const data = JSON.parse(json);
  const { frames, dt } = data;
  const end = frames.length - 1,
    capacity = data.carts.length;
  const single = data.demo === 'single',
    together = data.demo === 'together';
  const pi = Math.PI;
  document.title = 'Trolley collection';
  document.body.style.margin = '0';
  document.body.style.overflow = 'hidden';
  const canvas = document.createElement('canvas');
  canvas.tabIndex = 0;
  canvas.setAttribute(
    'aria-label',
    'Trolley simulation. Click or press Space to play or pause. Drag to seek.'
  );
  Object.assign(canvas.style, {
    display: 'block',
    width: '100vw',
    height: '100vh',
    touchAction: 'none',
    cursor: 'pointer',
  });
  document.body.replaceChildren(canvas);
  const ctx = canvas.getContext('2d', { alpha: false });
  const ink = '#101010';

  const starts = [],
    events = [];
  let transport = null;
  frames.forEach(({ stage, mode }, i) => {
    const previous = frames[i - 1];
    if (!previous || previous.stage !== stage || (stage === 'Transport' && previous.mode !== mode)) {
      events.push(i);
      if (stage === 'Approach') starts.push(i);
      if (stage === 'Transport' && transport === null) transport = i;
    }
  });

  const cos = Math.cos,
    sin = Math.sin;
  const clamp = (x, a, b) => Math.max(a, Math.min(b, x));
  const mix = (a, b, t) => a + (b - a) * t;
  const angle = (x) => Math.atan2(sin(x), cos(x));
  const at = (a, d) => [a[0] + d * cos(a[2]), a[1] + d * sin(a[2]), a[2]];
  const lerp = (a, b, t) => [mix(a[0], b[0], t), mix(a[1], b[1], t), a[2] + t * angle(b[2] - a[2])];
  const mid = (a, b) => [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, Math.atan2(a[1] - b[1], a[0] - b[0])];
  const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
  let pos = 0,
    playing = !matchMedia('(prefers-reduced-motion: reduce)').matches;
  let speed = single || together ? 2 : 8,
    full = false,
    paths = true,
    last = 0;

  function line(points, color, width = 1, dash = []) {
    if (!points.length) return;
    ctx.beginPath();
    ctx.moveTo(points[0][0], points[0][1]);
    for (let i = 1; i < points.length; i++) ctx.lineTo(points[i][0], points[i][1]);
    ctx.setLineDash(dash);
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.stroke();
    ctx.setLineDash([]);
  }
  function segment(x1, y1, x2, y2, color, width, dash) {
    line(
      [
        [x1, y1],
        [x2, y2],
      ],
      color,
      width,
      dash
    );
  }
  function fillAndStroke(fill, stroke, width) {
    if (fill) {
      ctx.fillStyle = fill;
      ctx.fill();
    }
    if (stroke) {
      ctx.lineWidth = width;
      ctx.strokeStyle = stroke;
      ctx.stroke();
    }
  }
  function box(x, y, w, h, r, fill, stroke, width = 1) {
    ctx.beginPath();
    ctx.roundRect(x, y, w, h, r);
    fillAndStroke(fill, stroke, width);
  }
  function disc(x, y, r, fill, stroke, width = 1) {
    ctx.beginPath();
    ctx.arc(x, y, r, 0, 2 * pi);
    fillAndStroke(fill, stroke, width);
  }
  function polygon(points, fill, stroke, width = 1) {
    ctx.beginPath();
    for (const point of points) ctx.lineTo(...point);
    ctx.closePath();
    fillAndStroke(fill, stroke, width);
  }
  function local(q, fn) {
    ctx.save();
    ctx.translate(q[0], q[1]);
    ctx.rotate(q[2]);
    fn();
    ctx.restore();
  }

  function obstacle([x, y, w, h, kind]) {
    if (kind === 0) {
      box(x, y, w, h, 0, '#545454');
      return;
    }
    box(x, y, w, h, 0.035, '#f3f3f3', '#939393', 0.026);
    if (kind === 1) {
      const seats = Math.round(w / 0.59);
      segment(x, y + h / 2, x + w, y + h / 2, '#aaa', 0.045);
      for (let j = 1; j < seats; j++)
        segment(x + (w * j) / seats, y, x + (w * j) / seats, y + h, '#aaa', 0.02);
    } else {
      ctx.save();
      ctx.beginPath();
      ctx.rect(x, y, w, h);
      ctx.clip();
      for (let i = -h; i < w; i += 0.205) segment(x + i, y, x + i + h, y + h, '#ccc', 0.018);
      ctx.restore();
    }
  }

  function terminal() {
    for (const b of data.boxes) obstacle(b);
    if (single) {
      // A passive receiver replaces the parked leader during the single pickup.
      const [x, y] = frames[0].leader;
      ctx.setLineDash([0.13, 0.1]);
      box(x - data.reach - 0.64, y - 0.41, 1.28, 0.82, 0.04, null, '#777', 0.026);
      ctx.setLineDash([]);
      box(x - 0.24, y - 0.28, 0.48, 0.56, 0.04, '#eee', '#555', 0.035);
      box(x - 0.31, y - 0.24, 0.12, 0.48, 0.02, '#555');
      return;
    }
    for (const y of [7.04, 8.96]) segment(9.85, y, 16.76, y, '#aaa', 0.026, [0.17, 0.16]);
    const [x, y] = data.goal;
    ctx.setLineDash([0.18, 0.12]);
    box(x - 2.38, y - 0.89, 4.76, 1.78, 0.04, null, '#616161', 0.03);
    ctx.setLineDash([]);
    segment(x - 0.18, y, x + 0.18, y, '#777', 0.04);
    segment(x, y - 0.18, x, y + 0.18, '#777', 0.04);
  }

  function trolley(q, active = false, stack = false) {
    local(q, () => {
      const c = active || stack ? ink : '#737373';
      for (const a of [-0.38, 0.39])
        for (const b of [-0.245, 0.245]) box(a - 0.074, b - 0.043, 0.148, 0.086, 0.02, c);
      polygon(
        [
          [-0.47, -0.25],
          [0.52, -0.2],
          [0.52, 0.2],
          [-0.47, 0.25],
        ],
        active ? '#dadada' : 'white',
        c,
        active ? 0.057 : 0.037
      );
      for (let x = -0.18; x < 0.46; x += 0.2)
        segment(x, -0.195, x, 0.195, active ? '#777' : '#bababa', 0.023);
      box(-0.46, -0.232, 0.136, 0.464, 0, c);
      segment(-0.555, -0.263, -0.555, 0.263, c, 0.054);
      for (const y of [-0.16, 0.16]) segment(-0.555, y, -0.42, y, c, 0.032);
    });
  }

  function robot(q, lead) {
    local(q, () => {
      const c = lead ? ink : 'white';
      if (lead) disc(0, 0, 0.362, 'white', ink, 0.062);
      else box(-0.34, -0.34, 0.68, 0.68, 0.085, ink, 'white', 0.032);
      for (const s of [-1, 1]) box(-0.18, s * 0.316 - 0.038, 0.36, 0.076, 0.015, ink);
      polygon(
        [
          [-0.134, -0.195],
          [0.207, 0],
          [-0.134, 0.195],
          [-0.055, 0],
        ],
        c
      );
    });
  }

  function walker(q, i, t) {
    local(q, () => {
      const stride = 0.11 * sin(t * 7 + i);
      for (const j of [-1, 1]) {
        box(-0.072 + j * stride, 0.087 * j - 0.053, 0.205, 0.106, 0.05, ink);
        box(-0.11 - j * stride * 0.6, 0.185 * j - 0.072, 0.23, 0.144, 0.07, '#555');
      }
      box(-0.156, -0.207, 0.288, 0.414, 0.1, '#666');
      disc(0.026, 0, 0.151, ink, 'white', 0.031);
    });
  }

  function setCamera(head) {
    const w = canvas.width,
      h = canvas.height;
    // Keep a uniform metres-to-pixels scale. Follow the queue as it leaves the bay.
    const k = transport === null ? 0 : clamp((pos - transport + 54) / 136, 0, 1),
      ease = k * k * (3 - 2 * k);
    let span = mix(18.6, 15.2, ease),
      height = mix(16, 12.7, ease);
    let aimX = mix(9.3, head[0] + 2.05, ease),
      aimY = mix(8, head[1], ease);
    if (single) [span, height, aimX, aimY] = [12.6, 9.4, 12.7, 4.7];
    if (together) [span, height, aimX, aimY] = [14.8, 10.8, head[0] + 1.8, 8.8];
    if (full) [span, height, aimX, aimY] = [34, 16, 17, 8];
    const z = Math.min(w / span, h / height);
    function center(aim, size, length) {
      const half = size / (2 * z);
      return half >= length / 2 ? length / 2 : clamp(aim, half, length - half);
    }
    const cx = center(aimX, w, 34),
      cy = center(aimY, h, 16);
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.fillStyle = 'white';
    ctx.fillRect(0, 0, w, h);
    ctx.setTransform(z, 0, 0, -z, w / 2 - z * cx, h / 2 + z * cy);
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
  }

  function drawPlan(pose, plan) {
    if (!plan.length) return;
    const endPoint = plan.at(-1);
    line([pose, ...plan], ink, 0.059);
    if (distance(pose, endPoint) > 0.45) disc(...endPoint, 0.067, '#fff', ink, 0.026);
  }

  function paint() {
    const i = Math.floor(pos),
      a = pos - i;
    const frame = frames[i],
      next = frames[Math.min(i + 1, end)];
    const { stage, mode, count, loaded, path, leaderPlan, followerPlan } = frame;
    const leader = lerp(frame.leader, next.leader, a),
      follower = lerp(frame.follower, next.follower, a);
    const crowd = frame.people.map((p, j) => lerp(p, next.people[j], a));
    const joint = transport !== null && i >= transport;
    const cycle = count - Number(stage === 'Release' || stage === 'Back out');
    const head = mid(leader, follower);
    const axis = joint ? head[2] : 0;
    const yielding = mode === 'Deceleration' || mode === 'Waiting';
    setCamera(head);
    terminal();
    if (paths && joint && stage !== 'Complete') {
      local(leader, () => {
        for (const [a, b, c] of [
          [-pi / 3, pi / 3, yielding ? '#0000001a' : '#00000008'],
          [pi / 3, (2 * pi) / 3, '#00000004'],
          [(-2 * pi) / 3, -pi / 3, '#00000004'],
        ]) {
          ctx.beginPath();
          ctx.moveTo(0, 0);
          ctx.arc(0, 0, 2.55, a, b);
          ctx.closePath();
          ctx.fillStyle = c;
          ctx.fill();
          ctx.strokeStyle = yielding ? '#555' : '#999';
          ctx.setLineDash([0.07, 0.09]);
          ctx.lineWidth = 0.025;
          ctx.stroke();
          ctx.setLineDash([]);
        }
      });
    }
    if (paths && (stage === 'Dock' || stage === 'Grasp')) {
      local(follower, () => {
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.arc(0, 0, 2, -pi / 6, pi / 6);
        ctx.closePath();
        ctx.fillStyle = '#0000000e';
        ctx.fill();
        ctx.lineWidth = 0.018;
        ctx.strokeStyle = '#666';
        ctx.stroke();
      });
    }
    if (paths) {
      if (path >= 0) line(data.paths[path], '#555', 0.042, [0.16, 0.15]);
      const start = joint ? transport : starts[cycle];
      const followerTrail = [],
        leaderTrail = [];
      for (let j = Math.max(0, i - 95, start); j <= i; j += 2) {
        followerTrail.push(frames[j].follower);
        if (joint) leaderTrail.push(frames[j].leader);
      }
      line(followerTrail, '#aaa', 0.046);
      if (joint) line(leaderTrail, '#aaa', 0.046);
      drawPlan(leader, leaderPlan);
      drawPlan(follower, followerPlan);
    }
    if (paths && stage === 'Approach') {
      const [a, b] = data.carts[count];
      ctx.setLineDash([0.13, 0.09]);
      disc(a, b, 0.83, null, '#111', 0.04);
      ctx.setLineDash([]);
    }
    for (let j = count + Number(loaded); j < capacity; j++)
      trolley(data.carts[j], (stage === 'Approach' || stage === 'Dock') && j === count);
    crowd.forEach((q, j) => walker(q, j, pos * dt));
    if (count > 0) {
      const lead = [leader[0], leader[1], axis];
      line([lead, at(lead, -data.reach)], '#111', 0.112);
      for (let j = 0; j < count; j++) trolley(at(lead, -data.reach - j * data.pitch), false, true);
      if (joint || (count === capacity && stage === 'Release'))
        line([follower, at(lead, -data.reach - (count - 1) * data.pitch - 0.49)], '#111', 0.106);
    }
    if (loaded || stage === 'Dock') {
      line([follower, at(follower, 0.51)], '#111', 0.122);
      if (loaded) trolley(at(follower, data.reach), true);
    }
    if (!single) robot(leader, true);
    robot(follower, false);
  }

  function resize() {
    const ratio = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = Math.max(1, Math.round(canvas.clientWidth * ratio));
    canvas.height = Math.max(1, Math.round(canvas.clientHeight * ratio));
    paint();
  }

  function seek(p) {
    pos = clamp(p, 0, end);
    if (pos === end) playing = false;
    paint();
  }
  function toggle() {
    if (!playing && pos === end) seek(0);
    playing = !playing;
    last = performance.now();
  }
  function skip(delta) {
    const frame = delta > 0 ? events.find((i) => i > pos + 0.1) : events.findLast((i) => i < pos - 1);
    seek(frame ?? (delta > 0 ? end : 0));
  }

  let drag = null;
  canvas.addEventListener('pointerdown', (e) => {
    if (!e.isPrimary || e.button !== 0) return;
    canvas.setPointerCapture(e.pointerId);
    canvas.style.cursor = 'grabbing';
    drag = { x: e.clientX, wasPlaying: playing, moved: false };
    playing = false;
  });
  canvas.addEventListener('pointermove', (e) => {
    if (!drag || !e.isPrimary) return;
    if (Math.abs(e.clientX - drag.x) > 5) drag.moved = true;
    if (drag.moved) seek((end * e.clientX) / canvas.clientWidth);
  });
  function release(e) {
    if (!drag || !e.isPrimary) return;
    playing = drag.wasPlaying && pos < end;
    last = performance.now();
    if (!drag.moved && e.type === 'pointerup') toggle();
    drag = null;
    canvas.style.cursor = 'pointer';
  }
  canvas.addEventListener('pointerup', release);
  canvas.addEventListener('pointercancel', release);
  window.addEventListener('keydown', (e) => {
    if (e.metaKey || e.altKey || e.ctrlKey || drag) return;
    const key = e.key.toLowerCase();
    if (key === ' ' || key === 'enter') {
      if (!e.repeat) toggle();
    } else if (key === 'arrowright' || key === 'arrowleft')
      seek(pos + (key === 'arrowright' ? 1 : -1) * (e.shiftKey ? 1 : 10));
    else if (key === 'home') seek(0);
    else if (key === 'end') seek(end);
    else if (key === 'n' || key === 'b') skip(key === 'n' ? 1 : -1);
    else if (key === 't' && transport !== null) seek(transport);
    else if (/^[0-9]$/.test(key)) {
      const target = starts[key === '0' ? 9 : Number(key) - 1];
      if (target != null) seek(target);
    } else if (key === 'p') {
      paths = !paths;
      paint();
    } else if (key === 'm') {
      full = !full;
      paint();
    } else if (key === '+' || key === '=' || key === '-')
      speed = clamp(speed * (key === '-' ? 0.5 : 2), 0.25, 32);
    else return;
    e.preventDefault();
  });

  function tick(t) {
    if (playing) {
      seek(pos + (clamp(t - last, 0, 150) * speed * 0.001) / dt);
      last = t;
    }
    requestAnimationFrame(tick);
  }

  const info = { demo: data.demo, dt, end, transport, starts, events };
  window.replay = {
    info,
    seek,
    status() {
      const { stage, count } = frames[Math.floor(pos)];
      return { pos, stage, count, playing, speed, full, paths };
    },
    render(frame, format = 'image/png') {
      playing = false;
      seek(frame);
      return canvas.toDataURL(format, 0.96).split(',')[1];
    },
  };
  window.addEventListener('resize', resize);
  resize();
  last = performance.now();
  requestAnimationFrame(tick);
  return info;
};
