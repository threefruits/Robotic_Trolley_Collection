'use strict';

const { withCanvas, loadReplay } = require('./replay.cjs');
const { encode } = require('./encode.cjs');

const fps = 20;
const width = 768,
  height = 512;
const [directory, target] = process.argv.slice(2);
if (!directory || !target) throw Error('Usage: ./scripts/render-gif.sh RUN_DIR FILE.gif');

// Sample each interval separately so even brief grasps and releases are visible.
function timeline({ demo, dt, end, events, starts, transport }) {
  const times = Array(Math.round(0.45 * fps)).fill(0);
  const boundaries = [...new Set([...events, end])];
  for (let j = 0; j + 1 < boundaries.length; ++j) {
    const a = boundaries[j],
      b = boundaries[j + 1];
    let rate;
    if (demo === 'single') rate = [1, 2, 4, 5].includes(j) ? 2.5 : 4.5;
    else if (demo === 'together') rate = 3;
    else if (a >= transport) rate = 3.5;
    else if (a < starts[1] || a >= starts[9]) rate = 8;
    else rate = 17;
    const n = Math.max(3, Math.ceil(((b - a) * dt * fps) / rate));
    for (let k = 0; k < n; ++k) times.push(a + (k * (b - a)) / n);
  }
  times.push(end);
  return times;
}

withCanvas({ viewport: { width, height } }, async (page) => {
  const frames = timeline(await loadReplay(page, directory));
  await encode(page, frames, target, fps, 'image/png', [
    '-pix_fmt',
    'gray',
    '-loop',
    '0',
    '-final_delay',
    '120',
  ]);
  console.log('Saved', target, '(' + frames.length + ' frames, ' + width + ' × ' + height + ')');
}).catch((error) => {
  console.error(error);
  process.exitCode = 1;
});
