'use strict';

const { join } = require('node:path');
const { writeFile } = require('node:fs/promises');
const { withCanvas, loadReplay } = require('./replay.cjs');
const { capture, encode } = require('./encode.cjs');

const fps = 24;
const root = process.argv[2] || 'output';
withCanvas({ viewport: { width: 1600, height: 900 } }, async (page) => {
  const { demo, dt, end, transport, starts, events } = await loadReplay(page, root);
  if (demo !== 'pipeline') throw Error('The movie requires a full pipeline run.');
  const video = [];
  const hold = (p, seconds) => {
    for (let j = 0; j < fps * seconds; ++j) video.push(p);
  };
  const play = (start, stop, rate) => {
    const n = Math.ceil(((stop - start) * dt * fps) / rate);
    for (let j = 0; j < n; ++j) video.push(start + (j * (stop - start)) / n);
  };
  // Continuous timeline. Inspect the first and last manipulations at
  // lower speed, compress the middle repetitions and show every handoff.
  hold(0, 1);
  play(0, events[1], 4);
  play(events[1], events[3], 2);
  play(events[3], events[4], 4);
  play(events[4], events[6], 3);
  play(events[6], starts[1], 5);
  play(starts[1], starts[9], 14);
  const last = events.indexOf(starts[9]);
  play(starts[9], events[last + 1], 5);
  play(events[last + 1], events[last + 3], 2);
  play(events[last + 3], events[last + 4], 4);
  play(events[last + 4], transport, 2);
  console.log('Joint transport begins at', video.length / fps, 's');
  play(transport, end, 2);
  hold(end, 2);
  await encode(page, video, join(root, 'mission.mp4'), fps, 'image/jpeg', [
    '-an',
    '-c:v',
    'libx264',
    '-threads',
    '4',
    '-pix_fmt',
    'yuv420p',
    '-crf',
    '16',
    '-preset',
    'veryfast',
    '-movflags',
    '+faststart',
  ]);
  const preview = transport + Math.round((end - transport) * 0.33);
  await writeFile(join(root, 'transport.png'), await capture(page, preview));
  console.log('Exported', video.length / fps, 's');
}).catch((error) => {
  console.error(error);
  process.exitCode = 1;
});
