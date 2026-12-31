'use strict';

const { spawn } = require('node:child_process');
const { once } = require('node:events');
const { rename, rm } = require('node:fs/promises');
const { extname } = require('node:path');
const { pipeline } = require('node:stream/promises');

async function capture(page, frame, type = 'image/png') {
  const encoded = await page.evaluate(([p, format]) => window.replay.render(p, format), [frame, type]);
  return Buffer.from(encoded, 'base64');
}

// Keep just one frame in memory for holds at the start and end of the animation.
async function* images(page, frames, type) {
  let previous, buffer;
  for (const frame of frames) {
    if (frame !== previous) {
      buffer = await capture(page, frame, type);
      previous = frame;
    }
    yield buffer;
  }
}

async function encode(page, frames, target, fps, type, options) {
  const temp = target + '.' + process.pid + extname(target);
  const ff = spawn(
    'ffmpeg',
    [
      '-v',
      'error',
      '-y',
      '-f',
      'image2pipe',
      '-framerate',
      String(fps),
      '-c:v',
      type === 'image/png' ? 'png' : 'mjpeg',
      '-i',
      'pipe:0',
      ...options,
      temp,
    ],
    { stdio: ['pipe', 'inherit', 'inherit'] }
  );
  try {
    const [[code]] = await Promise.all([once(ff, 'close'), pipeline(images(page, frames, type), ff.stdin)]);
    if (code !== 0) throw Error('FFmpeg exited with ' + code);
    await rename(temp, target);
  } finally {
    if (ff.exitCode === null) ff.kill();
    await rm(temp, { force: true });
  }
}

module.exports = { capture, encode };
