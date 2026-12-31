'use strict';

const { chromium } = require('playwright');
const { readFile } = require('node:fs/promises');
const { join } = require('node:path');
const mountReplay = require('../viewer/replay.cjs');

async function withCanvas({ viewport, headless = true, reducedMotion = 'reduce' }, run) {
  const browser = await chromium.launch({ channel: process.env.BROWSER_CHANNEL, headless });
  try {
    const page = await browser.newPage({ viewport, reducedMotion, offline: true });
    const errors = [];
    page.on('pageerror', (error) => errors.push(error));
    await run(page);
    if (errors.length) throw errors[0];
  } finally {
    await browser.close();
  }
}

async function loadReplay(page, directory) {
  const json = await readFile(join(directory, 'replay.json'), 'utf8');
  // A new document clears any previous playback loop and input listeners.
  await page.goto('about:blank');
  return page.evaluate(mountReplay, json);
}

module.exports = { withCanvas, loadReplay };

if (require.main === module) {
  withCanvas({ viewport: null, headless: false, reducedMotion: null }, async (page) => {
    await loadReplay(page, process.argv[2] || 'output');
    await page.waitForEvent('close', { timeout: 0 });
  }).catch((error) => {
    console.error(error);
    process.exitCode = 1;
  });
}
