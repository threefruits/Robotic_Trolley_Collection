'use strict';

const assert = require('node:assert/strict');
const { withCanvas, loadReplay } = require('./replay.cjs');

const viewport = { width: 1280, height: 800 };
withCanvas({ viewport, reducedMotion: 'no-preference' }, async (page) => {
  const requests = [];
  page.on('request', (request) => requests.push(request.url()));
  const read = () => page.evaluate(() => window.replay.status());
  const press = (key) => page.keyboard.press(key);
  async function assertFrame(pos, stage, count) {
    const state = await read();
    assert.deepEqual([state.pos, state.stage, state.count], [pos, stage, count]);
  }
  const visitTransitions = () =>
    page.evaluate(() => {
      const { info, seek } = window.replay;
      for (const frame of info.events) seek(frame);
      seek(info.end);
    });

  const { demo, starts, transport, end } = await loadReplay(page, 'output');
  assert.equal(demo, 'pipeline');
  assert.equal(starts.length, 10);
  const canvas = page.locator('canvas');
  assert.equal(await page.locator('body > :visible').count(), 1);
  assert.deepEqual(await canvas.boundingBox(), { x: 0, y: 0, ...viewport });
  await page.waitForFunction(() => window.replay.status().pos > 0);
  await canvas.click();
  assert.equal((await read()).playing, false);

  for (let j = 0; j < starts.length; ++j) {
    await press(String((j + 1) % 10));
    await assertFrame(starts[j], 'Approach', j);
  }
  await press('n');
  assert.equal((await read()).stage, 'Dock');
  await press('b');
  await assertFrame(starts[9], 'Approach', 9);
  await press('t');
  await assertFrame(transport, 'Transport', 10);
  await press('m');
  await press('p');
  assert.equal((await read()).full, true);
  assert.equal((await read()).paths, false);
  await press('=');
  assert.equal((await read()).speed, 16);
  await press('-');
  assert.equal((await read()).speed, 8);
  await press('Space');
  await page.waitForFunction((t) => window.replay.status().pos > t, transport);
  await press('Space');
  assert.equal((await read()).playing, false);
  await page.mouse.move(200, 400);
  await page.mouse.down();
  await page.mouse.move(640, 400, { steps: 4 });
  await page.mouse.up();
  assert.equal((await read()).pos, end / 2);
  await press('Home');
  await press('ArrowRight');
  await press('Shift+ArrowLeft');
  assert.equal((await read()).pos, 9);
  await press('m');
  await press('p');

  const portrait = { width: 390, height: 844 };
  await page.setViewportSize(portrait);
  await page.waitForFunction(({ width, height }) => {
    const canvas = document.querySelector('canvas');
    return canvas.width === width && canvas.height === height;
  }, portrait);
  assert.deepEqual(await canvas.boundingBox(), { x: 0, y: 0, ...portrait });
  await visitTransitions();
  await assertFrame(end, 'Complete', 10);
  await page.emulateMedia({ reducedMotion: 'reduce' });
  await loadReplay(page, 'output');
  await assertFrame(0, 'Approach', 0);
  assert.equal((await read()).playing, false);

  // Standalone runs must ignore shortcuts for chapters they do not contain.
  for (const name of ['single', 'together']) {
    const info = await loadReplay(page, 'output/' + name);
    const single = name === 'single';
    assert.equal(info.demo, name);
    assert.equal(info.transport, single ? null : 0);
    assert.equal(info.starts.length, single ? 1 : 0);
    await press('t');
    await press('0');
    assert.equal((await read()).pos, 0);
    await visitTransitions();
    if (single) await assertFrame(info.end, 'Back out', 1);
    else await assertFrame(info.end, 'Complete', 10);
  }
  assert.deepEqual(requests, []);
  console.log('Offline playback, map layout, controls and transitions passed for all three demos.');
}).catch((error) => {
  console.error(error);
  process.exitCode = 1;
});
