// Opens the real page in Chrome and uses it as a reader would.
//   cd tests/browser && npm install && npm test [flow ...]
// CHROME: the browser, if not /usr/bin/google-chrome. SHOTS: a folder for pictures of failures and layouts.
const assert = require('node:assert/strict');
const { createHash } = require('node:crypto');
const fs = require('node:fs');
const http = require('node:http');
const os = require('node:os');
const path = require('node:path');
const puppeteer = require('puppeteer-core');

const ROOT = path.resolve(__dirname, '../..');
const AT_ONCE = Math.max(1, Math.min(6, os.availableParallelism() >> 1));
const FLOW_LIMIT_S = Number(process.env.FLOW_LIMIT_S ?? 90);
const TYPES = { '.html': 'text/html', '.js': 'text/javascript', '.mjs': 'text/javascript', '.css': 'text/css', '.wasm': 'application/wasm' };

const server = http.createServer((request, response) => {
  const file = path.join(ROOT, path.normalize(decodeURIComponent(request.url.split('?')[0])));
  fs.readFile(file, (error, data) => {
    response.writeHead(error ? 404 : 200, { 'content-type': TYPES[path.extname(file)] ?? 'text/plain' });
    response.end(data);
  });
});

/** Small helpers around one open page. */
class Reader {
  constructor(page, url) { this.page = page; this.url = url; this.problems = []; }

  async open(query = '') {
    await this.page.goto(this.url + query);
    await this.loaded();
  }
  loaded() { return this.until(() => document.getElementById('loading').hidden && window.steerpy.player.state, 60000); }
  /** Only the flows about the 3D view need it; without it the others are faster. */
  without3D() { return this.page.evaluateOnNewDocument(() => localStorage.setItem('steerpy.show3d', 'off')); }
  until(condition, timeout = 10000, ...args) { return this.page.waitForFunction(condition, { timeout, polling: 50 }, ...args); }
  click(selector) { return this.page.evaluate(selector => document.querySelector(selector).click(), selector); }
  text(id) { return this.page.evaluate(id => document.getElementById(id).textContent, id); }
  hidden(id) { return this.page.evaluate(id => document.getElementById(id).hidden, id); }
  code(name) { return this.page.evaluate(name => window.steerpy.editor.getCode(name), name); }
  write(files) { return this.page.evaluate(files => { for (const [n, t] of Object.entries(files)) window.steerpy.editor.setCode(n, t); }, files); }
  replace(name, before, after) {
    return this.page.evaluate((name, before, after) => {
      const { editor } = window.steerpy;
      editor.setCode(name, editor.getCode(name).replace(before, after));
    }, name, before, after);
  }
  leaveFields() { return this.page.evaluate(() => document.activeElement.blur()); }
  player() {
    return this.page.evaluate(() => {
      const { state, paused, problem, started, limits, settings, model, manual, speed, world } = window.steerpy.player;
      return { ...state, paused, problem, started, limits, settings, model, manual, rate: speed, world };
    });
  }
  async set(id, value) {
    await this.page.evaluate((id, value) => {
      const input = document.getElementById(id);
      if (input.type === 'checkbox') input.checked = value;
      else input.value = value;
      input.dispatchEvent(new Event('change'));
    }, id, value);
  }
  async press(...keys) {
    const { keyboard } = this.page;
    for (const key of keys.slice(0, -1)) await keyboard.down(key);
    await keyboard.press(keys.at(-1));
    for (const key of keys.slice(0, -1)) await keyboard.up(key);
  }
  async error() {
    await this.until(() => !document.getElementById('error').hidden);
    return `${await this.text('errorPlace')}: ${await this.text('errorMessage')}`;
  }
  /** Run steps while paused and return where the car ends up. */
  async steps(count) {
    return this.page.evaluate(async count => {
      const { player } = window.steerpy;
      const target = player.state.frame + count;
      for (let i = 0; i < count; i++) player.stepOnce();
      while (player.state.frame < target) await new Promise(requestAnimationFrame);
      return [player.state.x, player.state.y, player.state.heading_deg, player.state.speed];
    }, count);
  }
  /** Parts of the page that stick out of the window, or out of the card they are in. */
  outside() {
    return this.page.evaluate(() => {
      const seen = element => element.checkVisibility({ visibilityProperty: true }) && element.getBoundingClientRect().width > 0;
      const bad = [];
      for (const element of document.querySelectorAll('#app button, #app select, #app .card, #app canvas, #app h1, #app h2, #app .status, #app .value, #app p, #edited')) {
        if (!seen(element) || element.closest('#tabs, #handles, #obstacleHandles, #resizeObstacle, dialog:not([open]), details:not([open]) > div')) continue;
        const box = element.getBoundingClientRect();
        const frame = element.closest('dialog') ? { left: 0, right: innerWidth, top: -1e6, bottom: 1e6 } : { left: 0, right: innerWidth, top: 0, bottom: innerHeight };
        const card = element.parentElement.closest('.card, h1')?.getBoundingClientRect();
        const inside = limits => box.left >= limits.left - 1 && box.right <= limits.right + 1 && box.top >= limits.top - 1 && box.bottom <= limits.bottom + 1;
        if (!inside(frame) || (card && !inside(card) && !element.closest('details > div'))) bad.push(element.id || element.className || element.textContent.slice(0, 20));
      }
      return bad;
    });
  }
}

const controller = body => `def controller(car, trajectory):\n    ${body}\n`;
const flows = {
  async drive(reader) {
    await reader.without3D();
    await reader.open('?lesson=part-1');
    await reader.until(() => window.steerpy.player.state.time > 6, 25000);
    const { speed, off_middle, rate, target_speed } = await reader.player();
    assert(Math.abs(speed - 5) < 0.5, `speed ${speed}`);
    assert.equal(target_speed, 5);
    assert(off_middle < 2, `off the middle by ${off_middle}`);
    assert(rate > 0.9, `ran at ${rate} of real time`);
    assert.match(await reader.text('speedValue'), /^[45]\.\d\d \/ 5\.0$/);
    assert.match(await reader.text('offMiddle'), /^off middle \d\.\d\d m$/);
    assert.match(await reader.text('offMiddleMax'), /^max \d\.\d\d m$/);
    assert.match(await reader.text('status'), /Running/);

    await reader.click('#pause');
    await reader.click('#restart');
    await reader.until(() => window.steerpy.player.state.frame === 0);
    assert.equal((await reader.player()).paused, true, 'a restart keeps the pause');
    const first = await reader.steps(90);
    await reader.click('#restart');
    await reader.until(() => window.steerpy.player.state.frame === 0);
    assert.deepEqual(await reader.steps(90), first, 'a restart repeats the run exactly');
  },

  async panels(reader) {
    await reader.without3D();
    await reader.open();
    const planner = draw => `def planner(car, world_model):\n${draw}    return []\n`;
    await reader.write({
      'planner.py': planner("    drawLine([(0, -6), (50, -6)], panel='SL', axes=('s', 'l'))\n    drawLine([(0, 0), (50, 3)], 0.3, 'red', panel='SL')\n"),
      'controller.py': controller('return [0.3, 0]'),
    });
    await reader.click('#run');
    await reader.until(() => document.querySelector('[data-panel="SL"] canvas')?.clientHeight > 40, 15000);
    assert.match(await reader.page.$eval('[data-panel="SL"] h2', h2 => h2.textContent), /^SL s across, l up$/);
    const box = await reader.page.$eval('[data-panel="SL"]', card => card.getBoundingClientRect().width);
    const plot = await reader.page.$eval('#steerPlot', canvas => canvas.getBoundingClientRect().width);
    assert(Math.abs(box - plot) < 4, `the panel is as wide as the plots: ${box} and ${plot}`);

    // no lines into it, no panel
    await reader.write({ 'planner.py': planner('') });
    await reader.click('#run');
    await reader.until(() => !document.querySelector('[data-panel]'), 15000);
  },

  async endless(reader) {
    await reader.without3D();
    await reader.open();
    const recover = async () => {
      await reader.write({ 'controller.py': controller('return [0.2, 0]') });
      await reader.click('#runAgain');
      await reader.until(() => window.steerpy.player.state?.speed > 0.1 && !window.steerpy.player.paused, 30000);
      assert.equal(await reader.hidden('stopped'), true);
    };
    for (const body of ['while True: pass', 'while True: print("again")']) {
      await reader.write({ 'controller.py': controller(body) });
      await reader.click('#run');
      // the page must keep drawing while the code hangs
      const frames = await reader.page.evaluate(async () => {
        let count = 0;
        const end = performance.now() + 1000;
        while (performance.now() < end) { await new Promise(requestAnimationFrame); count++; }
        return count;
      });
      assert(frames > 20, `only ${frames} frames in the second of the hang`);
      await reader.until(() => !document.getElementById('stopped').hidden, 8000);
      assert.match(await reader.text('stopped'), /2 seconds/);
      await reader.until(() => /too slow/.test(document.getElementById('status').textContent));
      await recover();
    }
    const lines = await reader.page.evaluate(() => document.getElementById('log').children.length);
    assert(lines <= 500, `${lines} log lines`);

    // an endless file that was saved must not lock the reader out
    await reader.write({ 'controller.py': 'while True: pass\n' });
    await reader.press('Control', 's');
    await reader.page.goto(reader.url);
    await reader.until(() => /2 seconds/.test(document.getElementById('stopped').textContent), 60000);
    await recover();
  },

  async errors(reader) {
    await reader.without3D();
    await reader.open();
    const cases = [
      ['controller.py', 'def controller(car, trajectory):\n    x = 1\n    return [x, oops]\n', /line 3.*oops/],
      ['planner.py', 'def planner(car)\n    pass\n', /line 1/],
      ['world_config.py', 'waypoints = 5\n', /line 1.*waypoints/],
      ['car_models.py', 'x = 1\n', /step\(state, dt\)/],
      ['car_config.py', 'car_config = 1\n', /car_config/],
      ['simulate_one_step.py', 'def simulate_one_step(car, world_model):\n    pass\n    (', /line 3/],
    ];
    for (const [name, code, message] of cases) {
      const before = await reader.code(name);
      await reader.write({ [name]: code });
      await reader.click('#run');
      const text = await reader.error();
      assert.match(text, message, name);
      assert.equal(await reader.page.evaluate(() => window.steerpy.editor.activeFile()), name, `${name} is open`);
      const { paused, problem } = await reader.player();
      assert.deepEqual([paused, problem], [true, 'error'], `${name} stops the car`);
      if (/line \d/.test(text)) assert.equal((await reader.page.$$('.error-line')).length, 1, `${name} line is marked`);
      await reader.write({ [name]: before });
      await reader.click('#run');
      await reader.until(() => document.getElementById('error').hidden && !window.steerpy.player.paused);
    }
    // an error while a page loads: the rest of the code must work after the fix
    await reader.write({ 'planner.py': 'oops\n', 'controller.py': controller('return [0.5, 0]') });
    await reader.press('Control', 's');
    await reader.open();
    assert.match(await reader.error(), /planner\.py, line 1/);
    await reader.write({ 'planner.py': 'def planner(car, world_model):\n    return []\n' });
    await reader.click('#run');
    await reader.until(() => window.steerpy.player.state.speed > 1);
  },

  async controls(reader) {
    const { page } = reader;
    const { keyboard } = page;
    await reader.without3D();
    await reader.open();
    await reader.leaveFields();
    await keyboard.press('Space');
    assert.equal((await reader.player()).paused, true);
    const { frame } = await reader.player();
    await reader.click('#step');
    await reader.until(frame => window.steerpy.player.state.frame > frame, 5000, frame);

    // after a mouse click on a button, Space still pauses and resumes
    await page.click('#restart');
    await reader.until(() => window.steerpy.player.state.frame === 0);
    await keyboard.press('Space');
    assert.equal((await reader.player()).paused, false);

    // manual driving
    await reader.set('driver', 'keys');
    assert.match(await reader.text('toastText'), /arrow keys/);
    await keyboard.down('ArrowUp');
    await keyboard.down('ArrowRight');
    await reader.until(() => window.steerpy.player.state.speed > 1 && window.steerpy.player.state.steer_angle_deg > 5);
    await keyboard.up('ArrowUp');
    await keyboard.up('ArrowRight');

    // Ctrl+Enter in the editor gives control back to the code
    await page.focus('#editor .CodeMirror textarea');
    await reader.press('Control', 'Enter');
    await reader.until(() => window.steerpy.player.manual === null);

    // and so does Reset, also when no code was changed
    await reader.set('driver', 'keys');
    assert.equal(await page.$eval('#reset', button => button.disabled), false);
    await reader.click('#reset');
    await reader.until(() => window.steerpy.player.manual === null && document.getElementById('reset').disabled);
    await page.focus('#editor .CodeMirror textarea');

    // typing in the editor must not pause or zoom; Ctrl+S keeps the code across a reload, under the old keys
    await keyboard.type('# - +');
    assert.equal((await reader.player()).paused, false);
    await reader.press('Control', 's');
    await reader.until(() => localStorage.getItem('steerpy.v3.controller.py')?.includes('# - +'));
    const saved = await page.evaluate(() => localStorage.getItem('steerpy.v3.controller.py'));
    await reader.open();
    assert.equal(await reader.code('controller.py'), saved);

    // settings
    await page.click('#openSettings');
    await reader.set('friction', 0.4);
    await reader.set('cfgMaxSpeed', 7);
    await reader.set('vehLength', 99);
    await reader.until(() => window.steerpy.player.limits.max_speed === 7 && window.steerpy.player.limits.length === 8);
    assert.equal((await reader.player()).settings.friction, 0.4);
    await reader.click('#copyLimits');
    await reader.until(() => /"max_speed": 7,/.test(window.steerpy.editor.getCode('car_config.py')));
    await reader.set('showLidar', true);
    await reader.until(() => /\d m$/.test(document.querySelector('[data-beam="270"]').textContent));
    for (const model of ['bicycle', 'ackermann', 'drift', 'custom', 'kinematic']) {
      await reader.set('model', model);
      await reader.until(model => window.steerpy.player.model === model, 5000, model);
    }
    await reader.set('timeScale', '2');
    assert.equal(await page.evaluate(() => window.steerpy.player.timeScale), 2);
    await keyboard.press('Escape');
    assert.equal(await page.$eval('#settings', dialog => dialog.open), false);

    // files: the More menu opens a file in a tab, imports and exports it
    await page.click('#more summary');
    await page.evaluate(() => [...document.querySelectorAll('#moreFiles button')].find(b => b.textContent.startsWith('simulate_one_step')).click());
    assert.equal(await page.$eval('#tabs [aria-selected=true]', tab => tab.dataset.file), 'simulate_one_step.py');
    await page.evaluate(() => window.steerpy.editor.openFile('controller.py'));
    const file = path.join(fs.mkdtempSync(path.join(os.tmpdir(), 'steerpy-')), 'mine.py');
    fs.writeFileSync(file, controller('return [0.3, 0]'));
    await page.click('#more summary');
    const [chooser] = await Promise.all([page.waitForFileChooser(), page.click('#importFile')]);
    await chooser.accept([file]);
    await reader.until(() => /return \[0\.3, 0\]/.test(localStorage.getItem('steerpy.v3.controller.py')));
    fs.rmSync(path.dirname(file), { recursive: true });
    await reader.click('#exportFile');
    await reader.until(() => /controller_\d{8}_\d{6}\.py/.test(document.getElementById('toastText').textContent));

    // reset and undo
    await reader.click('#reset');
    await reader.until(() => /back to the original/.test(document.getElementById('toastText').textContent));
    assert.match(await reader.code('controller.py'), /accel_cmd = 0\.0/);
    assert.equal((await reader.player()).limits.max_speed, 10);
    await reader.click('#undo');
    await reader.until(() => /return \[0\.3, 0\]/.test(window.steerpy.editor.getCode('controller.py')));

    // keyboard only: tabs, then the editor and out of it again
    await page.focus('#tabs [aria-selected=true]');
    await keyboard.press('ArrowRight');
    assert.equal(await page.evaluate(() => document.activeElement.dataset.file), 'planner.py');
    await page.focus('#editor .CodeMirror textarea');
    await keyboard.press('Escape');
    assert.equal(await page.evaluate(() => document.activeElement.tagName), 'BODY');
  },

  /** Selected text is marked where else it is; Ctrl+F searches the open file. */
  async find(reader) {
    const { page } = reader;
    const { keyboard } = page;
    const shown = () => page.$$eval('.search-match', marks => marks.length);
    const count = () => reader.text('searchCount');
    await reader.without3D();
    await reader.open();
    await page.evaluate(() => window.steerpy.editor.openFile('controller.py'));
    const places = (await reader.code('controller.py')).split('accel_cmd').length - 1;
    assert.ok(places >= 3, 'accel_cmd is in controller.py more than twice');

    // select one accel_cmd: the others are marked too
    await page.focus('#editor .CodeMirror textarea');
    await page.evaluate(() => {
      const mirror = document.querySelector('.CodeMirror').CodeMirror;
      const cursor = mirror.getSearchCursor('accel_cmd');
      cursor.findNext();
      mirror.setSelection(cursor.from(), cursor.to());
    });
    await reader.until(places => document.querySelectorAll('.cm-matchhighlight').length >= places, 5000, places);

    // Ctrl+F starts from the selected text; Enter and Shift+Enter go around
    await reader.press('Control', 'f');
    assert.equal(await reader.hidden('search'), false);
    assert.equal(await page.evaluate(() => document.activeElement.id), 'searchText');
    assert.equal(await page.$eval('#searchText', input => input.value), 'accel_cmd');
    assert.equal(await count(), `1 of ${places}`);
    assert.equal(await shown(), places);
    await keyboard.press('Enter');
    assert.equal(await count(), `2 of ${places}`);
    await reader.press('Shift', 'Enter');
    await reader.press('Shift', 'Enter');
    assert.equal(await count(), `${places} of ${places}`);
    await reader.click('#searchNext');
    assert.equal(await count(), `1 of ${places}`);

    // typing in the box does not pause or zoom; nothing found says so
    const { paused } = await reader.player();
    await page.$eval('#searchText', input => input.select());
    await keyboard.type('no such +text');
    assert.equal(await count(), 'none');
    assert.equal(await shown(), 0);
    assert.equal((await reader.player()).paused, paused);

    // another file: found again there
    await page.$eval('#searchText', input => input.select());
    await keyboard.type('def ');
    await page.evaluate(() => window.steerpy.editor.openFile('planner.py'));
    await reader.until(() => /^\d+$|of/.test(document.getElementById('searchCount').textContent));
    assert.ok(await shown() > 0, 'matches in planner.py');

    // Escape closes it and gives the keys back to the editor
    await page.focus('#searchText');
    await keyboard.press('Escape');
    assert.equal(await reader.hidden('search'), true);
    assert.equal(await shown(), 0);
    assert.equal(await page.evaluate(() => !!document.activeElement.closest('.CodeMirror')), true);
  },

  /** The plots keep the run before as a faint line, to compare with. */
  async compare(reader) {
    const before = () => reader.page.evaluate(() => {
      const { before } = window.steerpy.player;
      const label = document.querySelector('.plot .before');
      const { trailBefore } = window.steerpy.player;
      return { seconds: (before?.length ?? 0) / 100, speed: before?.at(-1)[1], label: label.checkVisibility(), trail: trailBefore.length, key: document.getElementById('beforeKey').checkVisibility() };
    });
    const restarted = () => reader.until(() => window.steerpy.player.state.time < 0.5);
    await reader.without3D();
    await reader.open();
    await reader.write({ 'controller.py': controller('return [0.5, 0]') });
    await reader.click('#restart');
    await reader.until(() => window.steerpy.player.state.time > 2);
    assert.equal((await before()).label, false, 'nothing to compare the first run with');

    await reader.write({ 'controller.py': controller('return [0.1, 0]') });
    await reader.click('#restart');
    await restarted();
    await reader.until(() => !document.querySelector('.plot .before').hidden);
    const first = await before();
    assert(first.seconds > 2 && first.speed > 8 && first.trail >= 20 && first.key, JSON.stringify(first));
    assert.equal(first.label, true);

    // a second press right away keeps it, and so does Run
    await reader.click('#restart');
    await reader.until(() => window.steerpy.player.state.time > 0.3);
    await reader.click('#run');
    await reader.until(() => window.steerpy.player.state.time > 1.5);
    assert.deepEqual(await before(), first);

    await reader.click('#restart');
    await restarted();
    assert((await before()).speed < 3, 'now it is the slow run');
    await reader.click('#reset');
    await reader.until(() => document.querySelector('.plot .before').hidden);
    assert.equal((await before()).seconds + (await before()).trail, 0);
  },

  /** The path editor in a post on a phone: the map is big enough for a finger, and does not lose height to the buttons. */
  async roadOnPhone(reader) {
    const { page } = reader;
    await reader.without3D();
    await page.setViewport({ width: 390, height: 844 });
    await page.goto(reader.url.replace('index.html', 'robots.txt'));
    await page.evaluate(url => {
      window.told = [];
      window.addEventListener('message', event => window.told.push(event.data));
      const frame = Object.assign(document.createElement('iframe'), { src: url + '?lesson=part-0&embed&look=bench' });
      frame.style.cssText = 'position: fixed; inset: 0 0 auto; width: 100%; height: 354px; border: 0';
      document.body.append(frame);
      window.send = message => frame.contentWindow.postMessage({ to: 'steerpy', ...message }, '*');
    }, reader.url);
    await reader.until(() => window.told.some(({ event }) => event === 'ready'), 60000);
    await page.evaluate(() => { window.send({ action: 'show', parts: ['top'], main: 'top' }); window.send({ action: 'edit road' }); });
    const frame = page.frames().find(frame => frame.url().includes('embed'));
    await frame.waitForFunction(() => window.steerpy.track.bigView.points, { timeout: 20000 });
    const { map, turn } = await frame.evaluate(() => ({
      map: document.getElementById('bigArea').getBoundingClientRect().height,
      turn: document.getElementById('turnObstacle').getBoundingClientRect().right,
    }));
    assert(map > 200, `the map is ${map} px high`);
    assert(turn < 390, 'Turn can be seen next to Add obstacle');
  },

  /** On a phone, a step with a main card makes the others small. The next step without one shows them again, but not what the reader made small. */
  async cardsOnAPhone(reader) {
    const { page } = reader;
    await reader.without3D();
    await page.setViewport({ width: 390, height: 844 });
    await page.goto(reader.url.replace('index.html', 'robots.txt'));
    await page.evaluate(url => {
      window.told = [];
      window.addEventListener('message', event => window.told.push(event.data));
      const frame = Object.assign(document.createElement('iframe'), { src: url + '?lesson=part-4a&embed&look=bench' });
      frame.style.cssText = 'position: fixed; inset: 0 0 auto; width: 100%; height: 354px; border: 0';
      document.body.append(frame);
      window.send = message => frame.contentWindow.postMessage({ to: 'steerpy', ...message }, '*');
    }, reader.url);
    await reader.until(() => window.told.some(({ event }) => event === 'ready'), 60000);
    const frame = page.frames().find(frame => frame.url().includes('embed'));
    const show = main => page.evaluate(main => window.send({ action: 'show', parts: ['top', 'SL'], main }), main);
    const isSmall = small => frame.waitForFunction(small => document.querySelector('[data-panel=SL]')?.classList.contains('small') === small, { timeout: 20000 }, small);
    await show('top');
    await page.evaluate(() => window.send({ action: 'run', run: 1 }));
    await isSmall(true);
    await show(undefined);
    await isSmall(false);
    const bottom = await frame.$eval('[data-panel=SL]', card => card.getBoundingClientRect().bottom);
    assert(bottom <= 354, `the SL card ends at ${bottom} of 354 px`);
    await frame.$eval('[data-panel=SL] .shrink', button => button.click());
    await show('top');
    await show(undefined);
    await isSmall(true);
  },

  /** A lesson in a frame of another page, which starts its runs. */
  async embed(reader) {
    const { page } = reader;
    await reader.without3D();
    const other = reader.url.replace('index.html', 'robots.txt');
    await page.goto(other);
    const saved = '# mine\nKP_SPEED = 9\n';
    await page.evaluate((url, saved) => {
      localStorage.setItem('steerpy.lesson.part-1.controller.py', saved);
      window.told = [];
      window.addEventListener('message', event => window.told.push(event.data));
      const frame = Object.assign(document.createElement('iframe'), { src: url + '?lesson=part-1&embed', width: 700, height: 500 });
      document.body.append(frame);
      window.send = message => frame.contentWindow.postMessage({ to: 'steerpy', ...message }, '*');
    }, reader.url, saved);
    await reader.until(() => window.told.some(({ event }) => event === 'ready'), 60000);
    const frame = page.frames().find(frame => frame.url().includes('embed'));
    const car = () => frame.evaluate(() => {
      const { player, editor } = window.steerpy;
      return { time: player.state.time, speed: player.state.speed, paused: player.paused, code: editor.getCode('controller.py') };
    });

    const before = await car();
    assert.equal(before.time, 0, 'the car waits for the first run');
    assert(!before.code.includes('# mine'), "the lesson's code, not the reader's");
    const shown = await frame.evaluate(() => ['run', 'openSettings', 'editPath', 'pause'].filter(id => document.getElementById(id).checkVisibility()));
    assert.deepEqual(shown, [], 'none of the tools');

    await page.evaluate(() => window.send({ action: 'run', run: 1, set: { KI_SPEED: 0 } }));
    await reader.until(() => window.told.some(({ event, run, time }) => event === 'time' && run === 1 && time > 5), 20000);
    const alone = await car();
    assert.match(alone.code, /^KI_SPEED = 0$/m);
    assert(Math.abs(alone.speed - 4.41) < 0.02, `P alone ends up at ${alone.speed}`);

    // the next run starts from the lesson again, and a pause right after it is not lost
    await page.evaluate(() => { window.send({ action: 'run', run: 2, set: { KP_SPEED: 1 } }); window.send({ action: 'pause' }); });
    await frame.waitForFunction(() => window.steerpy.player.paused);
    const next = await car();
    assert.match(next.code, /^KI_SPEED = 0\.02$/m);
    assert.match(next.code, /^KP_SPEED = 1$/m);
    assert(next.time < 1);

    // lists over several lines, another lesson with one of its edits, and fast forward up to a time
    await page.evaluate(() => {
      window.send({ action: 'show', parts: ['top', 'log'], zoom: 0.5 });
      window.send({ action: 'run', run: 4, lesson: 'part-4a', set: { obstacles: [[1, 2, 3, 4, 0]] }, fast: { speed: 4, until: 2 } });
    });
    await reader.until(() => window.told.some(({ run, time }) => run === 4 && time > 2.5), 20000);
    const [world, scale, top] = await frame.evaluate(() => [window.steerpy.player.world.obstacles.length, window.steerpy.player.timeScale,
      document.getElementById('topCanvas').checkVisibility()]);
    assert.deepEqual([world, scale, top], [1, 1, true]);
    await page.evaluate(() => window.send({ action: 'run', run: 5, lesson: 'part-2', edit: 'touch or not' }));
    await reader.until(() => window.told.some(({ run }) => run === 5));
    assert.match((await car()).code, /total \+= WEIGHT_CRASH$/m);

    // the LiDAR's beams, only while a step asks for them
    const beams = () => frame.evaluate(() => Boolean(window.steerpy.player.lidarOn && window.steerpy.player.state.lidar));
    assert.equal(await beams(), false);
    await page.evaluate(() => window.send({ action: 'show', parts: ['top'], lidar: true }));
    await reader.until(() => window.frames[0].steerpy.player.state.lidar);
    assert.equal(await beams(), true);
    await page.evaluate(() => window.send({ action: 'show', parts: ['top'] }));
    await reader.until(() => !window.frames[0].steerpy.player.lidarOn);

    // it pauses at the time asked for, and the last time told is the one on the screen; the map shows the whole road
    await page.evaluate(() => {
      window.send({ action: 'show', parts: ['top'], zoom: 'road' });
      window.send({ action: 'run', run: 6, lesson: 'part-0', stop: 1.5 });
    });
    await reader.until(() => window.told.some(({ run, time }) => run === 6 && time >= 1.5), 20000);
    const stopped = await car();
    assert.equal(await frame.evaluate(() => window.steerpy.player.paused), true);
    assert.equal(stopped.time, await page.evaluate(() => window.told.findLast(({ event, run }) => event === 'time' && run === 6).time));
    assert(stopped.time < 1.7, `paused at ${stopped.time}`);
    assert(await frame.evaluate(() => {
      const { topView: { scale, canvas }, player: { world: { path } } } = window.steerpy;
      const across = axis => Math.max(...path.map(point => point[axis])) - Math.min(...path.map(point => point[axis]));
      return across(0) * scale < canvas.clientWidth && across(1) * scale < canvas.clientHeight;
    }), 'the whole road fits');

    // one step at a time, with two edits: the planner speaks on the 1st step and on the 11th, the controller on each
    await page.evaluate(() => {
      window.send({ action: 'show', parts: ['log'], lines: 20 });
      window.send({ action: 'run', run: 7, lesson: 'part-0', edit: ['the planner says so', 'the controller says so'], hold: true });
    });
    await reader.until(() => window.frames[0].steerpy.player.still && window.frames[0].steerpy.player.state.time === 0);
    const startedAt = (await car()).time;
    for (let i = 1; i <= 11; i++) {
      await page.evaluate(() => window.send({ action: 'step' }));
      await reader.until(time => window.told.some(told => told.run === 7 && Math.abs(told.time - time) < 1e-6), 5000, startedAt + i / 100);
    }
    const said = await frame.evaluate(() => document.querySelector('.embed-log p').textContent.split('\n').map(line => line.split(':')[0]));
    assert.equal(startedAt, 0);
    assert.deepEqual(said, ['planner', ...Array(10).fill('controller'), 'planner', 'controller']);

    await page.evaluate(() => window.send({ action: 'run', run: 3, set: { KI_SPEED: '0; import os' } }));
    await reader.until(() => window.told.some(({ event, run }) => event === 'error' && run === 3));
    assert(!(await car()).code.includes('import os'), 'only values');
    assert.equal(await page.evaluate(() => localStorage.getItem('steerpy.lesson.part-1.controller.py')), saved);
  },

  async lessons(reader) {
    const { page } = reader;
    const keys = () => page.evaluate(() => Object.keys(localStorage).filter(key => key !== 'steerpy.show3d').sort());
    const atTwoSeconds = async () => {
      await reader.until(() => window.steerpy.player.history.length > 120, 20000);
      return page.evaluate(() => window.steerpy.player.history[119]);
    };
    await reader.without3D();

    // the sandbox has the reader's own code
    await reader.open();
    await reader.write({ 'controller.py': controller('return [0.9, 0]  # mine') });
    await reader.press('Control', 's');
    await reader.until(() => localStorage.getItem('steerpy.v3.controller.py')?.includes('# mine'));
    const sandboxKeys = await keys();

    await reader.open('?lesson=part-1');
    assert.match(await reader.text('title'), /^Part 1/);
    assert.equal(await reader.hidden('edited'), true);
    const first = await atTwoSeconds();

    // change one constant with a button, see it work, and find it again after a reload
    await reader.click('#suggestions button');
    await reader.until(() => /^KI_SPEED = 0: /.test(document.getElementById('toastText').textContent));
    assert.match(await reader.code('controller.py'), /^KI_SPEED = 0$/m);
    assert.equal(await reader.hidden('edited'), false);
    await reader.set('friction', 0.5);
    assert.deepEqual(await keys(), ['steerpy.lesson.part-1.controller.py', ...sandboxKeys], 'only the changed file is saved');
    await reader.open('?lesson=part-1');
    assert.equal(await reader.hidden('edited'), false);
    assert.notDeepEqual(await atTwoSeconds(), first);

    await reader.click('#reset');
    await reader.until(() => /from the post are back/.test(document.getElementById('toastText').textContent));
    assert.equal(await reader.hidden('edited'), true);
    assert.deepEqual(await keys(), sandboxKeys);
    assert.equal((await reader.player()).settings.friction, 0.16);
    assert.deepEqual(await atTwoSeconds(), first, 'the lesson repeats exactly');

    // reset also recovers from an endless loop
    await reader.write({ 'controller.py': controller('while True: pass') });
    await reader.click('#run');
    await reader.until(() => !window.steerpy.player.started, 8000);
    await reader.click('#reset');
    await reader.until(() => window.steerpy.player.started && window.steerpy.player.state.speed > 1, 30000);

    for (const id of ['part-0', 'part-2']) {
      await reader.open(`?lesson=${id}`);
      await reader.until(() => window.steerpy.player.state.speed > 3, 20000);
      assert.equal(await reader.hidden('edited'), true);
    }

    // an unknown lesson opens the sandbox and says so
    for (const id of ['part-99', '../src']) {
      await reader.open(`?lesson=${id}`);
      assert((await reader.text('tryTitle')).includes(`no lesson named “${id}”`));
      assert((await reader.code('controller.py')).includes('# mine'));
    }
  },

  /** A lesson with SCENARIOS lists them in the Scenario menu, and choosing one sets SCENARIO. */
  async scenarios(reader) {
    const { page } = reader;
    await reader.without3D();
    await reader.open('?lesson=part-4b');
    const original = await reader.code('world_config.py');
    const options = () => page.$eval('#preset', select => [...select.options].map(option => option.value));
    await reader.until(() => document.getElementById('preset').options.length > 3, 20000);
    assert.deepEqual((await options()).slice(0, 4), ['Stop and go', 'Crosswalk', 'Sudden crossing', 'City street']);
    assert.equal(await page.$eval('#preset', select => select.value), 'Stop and go');
    assert.equal((await reader.player()).world.crosswalks.length, 2);

    await reader.set('preset', 'Crosswalk');
    await reader.until(() => window.steerpy.player.world.moving_obstacles.length === 5, 10000);
    assert.match(await reader.code('world_config.py'), /^SCENARIO = "Crosswalk"$/m);
    assert.equal(await page.$eval('#preset', select => select.value), 'Crosswalk');
    await reader.until(() => window.steerpy.player.state.speed > 2, 20000);

    // a scenario with its own road: wider, with side roads and boxes on it
    await reader.set('preset', 'City street');
    await reader.until(() => window.steerpy.player.world.side_roads.length === 3, 10000);
    const city = (await reader.player()).world;
    assert.equal(city.width, 8);
    assert.equal(city.obstacles.length, 8);
    assert.equal(city.crosswalks.length, 6);
    assert.equal(await page.$eval('#preset', select => select.value), 'City street');
    await reader.until(() => window.steerpy.player.state.speed > 2, 20000);

    await reader.set('preset', 'Stop and go');
    await reader.until(original => window.steerpy.editor.getCode('world_config.py') === original, 10000, original);
    assert.equal(await reader.hidden('edited'), true);
  },

  /** On the plain page, a pasted world file with SCENARIOS lists them, and choosing one changes only SCENARIO. */
  async pastedScenarios(reader) {
    const { page } = reader;
    const options = () => page.$eval('#preset', select => [...select.options].map(option => option.value));
    await reader.without3D();
    await reader.open();
    await reader.until(() => document.getElementById('preset').value === 'Default track', 20000);
    const pasted = await page.evaluate(async () => (await fetch('lessons/part-4b/world_config.py')).text());
    await reader.write({ 'world_config.py': pasted });
    await reader.click('#run');
    await reader.until(() => document.getElementById('preset').value === 'Stop and go', 20000);
    assert.deepEqual((await options()).slice(0, 4), ['Stop and go', 'Crosswalk', 'Sudden crossing', 'City street']);
    assert(!(await options()).includes('Default track'));

    await reader.set('preset', 'Crosswalk');
    await reader.until(() => document.getElementById('toastText').textContent.startsWith('Crosswalk'), 10000);
    assert.equal((await reader.player()).world.moving_obstacles.length, 5);
    const crosswalk = pasted.replace(/^SCENARIO = .*$/m, 'SCENARIO = "Crosswalk"');
    assert.equal(await reader.code('world_config.py'), crosswalk);
    assert.equal(await page.$eval('#preset', select => select.value), 'Crosswalk');

    // a path from the menu writes over the scene's lines, but the scenarios stay, and come back whole
    await reader.set('preset', 'S-bends');
    await reader.until(() => document.getElementById('toastText').textContent.startsWith('S-bends'), 10000);
    assert.notEqual(await reader.code('world_config.py'), crosswalk);
    await reader.set('preset', 'Crosswalk');
    await reader.until(() => document.getElementById('toastText').textContent.startsWith('Crosswalk'), 10000);
    assert.equal(await reader.code('world_config.py'), crosswalk);
    assert.equal(await page.$eval('#preset', select => select.value), 'Crosswalk');

    // Reset brings back the original file, and its tracks
    await page.evaluate(() => window.steerpy.actions.reset());
    await reader.until(() => document.getElementById('preset').value === 'Default track', 20000);
    assert(!(await options()).includes('Crosswalk'));
  },

  /** The track controls change only world_config.py, and the car drives on the result. */
  async track(reader) {
    const { page } = reader;
    const waypoints = () => page.evaluate(() => window.steerpy.player.world.waypoints);
    const written = async () => [...(await reader.code('world_config.py')).matchAll(/^ +\((-?[\d.]+), (-?[\d.]+)\),/gm)].map(m => [Number(m[1]), Number(m[2])]);
    const runs = () => reader.until(() => window.steerpy.player.state.speed > 2 && window.steerpy.player.state.off_middle < 1 && !window.steerpy.player.paused);
    const point = i => page.evaluate(i => {
      const { x, y, width, height } = document.querySelectorAll('#handles button')[i].getBoundingClientRect();
      return [x + width / 2, y + height / 2];
    }, i);
    await reader.without3D();
    await reader.open('?lesson=part-1');
    const original = await reader.code('world_config.py');

    for (const name of ['S-bends', 'Hairpins']) {
      await reader.set('preset', name);
      await reader.until(name => document.getElementById('toastText').textContent.startsWith(name), 10000, name);
      assert.deepEqual(await waypoints(), await written());
      assert.equal(await page.$eval('#preset', select => select.value), name);
      await runs();
    }
    await page.click('[data-terrain=bumpy]');
    await reader.until(() => window.steerpy.player.world.terrain === 'bumpy' && window.steerpy.player.ground);
    assert.match(await reader.code('world_config.py'), /^terrain = "bumpy"$/m);
    await reader.until(() => Math.max(...window.steerpy.player.state.wheel_ground) > 0.05);
    assert((await page.evaluate(() => window.steerpy.player.ground.patches.size)) > 100);
    await page.click('[data-terrain=smooth]');
    await reader.until(() => window.steerpy.player.world.terrain === 'smooth');
    await reader.set('preset', 'Lesson track');
    await reader.until(original => window.steerpy.editor.getCode('world_config.py') === original, 5000, original);
    assert.equal(await reader.hidden('edited'), true);

    // the path editor: drag a point, add one, remove one, undo
    await page.click('#editPath');
    await reader.until(() => document.getElementById('bigView').classList.contains('editing') && !document.getElementById('bigView').hidden);
    const before = await waypoints();
    assert.equal((await page.$$('#handles button')).length, before.length);
    const top = before.length >> 1;      // a point halfway around: at the top of the map
    let [x, y] = await point(top);
    // a longer hint makes the map smaller, but must not move the points and buttons away from under the pointer
    const buttons = () => page.$$eval('.big-bar button', all => all.map(button => button.getBoundingClientRect().y));
    const buttonsBefore = await buttons();
    const [mapBefore, mapAfter] = await page.evaluate(async () => {
      const height = () => document.getElementById('bigArea').clientHeight;
      const before = height();
      document.getElementById('bigText').textContent = 'A hint of many lines. '.repeat(20);
      await new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve)));
      return [before, height()];
    });
    assert(mapAfter < mapBefore, 'the long hint made the map smaller');
    assert.deepEqual(await point(top), [x, y], 'the points stay in place when the hint gets longer');
    assert.deepEqual(await buttons(), buttonsBefore, 'the buttons stay in place when the hint gets longer');
    await page.mouse.move(x, y);
    await page.mouse.down();
    await page.mouse.move(x + 5, y + 30, { steps: 4 });
    await page.mouse.up();
    const [a, b] = [await point(1), await point(2)];
    await page.mouse.click((a[0] + b[0]) / 2, (a[1] + b[1]) / 2);
    assert.equal((await page.$$('#handles button')).length, before.length + 1);
    await page.keyboard.press('ArrowDown');
    await page.keyboard.press('Delete');
    assert.equal((await page.$$('#handles button')).length, before.length);
    await page.click('#undoPoint');
    assert.equal((await page.$$('#handles button')).length, before.length + 1);
    assert.equal((await reader.player()).paused, true);
    await page.click('#closeBig');
    await reader.until(() => /saved in world_config/.test(document.getElementById('toastText').textContent));
    const after = await waypoints();
    assert.equal(after.length, before.length + 1);
    assert.deepEqual(after, await written());
    assert(after[top + 1][1] < before[top][1] - 3, 'the dragged point moved down');
    assert.equal(await page.$eval('#preset', select => select.value), 'Custom');
    await runs();
    await reader.click('#undo');
    await reader.until(original => window.steerpy.editor.getCode('world_config.py') === original, 5000, original);

    // obstacles: add one, move it and turn it with the keys, remove and undo, then save
    const obstacles = () => page.$$eval('#obstacleHandles button', buttons => buttons.length);
    await page.click('#editPath');
    await reader.until(() => document.getElementById('bigView').classList.contains('editing') && !document.getElementById('bigView').hidden);
    const count = await obstacles();
    assert.equal(count, (await page.evaluate(() => window.steerpy.player.world.obstacles.length)));
    assert.equal(await page.$eval('#turnObstacle', button => button.disabled), true);
    await page.click('#addObstacle');
    assert.equal(await obstacles(), count + 1);
    await page.keyboard.press('ArrowRight');
    await page.keyboard.press('r');
    await page.keyboard.press('r');
    await page.click('#turnObstacle');
    await page.click('#removePoint');
    assert.equal(await obstacles(), count);
    await page.click('#undoPoint');
    assert.equal(await obstacles(), count + 1);
    // resize: drag the corner grip along the obstacle, which points 45° up and right, then one arrow key for the width
    assert.equal(await reader.hidden('resizeObstacle'), true);
    await page.click('#obstacleHandles button:last-child');
    assert.equal(await reader.hidden('resizeObstacle'), false);
    const grip = await page.$eval('#resizeObstacle', button => {
      const { x, y, width, height } = button.getBoundingClientRect();
      return [x + width / 2, y + height / 2];
    });
    await page.mouse.move(...grip);
    await page.mouse.down();
    await page.mouse.move(grip[0] + 30, grip[1] - 30, { steps: 4 });
    await page.mouse.up();
    await page.keyboard.press('ArrowUp');
    await page.click('#closeBig');
    await reader.until(() => /^Your obstacles are saved in world_config/.test(document.getElementById('toastText').textContent));
    await reader.until(count => window.steerpy.player.world.obstacles.length === count + 1, 5000, count);
    const added = await page.evaluate(() => window.steerpy.player.world.obstacles.at(-1));
    assert.equal(added.heading_deg, 45);
    assert(added.length > 3, `the obstacle got longer: ${added.length}`);
    assert.equal(added.width, 1.7);
    assert.match(await reader.code('world_config.py'), /^ {4}\(-?[\d.]+, -?[\d.]+, [\d.]+, 1\.7, 45\),$/m);
    assert.equal(await page.$eval('#preset', select => select.value), 'Custom');
    await reader.click('#undo');
    await reader.until(original => window.steerpy.editor.getCode('world_config.py') === original, 5000, original);

    // crosswalks: one lies across the road where the road is nearest the middle of the view; turn it,
    // remove and undo, then save. Nothing crashes into it
    const crosswalks = () => page.$$eval('#crosswalkHandles button', buttons => buttons.length);
    await page.click('#editPath');
    await reader.until(() => document.getElementById('bigView').classList.contains('editing') && !document.getElementById('bigView').hidden);
    assert.equal(await crosswalks(), 0);
    await page.click('#addCrosswalk');
    assert.equal(await crosswalks(), 1);
    assert.equal(await reader.hidden('resizeObstacle'), false);
    const across = await page.evaluate(() => {
      const view = window.steerpy.track.bigView, [x, y, length, , heading] = view.crosswalks[0];
      const { path, width } = window.steerpy.player.world;
      const near = path.reduce((best, p) => (Math.hypot(p[0] - x, p[1] - y) < Math.hypot(best[0] - x, best[1] - y) ? p : best));
      const next = path[(path.indexOf(near) + 1) % path.length];
      const road = Math.atan2(next[1] - near[1], next[0] - near[0]) * 180 / Math.PI;
      return { off: Math.hypot(near[0] - x, near[1] - y), length, width, turn: Math.abs(((heading - road) % 180 + 180) % 180) };
    });
    assert(across.off < 0.2, `on the road: ${across.off} m off`);
    assert.equal(across.length, Math.round(across.width * 10) / 10);
    assert(Math.abs(across.turn - 90) < 12, `across the road: ${across.turn}°`);
    await page.keyboard.press('r');
    await page.click('#removePoint');
    assert.equal(await crosswalks(), 0);
    await page.click('#undoPoint');
    assert.equal(await crosswalks(), 1);
    await page.click('#closeBig');
    await reader.until(() => /^Your crosswalks are saved in world_config/.test(document.getElementById('toastText').textContent));
    await reader.until(() => window.steerpy.player.world.crosswalks.length === 1, 5000);
    assert.match(await reader.code('world_config.py'), /^crosswalks = \[\n {4}\(-?[\d.]+, -?[\d.]+, [\d.]+, 4, -?\d+\),\n\]$/m);
    assert.equal((await reader.player()).world.obstacles.length, 0);
    await runs();
    await reader.click('#undo');
    await reader.until(original => window.steerpy.editor.getCode('world_config.py') === original, 5000, original);

    // a turn that the car cannot follow is reported
    await page.click('#editPath');
    await reader.until(() => document.getElementById('bigView').classList.contains('editing') && !document.getElementById('bigView').hidden);
    [x, y] = await point(1);
    await page.mouse.move(x, y);
    await page.mouse.down();
    await page.mouse.move(x - 40, y - 60, { steps: 4 });
    await page.mouse.up();
    await reader.until(() => /^Too tight/.test(document.getElementById('bigText').textContent));
    await page.keyboard.press('Escape');
    assert.equal(await reader.hidden('bigView'), true);
    assert.equal(await reader.code('world_config.py'), original, 'Escape throws the changes away');

    // the live view, and a random track
    await page.click('#enlarge');
    await reader.until(() => /^car /.test(document.getElementById('bigText').textContent));
    await page.click('#closeBig');
    await reader.click('#randomize');
    await reader.until(() => /^Random track: length/.test(document.getElementById('toastText').textContent));
    assert.equal((await waypoints()).length, 6);
    const { length } = (await reader.player()).world.obstacles;      // 10 wanted; a place without room stays empty
    assert(length >= 6 && length <= 10, `${length} obstacles`);
  },

  /** The sandbox starts without obstacles. With them, the car that drives into one stops, and the page says so. */
  async obstacles(reader) {
    const { page } = reader;
    const world = async () => (await reader.player()).world;
    await reader.without3D();
    await reader.open('');
    assert.equal(await page.$eval('#preset', select => select.value), 'Default track');
    const free = await world();
    assert.equal(free.obstacles.length, 0);

    // code that follows the middle of the road
    await page.evaluate(async () => {
      for (const file of ['planner.py', 'controller.py']) {
        window.steerpy.editor.setCode(file, await (await fetch('lessons/part-1/' + file)).text());
      }
    });
    await page.click('#run');
    await reader.until(() => window.steerpy.player.state.speed > 2);
    await reader.set('preset', 'Default + obstacles');
    await reader.until(() => window.steerpy.player.world.obstacles.length === 10);
    assert.deepEqual((await world()).path, free.path);
    assert.equal(await page.$eval('#preset', select => select.value), 'Default + obstacles');

    await reader.until(() => document.getElementById('status').textContent.startsWith('Hit an obstacle'), 15000);
    await reader.until(() => /The car hit an obstacle at [\d.]+ m\/s/.test(document.getElementById('log').textContent));
    await reader.until(() => Math.abs(window.steerpy.player.state.speed) < 0.5);
    assert.equal((await reader.player()).paused, false);

    await reader.set('preset', 'Default track');
    await reader.until(() => window.steerpy.player.world.obstacles.length === 0);
    await reader.until(() => document.getElementById('status').textContent.startsWith('Running'));

    // the choice is still there on the next visit, and so is a track of one's own
    const chosen = () => page.$eval('#preset', select => select.value);
    const key = 'steerpy.v3.world_config.py';
    const saved = () => page.evaluate(key => localStorage.getItem(key), key);
    const visitWith = async text => {
      await page.evaluate((key, text) => localStorage.setItem(key, text), key, text);
      await reader.open('');
    };
    assert.equal(await saved(), null, 'the default is not stored');
    const original = await reader.code('world_config.py');
    await reader.set('preset', 'Default + obstacles');
    await reader.until(() => window.steerpy.player.world.obstacles.length === 10);
    const withObstacles = await saved();
    await reader.open('');
    assert.equal(await chosen(), 'Default + obstacles');
    await visitWith(original.replace('-43.93', '-40'));
    assert.equal(await chosen(), 'Custom');

    // earlier versions saved their default, obstacles included: that is not a choice
    const rows = withObstacles.slice(withObstacles.indexOf('obstacles = ['));
    const old = original.replace('meters.\n', 'meters.\n# Auto-generated random world.\n').replace('obstacles = []\n', rows);
    assert.equal(createHash('md5').update(old).digest('hex'), '4d0035e0687886c5c4f87f59d89bdf69', 'the file that was published');
    await visitWith(old);
    assert.equal(await chosen(), 'Default track');
    assert.equal((await world()).obstacles.length, 0);
  },

  /** The 3D view draws, turns, and can be missing without harm. */
  async scene(reader) {
    const { page } = reader;
    await reader.open('?lesson=part-1');
    await reader.until(() => window.steerpy.view3d.scene?.landscape && window.steerpy.player.state.time > 0.5, 30000);
    const view = () => page.evaluate(() => ({ ...window.steerpy.view3d.scene.view }));
    const pixels = await page.evaluate(async () => {
      const { view3d, player } = window.steerpy;
      player.setPaused(true);
      const box = document.getElementById('stage').getBoundingClientRect();
      view3d.scene.draw(player, { left: box.left, top: box.top, width: box.width, height: box.height });
      const small = Object.assign(document.createElement('canvas'), { width: 64, height: 40 }).getContext('2d');
      small.drawImage(document.getElementById('scene'), 0, 0, 64, 40);
      return new Set([...small.getImageData(0, 0, 64, 40).data].map(value => value >> 4)).size;
    });
    assert(pixels > 6, 'the picture is not empty');

    const box = await page.$eval('#stage', stage => { const { x, y, width, height } = stage.getBoundingClientRect(); return { x: x + width / 2, y: y + height / 2 }; });
    const before = await view();
    await page.mouse.move(box.x, box.y);
    await page.mouse.down();
    await page.mouse.move(box.x + 80, box.y + 40, { steps: 3 });
    await page.mouse.up();
    await page.mouse.wheel({ deltaY: -120 });
    await reader.until(() => window.steerpy.view3d.scene.view.zoom < 1);
    const after = await view();
    assert(after.around < before.around && after.up > before.up);
    await page.click('[data-camera=side]');
    assert.equal((await view()).around, 90);

    // the strip on the ground follows the planner's line, also when only a point in its middle has moved
    const strips = await page.evaluate(() => [2, 9].map(y => {
      const { scene } = window.steerpy.view3d;
      scene._placePlannedStrip({ lines: [{ points: [[0, 0, 5], [20, y, 5], [40, 0, 5]] }] });
      const { drawRange: { count }, attributes: { position } } = scene.planned.geometry;
      return Math.round(Math.max(...Array.from({ length: count }, (_, i) => position.getY(i))));
    }));
    assert.deepEqual(strips, [2, 9]);

    // on the map, a few points far apart are bigger than a dense row
    const dots = await page.evaluate(async () => {
      const { dotSize } = await import('./web/js/topview.js');
      return [1, 12].map(gap => dotSize([[0, 0], [gap, 0], [2 * gap, 0]], 0.1));
    });
    assert(dots[0] === 2.3 && dots[1] > 5, `dots of ${dots} pixels`);

    // past the grid of heights too, the ground on the page is the ground that Python drives on
    await reader.write({ 'world_config.py': await reader.code('world_config.py') + '\ncar_init = [-100, 140, 135, 0, 0]\n' });
    await reader.click('#run');
    await reader.until(() => window.steerpy.player.state.x < -99 && window.steerpy.view3d.scene.ground?.grid === window.steerpy.player.ground?.grid, 20000);
    const apart = await page.evaluate(() => {
      const { player: { state }, view3d } = window.steerpy;
      return Math.abs(state.wheel_ground.reduce((sum, height) => sum + height / 4, 0) - view3d.scene.ground.height(state.x, state.y));
    });
    assert(apart < 0.1, `the wheels are ${apart} m from the ground in the picture`);

    // Settings can turn it off; everything else goes on
    await page.evaluate(() => window.steerpy.player.setPaused(false));
    await reader.set('show3d', false);
    assert.match(await reader.text('viewHint'), /3D view is off/);

    // a browser without WebGL
    await page.evaluateOnNewDocument(() => {
      localStorage.removeItem('steerpy.show3d');
      const real = HTMLCanvasElement.prototype.getContext;
      HTMLCanvasElement.prototype.getContext = function (type, ...rest) { return /webgl/.test(type) ? null : real.call(this, type, ...rest); };
    });
    await reader.open('?lesson=part-1');
    await reader.until(() => /3D is not available/.test(document.getElementById('viewHint').textContent));
    const original = await reader.code('controller.py');
    await reader.replace('controller.py', 'KP_SPEED = 0.', 'KP_SPEED = 0.2');
    await reader.click('#run');
    await reader.until(() => window.steerpy.player.state.speed > 1);
    await reader.click('#reset');
    await reader.until(original => window.steerpy.editor.getCode('controller.py') === original, 10000, original);
  },

  /** The editor comes from another server. Without it a plain text box has to do. */
  async plainEditor(reader) {
    const { page } = reader;
    await reader.without3D();
    const network = await page.createCDPSession();
    await network.send('Network.enable');
    await network.send('Network.setBlockedURLs', { urls: ['*codemirror*'] });
    await reader.open('?lesson=part-1');
    assert.equal(await page.$('.CodeMirror'), null);
    assert.equal(await reader.hidden('find'), true, 'no search without CodeMirror');
    await page.click('#tabs button:nth-child(2)');
    assert.match(await page.$eval('#source', source => source.value), /^# planner\.py/);
    assert.match(await reader.text('lineNumbers'), /^1\n2\n/);
    await page.focus('#source');
    await page.evaluate(() => document.getElementById('source').select());
    await page.keyboard.type('def planner(car, world_model):\nreturn nowhere');
    await reader.press('Control', 's');
    assert.match(await reader.error(), /planner\.py, line 2/);
    await reader.click('#reset');
    await reader.until(() => window.steerpy.player.state.speed > 2);
    assert.match(await page.$eval('#source', source => source.value), /^# planner\.py/);
  },

  async packages(reader) {
    await reader.without3D();
    await reader.open();
    await reader.write({
      'controller.py': 'import cvxpy as cp\nimport numpy as np\n\n\ndef controller(car, trajectory):\n'
        + '    u = cp.Variable(2)\n    cp.Problem(cp.Minimize(cp.sum_squares(u - np.array([0.5, 0.0])))).solve(solver=cp.CLARABEL)\n'
        + '    return [float(u.value[0]), float(u.value[1])]\n',
    });
    await reader.click('#run');
    await reader.until(() => window.steerpy.player.state.accel_cmd > 0.49 && window.steerpy.player.state.speed > 1, 60000);
  },
};

/** Nothing is cut off at this size, in any state. */
async function checkLayout(reader, name, width, height) {
  const { page } = reader;
  const check = async state => {
    await page.evaluate(() => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve))));
    if (process.env.SHOTS) await page.screenshot({ path: path.join(process.env.SHOTS, `${name}-${state}.png`) });
    assert.deepEqual(await reader.outside(), [], state);
  };
  await reader.without3D();
  await page.setViewport({ width, height });
  await reader.open('?lesson=part-1');
  await check('running');
  await reader.click('#editPath');
  await check('editing');
  await reader.click('#cancelEdit');
  await reader.click('#openSettings');
  await check('settings');
  await reader.click('#closeSettings');
  if (width < 600) await reader.click('[data-view=code]');
  await check('code');
  await reader.write({ 'controller.py': controller('return [0, oops]') });
  await reader.click('#run');
  await reader.error();
  await check('error');
  await reader.write({ 'controller.py': controller('while True: pass') });
  await reader.click('#run');
  await reader.until(() => !document.getElementById('stopped').hidden, 8000);
  await check('stopped');
}
for (const [name, ...size] of [['desktop', 1280, 720], ['half', 720, 800], ['phone', 390, 844], ['phone-bars', 390, 664], ['phone-small', 360, 640]]) {
  flows['layout-' + name] = reader => checkLayout(reader, name, ...size);
}

async function run(name, url) {
  const browser = await puppeteer.launch({
    executablePath: process.env.CHROME ?? '/usr/bin/google-chrome', headless: true,
    args: ['--no-sandbox', '--enable-unsafe-swiftshader'],
  });
  const started = Date.now();
  const page = await browser.newPage();
  const reader = new Reader(page, url);
  let timer;
  const limit = new Promise((_, reject) => { timer = setTimeout(() => reject(new Error(`not done after ${FLOW_LIMIT_S} s`)), FLOW_LIMIT_S * 1000); });
  try {
    page.on('pageerror', error => reader.problems.push(error.message));
    await page.setViewport({ width: 1280, height: 800 });
    await Promise.race([flows[name](reader), limit]);
    assert.deepEqual(reader.problems, [], 'errors on the page');
    console.log(`ok    ${name} (${((Date.now() - started) / 1000).toFixed(1)} s)`);
    return true;
  } catch (error) {
    console.log(`FAIL  ${name}: ${error.stack}\n  page errors: ${reader.problems}\n  log: ${(await reader.text('log').catch(() => '')).slice(-800)}`);
    if (process.env.SHOTS) await page.screenshot({ path: path.join(process.env.SHOTS, name + '.png') });
    return false;
  } finally {
    clearTimeout(timer);
    await browser.close();
  }
}

if (process.env.SHOTS) fs.mkdirSync(process.env.SHOTS, { recursive: true });
server.listen(0, '127.0.0.1', async () => {
  const waiting = process.argv.slice(2).length ? process.argv.slice(2) : Object.keys(flows);
  const url = `http://127.0.0.1:${server.address().port}/index.html`;
  let failures = 0;
  // a browser per flow, because background tabs get no frames; not too many, because slow frames look like bugs
  await Promise.all(Array.from({ length: AT_ONCE }, async () => {
    while (waiting.length) if (!await run(waiting.shift(), url)) failures++;
  }));
  server.close();
  process.exitCode = failures ? 1 : 0;
});
