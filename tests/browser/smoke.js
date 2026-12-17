// Opens the real page in Chrome and uses it as a reader would.
//   cd tests/browser && npm install && npm test [flow ...]
// Set CHROME to the browser if it is not at /usr/bin/google-chrome.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const http = require('node:http');
const path = require('node:path');
const puppeteer = require('puppeteer-core');

const ROOT = path.resolve(__dirname, '../..');
const TYPES = { '.html': 'text/html', '.js': 'text/javascript', '.mjs': 'text/javascript', '.css': 'text/css', '.wasm': 'application/wasm' };
const fixture = name => fs.readFileSync(path.join(ROOT, 'tests/fixtures/part1', name), 'utf8');
const LAPS = { 'world_config.py': fixture('world_config.py'), 'planner.py': fixture('planner.py'), 'controller.py': fixture('controller.py') };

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
    await this.until(() => document.getElementById('loadOverlay').style.display === 'none' && window.steerpy.player.state, 60000);
  }
  until(condition, timeout = 10000, ...args) { return this.page.waitForFunction(condition, { timeout, polling: 50 }, ...args); }
  click(id) { return this.page.evaluate(id => document.getElementById(id).click(), id); }
  text(id) { return this.page.evaluate(id => document.getElementById(id).textContent, id); }
  write(files) { return this.page.evaluate(files => { for (const [n, t] of Object.entries(files)) window.steerpy.editor.setCode(n, t); }, files); }
  /** Leave every field by clicking on the world, so that keys reach the page. */
  leaveFields() { return this.page.evaluate(() => document.activeElement.blur()); }
  player() {
    return this.page.evaluate(() => {
      const { state, paused, started, limits, settings, model, manual, speed, world } = window.steerpy.player;
      return { ...state, paused, started, limits, settings, model, manual, rate: speed, world };
    });
  }
  async set(id, value) {
    await this.page.evaluate((id, value) => {
      const input = document.getElementById(id);
      input.value = value;
      input.dispatchEvent(new Event('change'));
    }, id, value);
  }
  async error(id) {
    await this.until(id => document.getElementById(id).style.display === 'block', 10000, id);
    return this.text(id);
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
}

const controller = body => `def controller(car, trajectory):\n    ${body}\n`;
const flows = {
  async drive(reader) {
    await reader.open();
    await reader.write(LAPS);
    await reader.click('btnRestartScenario');
    await reader.until(() => window.steerpy.player.state.time > 8, 25000);
    const { speed, off_path, rate } = await reader.player();
    assert(Math.abs(speed - 5) < 0.5, `speed ${speed}`);
    assert(off_path < 2, `off path by ${off_path}`);
    assert(rate > 0.9, `ran at ${rate} of real time`);

    await reader.click('btnPause');
    await reader.click('btnRestartScenario');
    await reader.until(() => window.steerpy.player.state.frame === 0);
    const first = await reader.steps(90);
    await reader.click('btnRestartScenario');
    await reader.until(() => window.steerpy.player.state.frame === 0);
    assert.deepEqual(await reader.steps(90), first, 'a restart repeats the run exactly');
  },

  async endless(reader) {
    await reader.open();
    const recover = async () => {
      await reader.write({ 'controller.py': controller('return [0.2, 0]') });
      await reader.click('btnRunController');
      await reader.until(() => window.steerpy.player.state?.speed > 0.1 && !window.steerpy.player.paused, 30000);
    };
    for (const body of ['while True: pass', 'while True: print("again")']) {
      await reader.write({ 'controller.py': controller(body) });
      await reader.click('btnRunController');
      // the page must keep drawing while the code hangs
      const frames = await reader.page.evaluate(async () => {
        let count = 0;
        const end = performance.now() + 1000;
        while (performance.now() < end) { await new Promise(requestAnimationFrame); count++; }
        return count;
      });
      assert(frames > 20, `only ${frames} frames in the second of the hang`);
      const error = await reader.page.waitForFunction(() => [...document.querySelectorAll('.error-bar')]
        .find(bar => bar.style.display === 'block')?.textContent, { timeout: 8000 });
      assert.match(await error.jsonValue(), /2 seconds/);
      await recover();
    }
    const lines = await reader.page.evaluate(() => document.getElementById('console').children.length);
    assert(lines <= 500, `${lines} console lines`);

    // an endless file that was saved must not lock the reader out
    await reader.write({ 'controller.py': 'while True: pass\n' });
    await reader.page.evaluate(() => document.dispatchEvent(new KeyboardEvent('keydown', { key: 's', ctrlKey: true })));
    await reader.page.goto(reader.url);
    await reader.until(() => /2 seconds/.test(document.getElementById('errBar').textContent), 60000);
    await recover();
  },

  async errors(reader) {
    await reader.open();
    const cases = [
      ['controller.py', 'btnRunController', 'controllerErrBar', 'def controller(car, trajectory):\n    x = 1\n    return [x, oops]\n', /line 3.*oops/],
      ['planner.py', 'btnRunPlanner', 'plannerErrBar', 'def planner(car)\n    pass\n', /line 1/],
      ['world_config.py', 'btnApplyWorld', 'worldErrorBar', 'waypoints = 5\n', /line 1.*waypoints/],
      ['car_models.py', 'btnRunModel', 'modelErrBar', 'x = 1\n', /step\(state, dt\)/],
      ['car_config.py', 'btnApplyCfg', 'cfgErrBar', 'car_config = 1\n', /car_config/],
    ];
    for (const [name, run, bar, code, message] of cases) {
      const before = await reader.page.evaluate(name => window.steerpy.editor.getCode(name), name);
      await reader.write({ [name]: code });
      await reader.click(run);
      const text = await reader.error(bar);
      assert.match(text, message, name);
      assert(await reader.page.$eval(`#${bar}`, bar => !bar.parentElement.hidden), `${name} is open`);
      assert.equal((await reader.player()).paused, true, `${name} pauses`);
      if (/line/.test(text)) assert.equal((await reader.page.$$('.error-line')).length, 1, `${name} line is marked`);
      await reader.write({ [name]: before });
      await reader.click(run);
      await reader.until(bar => document.getElementById(bar).style.display === 'none' && !window.steerpy.player.paused, 10000, bar);
    }
  },

  async controls(reader) {
    const { page } = reader;
    const { keyboard } = page;
    await reader.open();
    await reader.leaveFields();
    await keyboard.press('Space');
    assert.equal((await reader.player()).paused, true);
    const { frame } = await reader.player();
    await reader.click('btnStepFloat');
    await reader.until(frame => window.steerpy.player.state.frame === frame + 1, 5000, frame);

    // manual driving
    await reader.click('btnRestartScenario');
    await reader.click('btnControlMode');
    await keyboard.press('Space');
    await keyboard.down('ArrowUp');
    await keyboard.down('ArrowRight');
    await reader.until(() => window.steerpy.player.state.speed > 1 && window.steerpy.player.state.steer_angle_deg > 5);
    await keyboard.up('ArrowUp');
    await keyboard.up('ArrowRight');

    // Ctrl+Enter in a code tab gives control back to the code
    await page.focus('#paneUpdate textarea:not(#editor)');
    await keyboard.down('Control'); await keyboard.press('Enter'); await keyboard.up('Control');
    await reader.until(() => window.steerpy.player.manual === null);

    // typing in the editor must not pause or zoom
    await page.keyboard.type('# - +');
    assert.equal((await reader.player()).paused, false);

    // Ctrl+S keeps the code across a reload, under the old keys
    await keyboard.down('Control'); await keyboard.press('s'); await keyboard.up('Control');
    await reader.until(() => /Saved/.test(document.getElementById('console').textContent));
    const saved = await page.evaluate(() => localStorage.getItem('steerpy.v3.simulate_one_step.py'));
    assert(saved.includes('# - +'));
    await reader.open();
    assert.equal(await page.evaluate(() => window.steerpy.editor.getCode('simulate_one_step.py')), saved);

    // settings
    await reader.set('friction', 0.4);
    await reader.set('cfgMaxSpeed', 7);
    await reader.set('vehLength', 99);
    await reader.until(() => window.steerpy.player.limits.max_speed === 7 && window.steerpy.player.limits.length === 8);
    assert.equal((await reader.player()).settings.friction, 0.4);
    await reader.click('btnResetCfg');
    await reader.until(() => /"max_speed": 7,/.test(window.steerpy.editor.getCode('car_config.py')));

    await reader.click('chipSensors');
    await reader.until(() => /\dm$/.test(document.getElementById('sR').textContent));

    for (const model of ['bicycle', 'ackermann', 'drift', 'custom', 'kinematic']) {
      await page.evaluate(model => [...document.querySelectorAll('#modelChipsRow .chip')].find(c => c.textContent === model).click(), model);
      await reader.until(model => document.getElementById('hudModel').textContent === model, 5000, model);
    }

    await page.evaluate(() => document.querySelector('[data-worldtab=random]').click());
    await reader.click('btnGenerateRandomWorld');
    await reader.until(() => /Random world: length/.test(document.getElementById('console').textContent));
    assert.equal((await reader.player()).world.waypoints.length, 6);

    // view
    await reader.leaveFields();
    await keyboard.type('+');
    assert.equal(await page.evaluate(() => window.steerpy.view.zoom.toFixed(1)), '1.1');
    const box = await page.$eval('#sim', canvas => { const { x, y, width, height } = canvas.getBoundingClientRect(); return { x: x + width / 2, y: y + height / 2 }; });
    await page.mouse.move(box.x, box.y); await page.mouse.down(); await page.mouse.move(box.x + 60, box.y + 20); await page.mouse.up();
    assert.deepEqual(await page.evaluate(() => [window.steerpy.view.panX, window.steerpy.view.panY]), [60, 20]);

    // files
    const file = path.join(fs.mkdtempSync(path.join(require('node:os').tmpdir(), 'steerpy-')), 'mine.py');
    fs.writeFileSync(file, controller('return [0.3, 0]'));
    await page.evaluate(() => document.querySelector('[data-pane=paneController]').click());
    const [chooser] = await Promise.all([page.waitForFileChooser(), page.click('#btnImportController')]);
    await chooser.accept([file]);
    await reader.until(() => /return \[0\.3, 0\]/.test(localStorage.getItem('steerpy.v3.controller.py')));
    fs.rmSync(path.dirname(file), { recursive: true });
    await reader.click('btnExportController');
    await reader.until(() => /Exported controller_\d{8}_\d{6}\.py/.test(document.getElementById('console').textContent));
  },

  async lessons(reader) {
    const { page } = reader;
    const lessonState = () => reader.text('lessonState');
    const keys = () => page.evaluate(() => Object.keys(localStorage).sort());
    const atTwoSeconds = async () => {
      await reader.until(() => window.steerpy.player.history.length > 120, 20000);
      return page.evaluate(() => window.steerpy.player.history[119]);
    };

    // the sandbox has the reader's own code
    await reader.open();
    await reader.write({ 'controller.py': controller('return [0.9, 0]  # mine') });
    await page.evaluate(() => document.dispatchEvent(new KeyboardEvent('keydown', { key: 's', ctrlKey: true })));
    await reader.until(() => localStorage.getItem('steerpy.v3.controller.py')?.includes('# mine'));
    const sandboxKeys = await keys();

    await reader.open('?lesson=part-1');
    assert.match(await reader.text('lessonTitle'), /^Part 1/);
    assert.match(await page.$eval('#lessonPost', link => link.href), /\/part-1-pid/);
    assert.equal(await lessonState(), 'Same as the post');
    const first = await atTwoSeconds();

    // change one constant, see it work, and find it again after a reload
    await page.evaluate(() => {
      const { editor } = window.steerpy;
      editor.setCode('controller.py', editor.getCode('controller.py').replace('KP_SPEED = 0.30', 'KP_SPEED = 0.02'));
    });
    assert.equal(await lessonState(), 'Changed by you');
    await reader.set('friction', 0.5);
    await reader.click('btnRunController');
    await reader.until(() => /applied/.test(document.getElementById('console').textContent));
    assert.deepEqual(await keys(), ['steerpy.lesson.part-1.controller.py', ...sandboxKeys], 'only the changed file is saved');
    await reader.open('?lesson=part-1');
    assert.equal(await lessonState(), 'Changed by you');
    assert.notDeepEqual(await atTwoSeconds(), first);

    await reader.click('btnLessonReset');
    await reader.until(() => /Back to the code from the post/.test(document.getElementById('console').textContent));
    assert.equal(await lessonState(), 'Same as the post');
    assert.deepEqual(await keys(), sandboxKeys);
    assert.equal((await reader.player()).settings.friction, 0.16);
    assert.equal(await reader.text('frictionVal'), '0.16');
    assert.deepEqual(await atTwoSeconds(), first, 'the lesson repeats exactly');

    // reset also recovers from an endless loop
    await reader.write({ 'controller.py': controller('while True: pass') });
    await reader.click('btnRunController');
    await reader.until(() => !window.steerpy.player.started, 8000);
    await reader.click('btnLessonReset');
    await reader.until(() => window.steerpy.player.started && window.steerpy.player.state.speed > 1, 30000);

    for (const id of ['part-0', 'part-2']) {
      await reader.open(`?lesson=${id}`);
      await reader.until(() => window.steerpy.player.state.speed > 3, 20000);
      assert.equal(await lessonState(), 'Same as the post');
    }

    // an unknown lesson opens the sandbox and says so
    for (const id of ['part-99', '../src']) {
      await reader.open(`?lesson=${id}`);
      assert((await reader.text('lessonTitle')).includes(`no lesson named “${id}”`));
      assert((await page.evaluate(() => window.steerpy.editor.getCode('controller.py'))).includes('# mine'));
    }
  },

  async packages(reader) {
    await reader.open();
    await reader.write({
      'controller.py': 'import cvxpy as cp\nimport numpy as np\n\n\ndef controller(car, trajectory):\n'
        + '    u = cp.Variable(2)\n    cp.Problem(cp.Minimize(cp.sum_squares(u - np.array([0.5, 0.0])))).solve(solver=cp.CLARABEL)\n'
        + '    return [float(u.value[0]), float(u.value[1])]\n',
    });
    await reader.click('btnRunController');
    await reader.until(() => window.steerpy.player.state.accel_cmd > 0.49 && window.steerpy.player.state.speed > 1, 60000);
  },
};

async function run(name, url) {
  const browser = await puppeteer.launch({
    executablePath: process.env.CHROME ?? '/usr/bin/google-chrome', headless: true, args: ['--no-sandbox'],
  });
  const started = Date.now();
  const page = await browser.newPage();
  const reader = new Reader(page, url);
  try {
    page.on('pageerror', error => reader.problems.push(error.message));
    await page.setViewport({ width: 1280, height: 800 });
    await flows[name](reader);
    assert.deepEqual(reader.problems, [], 'errors on the page');
    console.log(`ok    ${name} (${((Date.now() - started) / 1000).toFixed(1)} s)`);
    return true;
  } catch (error) {
    console.log(`FAIL  ${name}: ${error.stack}\n  page errors: ${reader.problems}\n  console: ${(await reader.text('console').catch(() => '')).slice(-800)}`);
    if (process.env.SHOTS) await page.screenshot({ path: path.join(process.env.SHOTS, name + '.png') });
    return false;
  } finally {
    await browser.close();
  }
}

server.listen(0, '127.0.0.1', async () => {
  const names = process.argv.slice(2).length ? process.argv.slice(2) : Object.keys(flows);
  const url = `http://127.0.0.1:${server.address().port}/index.html`;
  const results = await Promise.all(names.map(name => run(name, url)));
  server.close();
  process.exitCode = results.every(Boolean) ? 0 : 1;
});
