// The Track card and the random track: everything that rewrites world_config.py for the reader.
import { $, choose, clamp } from './dom.js';
import * as editor from './editor.js';
import { BigView } from './big-view.js';
import { OBSTACLES } from './default-track.js';
import { workspace } from './workspace.js';

const WORLD = 'world_config.py';
const PRESETS = {
  'S-bends': [
    [-50, -30], [-30, -45], [0, -50], [30, -45], [50, -30], [62, -20], [68, -5], [65, 10], [55, 22], [40, 18],
    [28, 5], [18, 20], [12, 38], [0, 42], [-12, 35], [-22, 20], [-32, 5], [-42, -10], [-48, -22],
  ],
  Hairpins: [
    [-45, -30], [0, -38], [45, -30], [57, -16], [45, -2], [18, -4], [4, 7], [18, 19], [45, 20], [54, 34],
    [38, 46], [0, 40], [-40, 46], [-58, 30], [-48, 8], [-60, -12],
  ],
};
const CUSTOM = 'Custom';
const WRITTEN_KEPT = 20;          // the menu's own latest world files, which Undo may bring back

const ownName = () => (workspace.lesson ? 'Lesson track' : 'Default track');
const asRow = ({ x, y, length, width, heading_deg }) => [x, y, length, width, heading_deg];

export class Track {
  constructor(player, actions) {
    this.player = player;
    this.actions = actions;
    this.tracks = {};                 // name -> { waypoints, obstacles, crosswalks, moving_obstacles, whole: start from the base, scenario }
    this.base = null;                 // the world file the menu's tracks come from: the original, or the reader's own with SCENARIOS
    this.seen = null;                 // the world file that ran when the menu last looked
    this.written = new Set();         // world files the menu wrote itself, which never become the base
    this.learning = Promise.resolve();
    this.finished = null;             // promise: what the path editor changed last is in use
    this.bigView = new BigView(player, changes => { this.finished = this._finishEditing(changes); });

    $('terrain').addEventListener('click', event => {
      const { terrain } = event.target.dataset;
      if (terrain && terrain !== player.world?.terrain) {
        this._edit({ terrain }, terrain === 'bumpy' ? 'Bumpy ground: terrain = "bumpy" is now in world_config.py.' : 'Smooth ground again.');
      }
    });
    $('preset').addEventListener('change', event => this._choosePath(event.target.value));
    $('editPath').addEventListener('click', () => this.startEditing());
    $('randomize').addEventListener('click', () => this._randomize());
  }

  /** Call when Python is ready. From then on, the menu follows the world file that runs. */
  async init() {
    const original = workspace.original.files[WORLD];
    this.originalScenarios = String((await this.player.trackOf(original))?.scenarios ?? []);
    this.seen = this.player.ranFile(WORLD);
    await this._follow(this.seen);
  }

  /**
   * The menu lists the SCENARIOS of the reader's own world file, pasted or typed, when its scenarios
   * are not the original's; else the original's tracks. A file the menu wrote keeps the base it came from.
   */
  _follow(source) {
    this.learning = this.learning.then(async () => {
      const original = workspace.original.files[WORLD];
      let base = this.base ?? original;
      if (source && !this.written.has(source)) {
        const scenarios = source === original ? null : (await this.player.trackOf(source))?.scenarios;
        base = scenarios && String(scenarios) !== this.originalScenarios ? source : original;
      }
      if (base !== this.base) await this._learn(base);
      this.update();
    }).catch(error => console.error(error));
    return this.learning;
  }

  /** Learns the track that a world file has, or each of its SCENARIOS. */
  async _learn(source) {
    const own = await this.player.trackOf(source);
    const tracks = {};
    for (const scenario of own?.scenarios ?? []) {
      const chosen = await this.player.editWorld(source, { scenario });
      const track = chosen && await this.player.trackOf(chosen);
      if (track) tracks[scenario] = { ...track, whole: true, scenario };
    }
    if (own && !own.scenarios) {
      tracks[ownName()] = { ...own, whole: true };
      if (!workspace.lesson) tracks['Default + obstacles'] = { ...own, obstacles: OBSTACLES, whole: true };
    }
    for (const [name, waypoints] of Object.entries(PRESETS)) tracks[name] = { waypoints, obstacles: [], crosswalks: [], moving_obstacles: [] };
    this.tracks = tracks;
    this.base = source;
  }

  /** Show the track in use. */
  update() {
    const { world, started, problem } = this.player;
    const usable = started && problem !== 'timeout' && this.actions.ready;
    const ran = this.player.ranFile(WORLD);
    if (this.base && ran && ran !== this.seen) {
      this.seen = ran;
      this._follow(ran);
    }
    choose($('terrain'), button => button.dataset.terrain === (world?.terrain ?? 'smooth'));
    for (const control of [...$('terrain').children, $('preset'), $('editPath'), $('randomize')]) control.disabled = !usable;

    const text = ({ waypoints, obstacles, crosswalks, moving_obstacles: movers }) => JSON.stringify([waypoints, obstacles, crosswalks ?? [], movers ?? []]);
    const names = Object.keys(this.tracks);
    let name = ownName();        // until the tracks are known
    if (world && names.length) {
      const now = text({ ...world, obstacles: world.obstacles.map(asRow), crosswalks: world.crosswalks.map(asRow) });
      name = names.find(each => text(this.tracks[each]) === now) ?? CUSTOM;
    }
    const options = names.includes(name) ? names : [...names, name];
    const select = $('preset');
    if ([...select.options].map(option => option.value).join() !== options.join()) {
      select.replaceChildren(...options.map(each => new Option(each, each)));
    }
    select.value = name;
  }

  async _choosePath(name) {
    const { waypoints, obstacles, crosswalks, moving_obstacles, whole, scenario } = this.tracks[name];
    if (scenario) {
      // from the base, which has all of the scenario: only SCENARIO and the ground change
      const { terrain } = this.player.world;
      await this._edit({ terrain, scenario }, `${name}: SCENARIO = "${name}" is now in world_config.py.`, this.base);
    } else if (whole) {
      // from the base, so that the car's start and the road width come back too
      const { terrain } = this.player.world;
      await this._edit({ terrain, obstacles, crosswalks }, `${name}: now in world_config.py.`, this.base);
    } else {
      await this._edit({ waypoints, obstacles, crosswalks, moving_obstacles }, `${name}: the new waypoints are in world_config.py.`);
    }
  }

  async startEditing() {
    const { player } = this;
    await this.actions.applying;       // after a quick Undo the old path would show
    if (this.bigView.editing) return;
    this.wasRunning = !player.paused;
    if (this.wasRunning) player.setPaused(true);
    this.actions.showView('drive');
    const { waypoints, obstacles, crosswalks, moving_obstacles } = player.world;
    this.bigView.show(waypoints, obstacles.map(asRow), moving_obstacles, crosswalks.map(asRow));
  }

  /** changes: { waypoints, obstacles, crosswalks, moving_obstacles }, those that the reader changed, or null */
  async _finishEditing(changes) {
    if (changes) {
      const parts = [changes.waypoints && 'path', changes.obstacles && 'obstacles', changes.crosswalks && 'crosswalks',
        changes.moving_obstacles && 'moving obstacles'].filter(Boolean);
      const what = parts.length > 1 ? `${parts.slice(0, -1).join(', ')} and ${parts.at(-1)}` : parts[0];
      const are = parts.length > 1 || !changes.waypoints ? 'are' : 'is';
      await this._edit(changes, `Your ${what} ${are} saved in world_config.py.`);
    }
    if (this.wasRunning && this.player.paused && !this.player.problem) this.player.setPaused(false);
  }

  async _randomize() {
    const inputs = [...$('randomTrack').querySelectorAll('input')];
    for (const input of inputs) input.value = clamp(Number(input.value) || 0, Number(input.min), Number(input.max));
    // randObsSizeMin -> obsSizeMin
    const settings = Object.fromEntries(inputs.map(({ id, value }) => [id[4].toLowerCase() + id.slice(5), Number(value)]));
    const reply = await this.player.randomWorld(settings);
    if (reply) await this._use(reply.source, `Random track: ${reply.summary}.`);
  }

  /** changes: see Player.editWorld(). */
  async _edit(changes, message, source = editor.getCode(WORLD)) {
    const edited = await this.player.editWorld(source, changes);
    if (edited === null) this.update();
    else await this._use(edited, message);
  }

  /** The track is saved at once, so that the same one is there on the next visit. */
  _use(source, message) {
    this.written.add(source);
    if (this.written.size > WRITTEN_KEPT) this.written.delete(this.written.values().next().value);
    return this.actions.change(WORLD, source, message, { takeOver: false, keep: WORLD });
  }
}
