// What Run, Restart, Reset and the other code actions do.
import { $ } from './dom.js';
import { log } from './console.js';
import * as editor from './editor.js';
import { exportFile, importFile } from './transfer.js';
import { hideStopped, hideToast, toast } from './status.js';
import { changedFiles, chooseModel, currentFiles, restore, save, saveFile, snapshot, workspace } from './workspace.js';
import * as storage from './storage.js';

export class Actions {
  constructor(player, showView) {
    this.player = player;
    this.showView = showView;      // 'drive' or 'code', for phones
    this.ready = false;            // Python runs the reader's code
    this.applying = null;          // promise of the latest run()
  }

  /**
   * Run the code in the editor. Returns true when it worked.
   * keep: a file to save as well. In a lesson, everything is always saved.
   */
  run(options) {
    this.applying = this._run(options);
    return this.applying;
  }

  async _run({ restart = false, takeOver = true, keep } = {}) {
    if (!this.ready) return false;
    const { player } = this;
    editor.clearError();
    hideStopped();
    hideToast();
    if (workspace.lesson) save();
    else if (keep) saveFile(keep);
    if (!await player.run(currentFiles(), workspace.model, { restart })) return false;
    if (takeOver) {
      // Run means "let my code drive now"
      if (player.manual) this.setManual(false);
      if (player.paused) player.setPaused(false);
      this.showView('drive');
    }
    return true;
  }

  restart() { return this.run({ restart: true, takeOver: Boolean(this.player.problem) }); }

  saveAndRun() {
    save();
    return this.run();
  }

  togglePause() {
    const { player } = this;
    if (!this.ready) return;
    // after an error or a stop there is nothing to resume: start again with the code as it is now
    if (player.problem) this.run();
    else player.setPaused(!player.paused);
  }

  setManual(on) {
    this.player.manual = on ? [0, 0] : null;
    this.player.on.change();
  }

  /** Everything back to the original: code, path, terrain and settings. */
  async reset() {
    const before = snapshot();
    if (this.player.manual) this.setManual(false);
    await this._startFrom(workspace.original);
    toast(workspace.lesson ? 'Code, path and settings from the post are back.' : 'All files are back to the original.', () => this._startFrom(before));
  }

  async _startFrom(code) {
    restore(code);
    if (workspace.lesson) storage.clear(workspace.lesson.id);
    if (workspace.lesson && code !== workspace.original) save();
    editor.clearError();
    hideStopped();
    return this.player.startFresh(currentFiles(), workspace.model);
  }

  /** Put back one file. */
  async resetFile(name = editor.activeFile()) {
    const { files, models } = workspace.original;
    await this.change(name, files[name] ?? models[workspace.model], `${name} is back to the original.`);
  }

  /** Replace a file, run it, and offer to undo. Returns true when it worked. */
  async change(name, text, message, options = { takeOver: false }) {
    const before = snapshot();
    editor.setCode(name, text);
    const worked = await this.run(options);
    if (worked) toast(message, () => this._undo(before, options));
    return worked;
  }

  _undo(before, options) {
    restore(before);
    return this.run(options);
  }

  /** suggestion: {file, name, value, effect} from a lesson: change one constant and start over. */
  async try({ file, name, value, effect }) {
    const line = new RegExp(`^([ \\t]*${name}[ \\t]*=[ \\t]*)[^#\\n]*?([ \\t]*(?:#.*)?)$`, 'm');
    const source = editor.getCode(file);
    const found = line.exec(source);
    if (!found) {
      toast(`${file} has no line that sets ${name}.`);
      return;
    }
    const text = source.slice(0, found.index) + found[1] + value + found[2] + source.slice(found.index + found[0].length);
    editor.goToLine(file, source.slice(0, found.index).split('\n').length);
    await this.change(file, text, `${name} = ${value}: ${effect}.`, { restart: true });
  }

  selectModel(name) {
    if (!this.ready) return undefined;
    chooseModel(name);
    this.codeChanged();
    return this.run({ takeOver: false });
  }

  importFile() {
    const name = editor.activeFile();
    importFile(async (text, fileName) => {
      await this.change(name, text, `${fileName} is now in ${name}.`);
      save();
    });
  }

  exportFile() {
    const name = editor.activeFile();
    toast('Saved as ' + exportFile(name, editor.getCode(name)));
  }

  /** Show what differs from the original. */
  codeChanged() {
    if (!workspace.original) return;
    const names = changedFiles();
    const otherModel = workspace.model !== workspace.original.model;
    editor.markEdited(names);
    $('edited').hidden = !workspace.lesson || !(names.length || otherModel);
    $('reset').disabled = !this.ready || !(names.length || otherModel || this.player.customized || this.player.manual);
  }

  reportError(error) {
    editor.showError(error);
    this.showView('code');
    log('err', `${error.file ?? 'Error'}${error.line ? ', line ' + error.line : ''}: ${error.message}`);
  }
}
