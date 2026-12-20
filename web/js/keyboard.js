// Keyboard shortcuts and driving with the arrow keys.
import { $ } from './dom.js';

const held = { ArrowUp: 0, ArrowDown: 0, ArrowLeft: 0, ArrowRight: 0 };
const LOOK = { ArrowUp: [0, 24], ArrowDown: [0, -24], ArrowLeft: [24, 0], ArrowRight: [-24, 0] };   // pixels of dragging

const isTyping = () => document.activeElement?.matches('textarea, input, select, [contenteditable]') ?? false;
// a button reached with the keyboard needs Space for itself; after a mouse click Space still pauses
let usedPointer = true;
const needsSpace = () => !usedPointer && document.activeElement.matches('button, summary, a');

export function initKeyboard(player, actions, view3d, bigView) {
  const drive = (code, down) => {
    if (!player.manual || !(code in held)) return false;
    held[code] = Number(down);
    player.manual = [held.ArrowUp - held.ArrowDown, held.ArrowRight - held.ArrowLeft];
    return true;
  };
  const zoom = factor => (bigView.open ? bigView.zoom(factor) : view3d.zoom(factor));

  document.addEventListener('pointerdown', () => { usedPointer = true; }, true);
  document.addEventListener('keydown', event => {
    if (event.key === 'Tab') usedPointer = false;
    const { key, code, altKey, repeat } = event;
    const control = event.ctrlKey || event.metaKey;

    if (control && !altKey && key.toLowerCase() === 's') {
      event.preventDefault();
      if (!repeat) actions.saveAndRun();
      return;
    }
    // Ctrl+Enter, alone or with the Shift and Alt that earlier versions asked for
    if (control && key === 'Enter') {
      event.preventDefault();
      event.stopPropagation();
      if (!repeat) actions.run();
      return;
    }
    if (isTyping() || control || altKey || $('settings').open) return;

    if (code === 'Space' && !needsSpace()) {
      document.activeElement.blur();      // else releasing the key would press the button
      if (!repeat) actions.togglePause();
    }
    else if (key === '+' || key === '=') zoom(1.15);
    else if (key === '-' || key === '_') zoom(1 / 1.15);
    else if (document.activeElement?.closest('[role=tab], #handles, #obstacleHandles, #crosswalkHandles, #moverHandles, #resizeObstacle')) return;
    else if (drive(code, true)) { /* done */ }
    else if (document.activeElement === $('stage') && code in LOOK) view3d.look(...LOOK[code]);
    else return;
    event.preventDefault();
  }, true);      // before the editor, which has its own Ctrl+Enter

  document.addEventListener('keyup', event => drive(event.code, false));
  window.addEventListener('blur', () => Object.keys(held).forEach(code => drive(code, false)));
}
