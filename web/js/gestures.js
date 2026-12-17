// Drag, pinch, scroll and tap on an element, for the mouse and for touch.
const TAP_PX = 5;

/**
 * on.move(dx, dy): dragged with one pointer, pixels. on.zoom(factor, x, y): above 1 is closer.
 * on.tap(event): pressed and released in place. Presses on buttons and cards inside are left alone.
 */
export function onDrag(element, on) {
  const pointers = new Map();
  let travelled = 0;
  const isInner = target => {
    const inner = target.closest('button, a, .card, #toast');
    return Boolean(inner) && element.contains(inner);
  };
  const spread = () => {
    const [a, b] = [...pointers.values()];
    return { size: Math.hypot(a.x - b.x, a.y - b.y), x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 };
  };

  element.addEventListener('pointerdown', event => {
    if (event.button || isInner(event.target)) return;
    if (!pointers.size) travelled = 0;
    pointers.set(event.pointerId, { x: event.clientX, y: event.clientY });
    element.setPointerCapture(event.pointerId);
  });
  element.addEventListener('pointermove', event => {
    const last = pointers.get(event.pointerId);
    if (!last) return;
    const next = { x: event.clientX, y: event.clientY };
    if (pointers.size === 2) {
      const before = spread();
      pointers.set(event.pointerId, next);
      const after = spread();
      travelled = Infinity;
      if (before.size > 10) on.zoom(after.size / before.size, after.x, after.y);
      return;
    }
    pointers.set(event.pointerId, next);
    travelled += Math.hypot(next.x - last.x, next.y - last.y);
    if (travelled > TAP_PX) on.move(next.x - last.x, next.y - last.y);
  });
  element.addEventListener('pointerup', event => {
    if (pointers.delete(event.pointerId) && travelled <= TAP_PX) on.tap?.(event);
  });
  element.addEventListener('pointercancel', event => pointers.delete(event.pointerId));
  element.addEventListener('wheel', event => {
    if (event.target.closest('.card') && isInner(event.target)) return;
    event.preventDefault();
    on.zoom(Math.exp(-clamped(event.deltaY) * 0.0012), event.clientX, event.clientY);
  }, { passive: false });
}

const clamped = delta => Math.max(-120, Math.min(120, delta));
