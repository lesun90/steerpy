export const $ = id => document.getElementById(id);
export const clamp = (value, low, high) => Math.max(low, Math.min(high, value));

/** Mark one button of a group as chosen. */
export function choose(group, chosen) {
  for (const button of group.querySelectorAll('button')) button.setAttribute('aria-pressed', chosen(button));
}

/** Match a canvas to its size on the page. Returns {ctx, width, height} in CSS pixels, or null when hidden. */
export function fitCanvas(canvas) {
  const { clientWidth: width, clientHeight: height } = canvas;
  if (!width || !height) return null;
  const ratio = devicePixelRatio || 1;
  const pixels = [Math.round(width * ratio), Math.round(height * ratio)];
  if (canvas.width !== pixels[0] || canvas.height !== pixels[1]) [canvas.width, canvas.height] = pixels;
  const ctx = canvas.getContext('2d');
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, width, height);
  return { ctx, width, height };
}
