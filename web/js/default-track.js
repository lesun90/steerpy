// The sandbox's own track, with and without obstacles.

/** [x, y, length, width, heading in degrees] */
export const OBSTACLES = [
  [51.82, 4.47, 2.15, 1.25, 132.7], [-42.72, -6.33, 2.16, 1.22, -136.2], [20.16, 32.49, 1.97, 1.29, -146.9],
  [48.18, 8, 2.04, 1.22, 75.8], [50.76, -3.51, 2.1, 1.02, 94], [49.73, 17.16, 1.83, 1.18, 100.2],
  [32.83, 32.33, 2.02, 1.14, 148.1], [-18.47, -34.19, 1.94, 1.28, -1.5], [-36.63, 6.3, 1.83, 1.26, -108.5],
  [-13.26, 22.41, 1.83, 1.07, -177.6],
];

/**
 * Is this saved world file the default of earlier versions, which had the obstacles?
 * Those versions saved every file, so a reader who never changed the track has it too.
 * original: today's default file.
 */
export function isOldDefault(saved, original) {
  const rows = OBSTACLES.map(row => `    (${row.join(', ')}),\n`).join('');
  const old = original
    .replace('# World units are meters.\n', '$&# Auto-generated random world.\n')
    .replace('obstacles = []', `obstacles = [\n${rows}]`);
  return saved.trim() === old.trim();
}
