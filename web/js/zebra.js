// The bars of a crosswalk, for the top view and the 3D ground alike.

export const ZEBRA_BAR_M = 0.5;    // each bar, along the walking direction
const ZEBRA_STEP_M = 1.0;          // from one bar to the next

/** Where the bars are along a crosswalk of this length, from its middle: an odd number, so one is in the middle. */
export function zebraBars(length) {
  const count = Math.max(1, 2 * Math.floor((length - ZEBRA_BAR_M) / ZEBRA_STEP_M / 2) + 1);
  return Array.from({ length: count }, (_, i) => (i - (count - 1) / 2) * ZEBRA_STEP_M);
}
