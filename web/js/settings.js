// The World Settings drawer.
import { $, clamp } from './dom.js';
import { layers } from './render.js';

// input id -> [name in Python, digits shown]
const LIMITS = {
  vehLength: ['length', 1],
  vehWidth: ['width', 2],
  vehWheelbase: ['wheelbase', 2],
  cfgMinSpeed: ['min_speed', 1],
  cfgMaxSpeed: ['max_speed', 1],
  cfgMinAccel: ['min_accel', 1],
  cfgMaxAccel: ['max_accel', 1],
  cfgMinSteerAng: ['min_steering_angle_deg', 0],
  cfgMaxSteerAng: ['max_steering_angle_deg', 0],
  cfgMinSteerSpd: ['min_steering_speed_deg_s', 0],
  cfgMaxSteerSpd: ['max_steering_speed_deg_s', 0],
};
const SETTINGS = {
  friction: ['friction', 2],
  accel: ['accel_force', 1],
  lidarRange: ['lidar_range', 0],
  lidarBeams: ['lidar_beams', 0],
};

function show(id, value, digits) {
  $(id).value = $(id + 'Val').textContent = value.toFixed(digits);
}

/** Call apply(number) when the reader finishes editing an input; show() what is in use after. */
function onNumber(id, digits, read, apply) {
  const input = $(id);
  input.addEventListener('change', async () => {
    const value = input.value === '' ? NaN : Number(input.value);
    if (Number.isFinite(value)) await apply(Number(clamp(value, Number(input.min), Number(input.max)).toFixed(digits)));
    show(id, read(), digits);
  });
  input.addEventListener('keydown', event => { if (event.key === 'Enter') input.blur(); });
}

function onToggle(id, apply) {
  $(id).addEventListener('click', () => {
    const on = $(id).classList.toggle('active');
    $(id).textContent = on ? 'On' : 'Off';
    apply(on);
  });
}

export function initSettings(player) {
  const drawer = $('drawer');
  const setOpen = open => {
    drawer.classList.toggle('open', open);
    $('btnGear').setAttribute('aria-expanded', open);
  };
  setOpen(false);
  $('btnGear').addEventListener('click', () => setOpen(!drawer.classList.contains('open')));
  $('btnDrawerClose').addEventListener('click', () => setOpen(false));

  onNumber('timeScale', 1, () => player.timeScale, value => { player.timeScale = value; });
  for (const [id, [name, digits]] of Object.entries(SETTINGS)) {
    onNumber(id, digits, () => player.settings[name], value => player.set({ [name]: value }));
  }
  for (const [id, [name, digits]] of Object.entries(LIMITS)) {
    onNumber(id, digits, () => player.limits[name], value => player.set({ limits: { [name]: value } }));
  }

  onToggle('chipGrid', on => { layers.grid = on; });
  onToggle('chipTrail', on => { layers.trail = on; });
  onToggle('chipDebugDraw', on => { layers.lines = on; });
  onToggle('chipSensors', on => player.setLidar(on));
}

/** Show the values in use. Python may have corrected them, or car_config.py changed them. */
export function showSettings({ settings, limits, timeScale }) {
  const update = (id, value, digits) => { if (document.activeElement !== $(id)) show(id, value, digits); };
  update('timeScale', timeScale, 1);
  for (const [id, [name, digits]] of Object.entries(SETTINGS)) update(id, settings[name], digits);
  if (!limits) return;
  for (const [id, [name, digits]] of Object.entries(LIMITS)) update(id, limits[name], digits);
}

/** The limits as the text of a car_config.py file. */
export function carConfigSource(limits) {
  const row = name => `    "${name}": ${Number(limits[name].toFixed(4))},`;
  const names = ['width', 'length', 'wheelbase', ...Object.values(LIMITS).map(([name]) => name).slice(3)];
  return `# car_config.py
# Shared vehicle/model limits. Units:
#   length/width/wheelbase: meters
#   speed: m/s
#   accel: m/s^2
#   steering angle: degrees
#   steering speed: deg/s

car_config = {
${names.map(row).join('\n')}
}
`;
}
