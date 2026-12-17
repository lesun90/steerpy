// The Settings panel.
import { $, clamp } from './dom.js';
import { CAR_MODELS } from './reader-files.js';
import { toast } from './status.js';
import { workspace } from './workspace.js';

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

/** Call apply(number) when the reader finishes editing an input, then show what is in use. */
function onNumber(id, digits, read, apply) {
  const input = $(id);
  input.addEventListener('change', async () => {
    const value = input.value === '' ? NaN : Number(input.value);
    if (Number.isFinite(value)) await apply(Number(clamp(value, Number(input.min), Number(input.max)).toFixed(digits)));
    input.value = read().toFixed(digits);
  });
  input.addEventListener('keydown', event => { if (event.key === 'Enter') input.blur(); });
}

export function initSettings(player, actions, view3d) {
  const dialog = $('settings');
  $('openSettings').addEventListener('click', () => { dialog.showModal(); dialog.scrollTop = 0; });
  $('openLog').addEventListener('click', () => {
    dialog.showModal();
    $('logTitle').scrollIntoView();
    $('log').scrollTop = $('log').scrollHeight;
  });
  $('closeSettings').addEventListener('click', () => dialog.close());
  dialog.addEventListener('click', event => { if (event.target === dialog) closeFromOutside(dialog, event); });

  $('driver').addEventListener('change', event => {
    const manual = event.target.value === 'keys';
    actions.setManual(manual);
    if (!manual) return;
    dialog.close();
    $('stage').focus();          // not the Settings button, which would take Space
    toast('The arrow keys drive now. Run gives control back to your code.');
  });
  $('timeScale').addEventListener('change', event => player.setTimeScale(Number(event.target.value)));
  $('model').replaceChildren(...CAR_MODELS.map(name => new Option(name[0].toUpperCase() + name.slice(1), name)));
  $('model').addEventListener('change', event => actions.selectModel(event.target.value));
  $('show3d').checked = view3d.wanted;
  $('show3d').addEventListener('change', event => view3d.setWanted(event.target.checked));
  $('showLidar').addEventListener('change', event => {
    $('beams').hidden = !event.target.checked;
    player.setLidar(event.target.checked);
  });

  for (const [id, [name, digits]] of Object.entries(SETTINGS)) {
    onNumber(id, digits, () => player.settings[name], value => player.set({ [name]: value }));
  }
  for (const [id, [name, digits]] of Object.entries(LIMITS)) {
    onNumber(id, digits, () => player.limits[name], value => player.set({ limits: { [name]: value } }));
  }
  $('copyLimits').addEventListener('click', () => {
    actions.change('car_config.py', carConfigSource(player.limits), 'The size and limits are now in car_config.py.');
  });
}

/** A click on the backdrop reaches the dialog itself, with a position outside its box. */
function closeFromOutside(dialog, { clientX }) {
  if (clientX < dialog.getBoundingClientRect().left) dialog.close();
}

/** Show the values in use. Python may have corrected them, or car_config.py changed them. */
export function showSettings({ settings, limits, timeScale, manual, started }, ready) {
  const update = (id, value) => { if (document.activeElement !== $(id)) $(id).value = value; };
  update('driver', manual ? 'keys' : 'code');
  update('timeScale', timeScale);
  update('model', workspace.model);
  $('model').disabled = $('copyLimits').disabled = !ready || !started;
  for (const [id, [name, digits]] of Object.entries(SETTINGS)) update(id, settings[name].toFixed(digits));
  if (!limits) return;
  for (const [id, [name, digits]] of Object.entries(LIMITS)) update(id, limits[name].toFixed(digits));
}

/** Distances in the main directions. Call once per frame. */
export function showBeams({ state, lidarOn }) {
  if (!lidarOn || !$('settings').open) return;
  const beams = state?.lidar;
  for (const element of $('beams').querySelectorAll('[data-beam]')) {
    const distance = beams ? beams[Math.round(element.dataset.beam / 360 * beams.length) % beams.length] : -1;
    element.textContent = distance < 0 ? 'clear' : distance.toFixed(1) + ' m';
  }
}

/** The limits as the text of a car_config.py file. */
function carConfigSource(limits) {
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
