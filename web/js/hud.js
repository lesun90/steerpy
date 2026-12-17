// The numbers and plots beside the simulation, and the status bar.
import { $, clamp } from './dom.js';
import { view } from './view.js';
import { drawPlot } from './plots.js';

const SENSOR_ANGLES = { sF: 0, sFL: 45, sL: 90, sB: 180, sR: 270, sFR: 315 };
const SLOW = 0.9;     // below this share of real time, say so

const plotSeconds = { speedPlotWin: 5, steerPlotWin: 5 };
let frames = 0;
let fpsSince = 0;

export function initHud() {
  for (const id of Object.keys(plotSeconds)) {
    $(id).addEventListener('change', event => {
      const seconds = parseInt(event.target.value, 10);
      if (seconds >= 1) plotSeconds[id] = Math.min(seconds, 120);
      event.target.value = plotSeconds[id];
    });
  }
}

export function updateHud({ state, limits, model, history, speed, lidarOn }, now) {
  countFps(now);
  const mouse = view.mouseWorld;
  $('hMouseX').textContent = mouse ? `${mouse.x.toFixed(2)} m` : '—';
  $('hMouseY').textContent = mouse ? `${mouse.y.toFixed(2)} m` : '—';
  if (!state) return;

  // these elements end with a unit, so only their first text node changes
  $('hSpd').firstChild.data = state.speed.toFixed(1);
  $('hAng').firstChild.data = ((state.heading_deg % 360 + 360) % 360).toFixed(1);
  $('hSteer').firstChild.data = state.steer_angle_deg.toFixed(1);
  const topSpeed = Math.max(0.1, Math.abs(limits.min_speed), Math.abs(limits.max_speed));
  $('spdBar').style.width = clamp(Math.abs(state.speed) / topSpeed * 100, 0, 100) + '%';
  $('hudModel').textContent = model;
  $('frameEl').textContent = state.frame;
  $('timeEl').textContent = state.time.toFixed(1) + 's';
  $('slowItem').hidden = speed >= SLOW;
  $('slowEl').textContent = speed.toFixed(2) + '×';

  const beams = lidarOn && state.lidar;
  for (const [id, angle] of Object.entries(SENSOR_ANGLES)) {
    const distance = beams ? beams[Math.round(angle / 360 * beams.length) % beams.length] : -1;
    $(id).textContent = distance < 0 ? '—' : distance.toFixed(1) + 'm';
  }

  drawPlot($('speedPlot'), history, 1, {
    now: state.time, seconds: plotSeconds.speedPlotWin, color: 'speed',
    low: limits.min_speed, high: limits.max_speed, base: limits.min_speed,
  });
  drawPlot($('steerPlot'), history, 2, {
    now: state.time, seconds: plotSeconds.steerPlotWin, color: 'steer',
    low: limits.min_steering_angle_deg, high: limits.max_steering_angle_deg, base: 0,
  });
}

function countFps(now) {
  frames++;
  if (now - fpsSince < 1000) return;
  $('fpsEl').textContent = Math.round(frames * 1000 / (now - fpsSince));
  frames = 0;
  fpsSince = now;
}
