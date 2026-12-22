// The two-second rule: how much room to leave behind the car ahead, at any speed.
import { COLORS, Graphic } from './kit.js';

const STOP_GAP = 3;              // meters, standing still
const CAR = 4.5;

export default function gap(host) {
  const graphic = new Graphic(host, { label: 'Two cars on a road, and the room between them.', draw });
  const speed = graphic.slider('speed', { min: 0, max: 30, step: 1, value: 4, unit: 'm/s' });
  const time = graphic.slider('TIME_GAP', { min: 0, max: 3, step: 0.5, value: 2, unit: 's' });
  let moved = 0;
  graphic.animate(seconds => { moved += speed.value * seconds; });

  function draw(pen) {
    const { width, height } = pen;
    const room = STOP_GAP + time.value * speed.value;
    const scale = Math.min(16, (width - 40) / (room + 2 * CAR + 4));
    const road = height * 0.55, half = Math.max(16, 2.2 * scale);
    pen.area([[0, road - half], [width, road - half], [width, road + half], [0, road + half]], COLORS.road);
    for (let x = -((moved * scale) % 60); x < width; x += 60) pen.line([[x, road + half - 5], [x + 26, road + half - 5]], '#fffdf5', 3);
    const total = (room + 2 * CAR) * scale, left = (width - total) / 2;
    const back = left + CAR * scale, front = back + room * scale;
    pen.car(left + CAR / 2 * scale, road, CAR * scale);
    pen.box(front + CAR / 2 * scale, road, CAR * scale, 2 * scale, COLORS.blue, 0, COLORS.ink);
    const stop = back + (front - back) * (STOP_GAP / room);
    pen.line([[stop, road - half - 14], [front, road - half - 14]], COLORS.soft, 5);
    pen.line([[back, road - half - 14], [stop, road - half - 14]], COLORS.orange, 5);
    pen.text(`3 + ${time.value} × ${speed.value} = ${room.toFixed(0)} m`, (back + front) / 2, road - half - 36, { align: 'center', bold: true, size: 16 });
    graphic.say(`At ${speed.value} m/s, which is ${Math.round(speed.value * 3.6)} km/h, stay ${room.toFixed(0)} m behind: ${(room / CAR).toFixed(1)} car lengths.`);
  }
}
