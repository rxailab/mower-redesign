// The auto tour as a pure function of time: explode, show each part on its own, close it up again.
// tourAt(t) -> {e, focus, view, orbit (deg)}. The live page plays it when nobody is touching it.
import {smoother} from './kin.js';

// views: camera target (m, glTF frame), azimuth and elevation (deg), distance (m)
export const VIEWS = {
  hero: {tx: 0, ty: 0.12, tz: 0, az: 32, el: 20, d: 2.05},
  open: {tx: -0.02, ty: 0.34, tz: 0, az: 36, el: 21, d: 2.75},
  shell: {tx: 0, ty: 0.52, tz: 0, az: 28, el: 30, d: 2.35},
  body: {tx: 0, ty: 0.38, tz: 0, az: 40, el: 26, d: 1.75},
  chassis: {tx: 0, ty: 0.14, tz: 0, az: 24, el: 36, d: 1.95},
  wheels: {tx: 0.1, ty: 0.12, tz: 0, az: 72, el: 16, d: 2.0},
  casters: {tx: -0.3, ty: 0.14, tz: 0, az: 146, el: 26, d: 2.25},
  top: {tx: -0.02, ty: 0.1, tz: 0, az: 0, el: 88, d: 3.1},
};

// beats in seconds; the same list drives the tour chips, so the page and any recording agree
export const SCRIPT = [
  {at: 0, view: 'hero', focus: null},
  {at: 2.6, view: 'open', focus: null},
  {at: 7.0, view: 'shell', focus: 'shell'},
  {at: 10.0, view: 'body', focus: 'body'},
  {at: 13.0, view: 'chassis', focus: 'chassis'},
  {at: 16.0, view: 'wheels', focus: 'wheels'},
  {at: 19.0, view: 'casters', focus: 'casters'},
  {at: 22.0, view: 'top', focus: null},
  {at: 25.0, view: 'hero', focus: null},
];
export const DURATION = 29;
const OPEN = [2.6, 5.8];
const CLOSE = [25.0, 28.0];

export function tourAt(t) {
  const c = ((t % DURATION) + DURATION) % DURATION;
  let beat = SCRIPT[0];
  for (const b of SCRIPT) if (c >= b.at) beat = b;
  const e = c < CLOSE[0] ? smoother((c - OPEN[0]) / (OPEN[1] - OPEN[0])) : 1 - smoother((c - CLOSE[0]) / (CLOSE[1] - CLOSE[0]));
  // a slow sway so the frame is never dead still
  const orbit = 7 * Math.sin((c / DURATION) * Math.PI * 4);
  return {e, focus: beat.focus, view: beat.view, orbit, since: c - beat.at};
}
