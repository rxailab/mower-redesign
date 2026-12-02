// The exploded layout of the original mower. No three.js in here: one input, explode e in 0..1, and every part's
// offset and every readout as a function of it. Units are millimetres in the model's own frame (x forward, y left,
// z up), the frame of mower_assembly.blend. Part sizes are not typed here: mower.js measures them from the loaded
// geometry, so the panel can never disagree with the model.

const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
export const smoother = (x) => {
  const u = clamp(x, 0, 1);
  return u * u * u * (u * (u * 6 - 15) + 10);
};

// Each part moves along its own vector inside its own window of e, outermost part first, so the stack opens like a
// hand lifting it apart. The travels clear every neighbour's bounding box at e = 1 (checked at load, see mower.js).
export const PARTS = [
  {
    id: 'shell', name: 'Top shell', objects: {Shell: [0, 0, 470]}, win: [0.0, 0.62],
    lines: ['Slate Blue, satin finish', 'The outer cover over the body'],
  },
  {
    id: 'body', name: 'Body', objects: {Middle: [0, 0, 245]}, win: [0.14, 0.78],
    lines: ['Graphite, satin finish', 'Carries the display, the red STOP button, the front sensor window and the lights'],
  },
  {
    id: 'chassis', name: 'Chassis', objects: {Chassis: [0, 0, 0]}, win: [0, 1],
    lines: ['Dark graphite base', 'The other parts sit on it'],
  },
  {
    id: 'wheels', name: 'Drive wheels', objects: {Wheel_L: [0, 215, 0], Wheel_R: [0, -215, 0]}, win: [0.3, 0.92],
    lines: ['Two driven wheels, one each side', 'Cyan light ring on each hub'],
  },
  {
    id: 'casters', name: 'Casters', objects: {Caster_L: [-215, 40, 0], Caster_R: [-215, -40, 0]}, win: [0.38, 1.0],
    lines: ['Two casters at the tail', 'They carry the back of the mower'],
  },
];

// progress of one part at explode e
export const partK = (p, e) => smoother((e - p.win[0]) / (p.win[1] - p.win[0]));

// offset of one object (mm, model frame) at explode e
export function offsetOf(e) {
  const out = {};
  for (const p of PARTS) {
    const k = partK(p, e);
    for (const [name, d] of Object.entries(p.objects)) out[name] = [d[0] * k, d[1] * k, d[2] * k];
  }
  return out;
}

// the largest travel at e, for the readout (mm)
export const travel = (e) => Math.max(...PARTS.flatMap((p) => Object.values(p.objects).map((d) => Math.hypot(...d) * partK(p, e))));
