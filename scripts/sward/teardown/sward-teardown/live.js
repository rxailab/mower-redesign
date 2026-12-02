// The exploded mower as a page you drive, sized to whatever frame holds it (the site embeds it in an iframe).
// EXPLODE / ASSEMBLE and the slider set e, the part chips isolate one part, a horizontal drag orbits.
// Left alone it plays film.js's tour; any click, drag or key hands control over, 25 s of quiet hands it back.
import {SCRIPT, tourAt, VIEWS} from './film.js';
import {PARTS, smoother, travel} from './kin.js';
import {loadMower} from './mower.js';
import {createStage} from './stage.js';

const IDLE = 25;
const D2R = Math.PI / 180;
const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
const wrap = (d) => ((((d + 180) % 360) + 360) % 360) - 180;
const el = (tag, cls, html = '') => {
  const n = document.createElement(tag);
  if (cls) n.className = cls;
  n.innerHTML = html;
  return n;
};

export async function runLive() {
  document.title = 'Sward One, taken apart';
  const app = document.getElementById('app');
  const canvas = el('canvas');
  canvas.id = 'gl';
  app.appendChild(canvas);
  const ui = el('div', 'ui');
  app.appendChild(ui);
  const status = el('div', 'loading', 'Loading the model…');
  ui.appendChild(status);

  let mower;
  try {
    mower = await loadMower('./');
  } catch (err) {
    status.textContent = 'The 3D model could not load in this browser.';
    console.error(err);
    return;
  }
  let st;
  try {
    st = createStage(canvas, mower);
  } catch (err) {
    // no WebGL (blocked, an old device, a remote desktop): say so and point at the photos instead
    status.innerHTML = '<p>This browser cannot show 3D here.<br>The photos above show every part.</p>';
    console.error(err);
    return;
  }
  status.remove();

  // ------------------------------------------------------------ overlay
  const fmt = (a) => a.map((x) => x.toLocaleString('en-GB')).join(' × ');
  const readout = el('div', 'readout', `
    <div><span>Explode</span><b id="rE">0 %</b></div>
    <div><span>Largest travel</span><b id="rT">0 mm</b></div>
    <div class="ov"><span>Assembled</span><b>${fmt(mower.overall)} mm</b></div>`);
  const card = el('div', 'card');
  const labels = el('div', 'labels');
  const bar = el('div', 'bar');
  const toggle = el('button', 'btn main', 'Explode');
  toggle.type = 'button';
  const slider = el('input', 'range');
  Object.assign(slider, {type: 'range', min: 0, max: 100, value: 0});
  slider.setAttribute('aria-label', 'Explode amount');
  const chips = el('div', 'chips');
  chips.setAttribute('role', 'group');
  chips.setAttribute('aria-label', 'Show one part');
  const chip = {};
  for (const p of [{id: null, name: 'All parts'}, ...PARTS]) {
    const b = el('button', 'chip', p.name);
    b.type = 'button';
    b.setAttribute('aria-pressed', 'false');
    chips.appendChild(b);
    chip[p.id ?? 'all'] = b;
  }
  const sl = el('label', 'sl');
  sl.append(el('span', '', 'Apart'), slider);
  bar.append(toggle, sl, chips);
  const tourBtn = el('button', 'tour');
  tourBtn.type = 'button';
  ui.append(labels, readout, card, bar, tourBtn);
  const tags = Object.fromEntries(PARTS.map((p) => {
    const t = el('div', 'tag', `<i></i><span>${p.name}</span>`);
    labels.appendChild(t);
    return [p.id, t];
  }));
  const rE = ui.querySelector('#rE');
  const rT = ui.querySelector('#rT');

  const showCard = (focus) => {
    const p = PARTS.find((x) => x.id === focus);
    card.innerHTML = p
      ? `<div class="k">Part ${PARTS.indexOf(p) + 1} of ${PARTS.length}</div><h3>${p.name}</h3>
         <div class="dim">${fmt(mower.info[p.id].size)} mm <small>L × W × H${Object.keys(p.objects).length > 1 ? ', the pair' : ''}</small></div>
         <ul>${p.lines.map((l) => `<li>${l}</li>`).join('')}</ul>`
      : `<div class="k">Sward One</div><h3>${PARTS.length} parts</h3>
         <div class="dim">${fmt(mower.overall)} mm <small>L × W × H</small></div>
         <ul><li>Pick a part to see it on its own</li><li>Drag sideways to turn the mower</li></ul>`;
  };

  // ------------------------------------------------------------ sizing and quality
  let pr = Math.min(devicePixelRatio || 1, 2);
  let narrow = false;
  // the free band between the overlay's top block and its bottom block; the camera centres the mower in it
  const free = {sy: 0};
  const measure = () => {
    const h = app.clientHeight;
    const top = readout.getBoundingClientRect().bottom - app.getBoundingClientRect().top;
    const bottom = (narrow ? card : bar).getBoundingClientRect().top - app.getBoundingClientRect().top;
    free.sy = (top - (h - bottom)) / 2;
  };
  const fit = () => {
    const w = app.clientWidth;
    const h = app.clientHeight;
    narrow = w < 1000;
    app.classList.toggle('narrow', narrow);
    st.resize(w, h, pr);
    measure();
  };
  addEventListener('resize', fit);
  fit();

  // ------------------------------------------------------------ state
  let T = 0;
  let e = 0;
  let eGoal = null; // {from, to, t0} while the button animates e
  let focus = null;
  let view = 'hero';
  const off = {az: 0, el: 0};
  const cam = {...VIEWS.hero};
  const AP = {on: true, t0: 0};
  let lastInput = -99;
  let shownFocus = undefined;

  const startTour = () => {
    AP.on = true;
    // join the tour at the beat that matches what is on screen, so nothing jumps
    AP.t0 = T - (e > 0.5 ? SCRIPT[1].at + 3.3 : 0);
    Object.assign(off, {az: 0, el: 0});
    eGoal = null;
  };
  const takeOver = () => {
    lastInput = T;
    AP.on = false;
  };
  const setFocus = (id) => {
    focus = id;
    view = id || (e > 0.05 ? 'open' : 'hero');
    Object.assign(off, {az: 0, el: 0});
    if (id && e < 0.5) eGoal = {from: e, to: 1, t0: T};
  };
  toggle.addEventListener('click', () => {
    takeOver();
    const to = e > 0.5 ? 0 : 1;
    eGoal = {from: e, to, t0: T};
    if (to === 0) focus = null;
    view = to ? 'open' : 'hero';
  });
  slider.addEventListener('input', () => {
    takeOver();
    eGoal = null;
    e = slider.value / 100;
    if (!focus) view = e > 0.05 ? 'open' : 'hero';
  });
  for (const [k, b] of Object.entries(chip))
    b.addEventListener('click', () => {
      takeOver();
      setFocus(k === 'all' || focus === k ? null : k);
    });
  tourBtn.addEventListener('click', () => (AP.on ? takeOver() : startTour()));
  addEventListener('keydown', (ev) => {
    if (ev.altKey || ev.ctrlKey || ev.metaKey) return;
    const n = Number(ev.key);
    if (n >= 1 && n <= PARTS.length) {
      takeOver();
      setFocus(PARTS[n - 1].id);
    } else if (ev.key === '0' || ev.key === 'Escape') {
      takeOver();
      setFocus(null);
    } else if (ev.key === 'e') toggle.click();
    else lastInput = T;
  });
  // a horizontal drag turns the mower; vertical swipes stay with the page so it still scrolls on a phone
  let drag = null;
  canvas.addEventListener('pointerdown', (ev) => {
    drag = {x: ev.clientX, y: ev.clientY, id: ev.pointerId};
    takeOver();
  });
  addEventListener('pointermove', (ev) => {
    if (!drag || ev.pointerId !== drag.id) return;
    off.az -= (ev.clientX - drag.x) * 0.35;
    if (ev.pointerType === 'mouse') off.el = clamp(off.el + (ev.clientY - drag.y) * 0.25, -15, 50);
    drag.x = ev.clientX;
    drag.y = ev.clientY;
    canvas.classList.add('drag');
    lastInput = T;
  });
  const endDrag = () => {
    drag = null;
    canvas.classList.remove('drag');
  };
  addEventListener('pointerup', endDrag);
  addEventListener('pointercancel', endDrag);

  // ------------------------------------------------------------ the frame
  let visible = true;
  new IntersectionObserver((es) => (visible = es[0].isIntersecting)).observe(canvas);
  let last = performance.now();
  const perf = {n: 0, sum: 0, age: 0, step: 0};
  const loop = (now) => {
    requestAnimationFrame(loop);
    const dt = Math.min(0.1, Math.max(0, (now - last) / 1000));
    last = now;
    if (!visible || document.hidden) return;
    T += dt;
    // one quality step down when the frame is slow: pixel ratio first, then the shadow map
    perf.age += dt;
    if (perf.age > 1 && perf.step < 2) {
      perf.sum += dt;
      if (++perf.n >= 30) {
        if (perf.sum / perf.n > 0.024) {
          perf.step++;
          if (perf.step === 1) pr = Math.min(pr, 1.25);
          else st.setShadow(1024);
          fit();
        }
        perf.sum = perf.n = 0;
      }
    }

    let tgt;
    if (AP.on) {
      const s = tourAt(T - AP.t0);
      e = s.e;
      focus = s.focus;
      view = s.view;
      tgt = {...VIEWS[view], az: VIEWS[view].az + s.orbit};
    } else {
      if (T - lastInput > IDLE) startTour();
      if (eGoal) {
        const k = smoother((T - eGoal.t0) / 1.6);
        e = eGoal.from + (eGoal.to - eGoal.from) * k;
        if (k >= 1) eGoal = null;
      }
      tgt = {...VIEWS[view]};
      tgt.az += off.az;
      tgt.el = clamp(tgt.el + off.el, -10, 88);
    }
    // narrow or tall frames pull the camera back so the whole stack fits
    const aspect = st.size.w / st.size.h;
    const back = narrow ? Math.max(1, 1.5 / aspect) : Math.max(1, Math.pow(1.55 / aspect, 0.85));
    const wide = app.classList.contains('narrow') ? 0 : 1;
    tgt.d *= back;
    tgt.sx = wide * st.size.w * 0.06;
    tgt.sy = free.sy;
    const k = 1 - Math.exp(-dt / (AP.on ? 0.55 : 0.35));
    cam.az += wrap(tgt.az - cam.az) * k;
    for (const key of ['tx', 'ty', 'tz', 'el', 'd']) cam[key] += (tgt[key] - cam[key]) * k;
    cam.sx = tgt.sx;
    cam.sy = tgt.sy;
    st.frame({e, focus}, {...cam, az: cam.az * D2R, el: cam.el * D2R}, dt);

    // overlay, all read from the same e and the same measured parts
    rE.textContent = `${Math.round(e * 100)} %`;
    rT.textContent = `${Math.round(travel(e))} mm`;
    if (document.activeElement !== slider) slider.value = String(Math.round(e * 100));
    toggle.textContent = (eGoal ? eGoal.to : e > 0.5) ? 'Assemble' : 'Explode';
    if (focus !== shownFocus) {
      shownFocus = focus;
      showCard(focus);
      measure();
      for (const [k, b] of Object.entries(chip)) b.setAttribute('aria-pressed', String((focus ?? 'all') === k));
    }
    const lab = clamp((e - 0.7) / 0.25, 0, 1);
    for (const p of PARTS) {
      const t = tags[p.id];
      // a phone has room for one label: the part in focus
      const a = lab * (focus ? (focus === p.id ? 1 : 0) : narrow ? 0 : 1);
      const [x, y, ok] = st.project(mower.anchorOf(p.id));
      t.style.opacity = ok ? a.toFixed(3) : '0';
      t.style.transform = `translate(${x.toFixed(1)}px, ${y.toFixed(1)}px)`;
      t.classList.toggle('on', focus === p.id);
    }
    tourBtn.classList.toggle('on', AP.on);
    const label = AP.on ? (narrow ? 'Auto tour' : 'Auto tour · tap to take over') : '▶ Resume tour';
    if (tourBtn.textContent !== label) tourBtn.textContent = label;
  };
  requestAnimationFrame(loop);
  window.LIVE = {st, mower, startTour, takeOver, setFocus, setE: (v) => ((e = v), takeOver()), get e() {
    return e;
  }};
}
