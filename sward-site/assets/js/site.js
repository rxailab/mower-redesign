// Sward site: header state, mobile menu, drag-scroll gallery, closer-look tabs, lawn estimator, waitlist form, reveal.
(() => {
  const $ = (s, r = document) => r.querySelector(s), $$ = (s, r = document) => [...r.querySelectorAll(s)];
  const reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;

  // ---- header border once the page scrolls
  const hdr = $('.hdr'); const onScroll = () => hdr.classList.toggle('scrolled', scrollY > 8);
  addEventListener('scroll', onScroll, { passive: true }); onScroll();

  // ---- mobile menu
  const burger = $('#burger'), nav = $('#nav');
  const setMenu = (open) => { burger.setAttribute('aria-expanded', String(open)); burger.setAttribute('aria-label', open ? 'Close menu' : 'Open menu'); nav.classList.toggle('open', open); };
  burger.addEventListener('click', () => setMenu(burger.getAttribute('aria-expanded') !== 'true'));
  $$('a', nav).forEach((a) => a.addEventListener('click', () => setMenu(false)));
  addEventListener('keydown', (e) => { if (e.key === 'Escape') setMenu(false); });

  // ---- gallery: drag with the mouse (touch scrolls natively)
  const strip = $('#strip');
  if (strip) {
    let down = false, x0 = 0, s0 = 0, moved = false;
    strip.addEventListener('pointerdown', (e) => { if (e.pointerType !== 'mouse') return; down = true; moved = false; x0 = e.clientX; s0 = strip.scrollLeft; });
    addEventListener('pointermove', (e) => { if (!down) return; const dx = e.clientX - x0; if (Math.abs(dx) > 4) { moved = true; strip.classList.add('drag'); } strip.scrollLeft = s0 - dx; });
    const end = () => { if (!down) return; down = false; strip.classList.remove('drag'); };
    addEventListener('pointerup', end); addEventListener('pointercancel', end);
    strip.addEventListener('dragstart', (e) => e.preventDefault());      // Firefox ignores -webkit-user-drag
    strip.addEventListener('click', (e) => { if (moved) e.preventDefault(); }, true);
    strip.addEventListener('keydown', (e) => { const d = { ArrowRight: 1, ArrowLeft: -1 }[e.key]; if (!d) return; e.preventDefault(); strip.scrollBy({ left: d * strip.clientWidth * 0.6, behavior: reduce ? 'auto' : 'smooth' }); });
  }

  // ---- closer look: one panel, the tab picks its image
  const tabs = $$('.feat [role=tab]'), img = $('#fpImg'), cap = $('#fpCap'), panel = $('#fp');
  let want = img ? img.getAttribute('src') : '', timer = 0;      // the image the latest click asked for
  const pick = (t) => {
    tabs.forEach((x) => { const on = x === t; x.setAttribute('aria-selected', String(on)); x.tabIndex = on ? 0 : -1; });
    panel.setAttribute('aria-labelledby', t.id);
    const src = `assets/img/${t.dataset.img}.webp`; if (want === src) return; want = src; clearTimeout(timer);
    const swap = () => { img.src = src; img.alt = t.dataset.cap; cap.textContent = t.dataset.cap; };
    if (reduce) { swap(); return; }
    const pre = new Image(); pre.src = src;
    img.classList.add('fade'); timer = setTimeout(() => { if (want !== src) return; swap(); (pre.decode ? pre.decode() : Promise.resolve()).catch(() => {}).then(() => img.classList.remove('fade')); }, 220);
  };
  tabs.forEach((t, i) => {
    t.tabIndex = i === 0 ? 0 : -1;
    t.addEventListener('click', () => pick(t));
    t.addEventListener('keydown', (e) => { const d = { ArrowDown: 1, ArrowRight: 1, ArrowUp: -1, ArrowLeft: -1 }[e.key]; if (!d) return; e.preventDefault(); const n = tabs[(i + d + tabs.length) % tabs.length]; pick(n); n.focus(); });
  });
  if (img && tabs[0]) img.alt = tabs[0].dataset.cap;

  // ---- lawn estimator (design targets: 130 m2/h, 90 min per charge, 35 % slope, 1,000 m2)
  const area = $('#area'), cuts = $('#cuts');
  const fmtH = (h) => (h < 1 ? `${Math.max(10, Math.round(h * 60 / 5) * 5)} min` : `${Math.round(h * 2) / 2} h`);
  function est() {
    const a = +area.value, n = +cuts.value, slope = +($('input[name=slope]:checked') || { value: 0 }).value;
    $('#areaOut').textContent = `${a.toLocaleString('en-GB')} m²`; $('#cutsOut').textContent = n;
    const one = a / 130, charges = Math.max(1, Math.ceil(one / 1.5));
    $('#oneCut').textContent = fmtH(one); $('#charges').textContent = charges; $('#weekly').textContent = fmtH(one * n);
    const v = $('#verdict'); let msg = 'Sward is a good fit.', warn = false;
    if (slope > 35) { msg = 'Too steep: Sward is designed for slopes up to 35%.'; warn = true; }
    else if (a > 1000) { msg = 'Bigger than Sward is designed for (1,000 m²). Expect long mowing days.'; warn = true; }
    else if (one * n > 7 * 10) { msg = 'That is a lot of mowing for one Sward. Try fewer cuts per week.'; warn = true; }
    else if (slope === 35) msg = 'Sward is a good fit. Steep parts take a little longer.';
    v.textContent = msg; v.classList.toggle('warn', warn);
  }
  if (area) { [area, cuts, ...$$('input[name=slope]')].forEach((el) => el.addEventListener('input', est)); est(); }

  // ---- waitlist: no sign-up service is connected yet, so nothing is sent or stored
  const form = $('#wlForm');
  if (form) form.addEventListener('submit', (e) => {
    e.preventDefault(); const msg = $('#wlMsg'), em = $('#email');
    if (!em.value || !em.checkValidity()) { msg.textContent = 'Please enter a valid e-mail address.'; em.focus(); return; }
    msg.textContent = 'The waitlist opens soon. Nothing has been sent yet: please check back.';
  });

  // ---- reveal on scroll
  const io = new IntersectionObserver((es) => es.forEach((e) => { if (e.isIntersecting) { e.target.classList.add('in'); io.unobserve(e.target); } }), { threshold: 0.12, rootMargin: '0px 0px -6% 0px' });
  $$('.rv').forEach((el) => (reduce ? el.classList.add('in') : io.observe(el)));
})();
