// measure.js - 2. GUIDED MEASUREMENT over USB (Web Serial) with manual entry for every value.
import { $, el, t, toast } from './common.js';
import { commandButtons, motionBadge } from './cmd-buttons.js';
import { linkStatus, btHelp, connectButtons } from './link-status.js';
import { measurementDone, guardLeave, saveRobotFile } from './save-reminder.js';
const STEP_MOTION = { ticks: 'hand', maxspeed: 'air', vmin: 'air', ff: 'air', step: 'air', drive: 'floor', spin: 'floor', timed: 'floor', tof: 'still', timing: 'still' };
import { loadRobot, saveRobot, isSet } from './store.js';
import { RobotLink, serialSupported, bleSupported } from './serial.js';
import * as P from './measure-steps.js';
import { fmt } from './i18n.js';
import { stepMedia } from './measure-media.js';
import { BOARDS, normalizeHardware, sensorWireName, sketchTicks, isLowRes } from './firmware-gen.js';

// The Robot builder page builds the menu (builder.js -> page()). Here we only wait for it: if this file also called
// page(), an older cached common.js (one that builds the menu on every call) would draw a second menu.
await new Promise((res) => { if (document.querySelector('.app')) return res(); const mo = new MutationObserver(() => { if (document.querySelector('.app')) { mo.disconnect(); res(); } }); mo.observe(document.body, { childList: true, subtree: true }); });
const link = new RobotLink();
let R = loadRobot();
const log = $('#log');
link.onLine((l) => { log.textContent += l + '\n'; log.scrollTop = log.scrollHeight; if (l.startsWith('robot_tuner_min ready')) link.liveFor = ''; });
if (!serialSupported() && !bleSupported()) { $('#nosupport').hidden = false; $('#manual').checked = true; }
let cmdBox = null, ready = false;   // set below; the buttons refresh once at once
const conns = connectButtons(link, () => { if (ready) { cmdBox.refresh(); render(); } }, $('#connect'));
$('#connect').after(conns.ble);
$('#manual').addEventListener('change', render);
// Calibration commands can be typed without "CAL": TICKS, SPIN 5, TOF 200 200 ... are sent as CAL TICKS etc.
const CAL_WORDS = new Set(['TICKS', 'END', 'MAXSPEED', 'VMIN', 'RUN', 'FF', 'STEP', 'DRIVE', 'DIST', 'SPIN', 'TURNS', 'TIMED', 'TOF', 'APPLY', 'STOP', 'DIR', 'AUTOTUNE']);
export function expandCommand(c) {
  const w = c.trim().split(/\s+/)[0].toUpperCase();
  return CAL_WORDS.has(w) ? 'CAL ' + c.trim() : c.trim();
}
document.querySelector('#conn-state').after(linkStatus(link, () => R));
{ const h = btHelp(R); if (h) document.querySelector('#conn-bar .conn-row').after(h); }
cmdBox = commandButtons((c) => link.connected && link.send(c), () => link.connected);
$('#cmd-buttons').append(cmdBox);
const sendCmd = () => { const c = expandCommand($('#cmd').value); if (c && link.connected) link.send(c); $('#cmd').value = ''; };
$('#send').addEventListener('click', sendCmd);
$('#cmd').addEventListener('keydown', (e) => { if (e.key === 'Enter') sendCmd(); });

// measured values the robot itself uses while measuring: sent at once (SET), so the next run needs no new upload
const LIVE = { 'wheels.ticks_per_rev': ['ticks_rev', () => R.wheels.ticks_per_rev], 'wheels.scale_l': ['wscale_l', () => R.wheels.scale_l],
  'wheels.scale_r': ['wscale_r', () => R.wheels.scale_r], 'wheels.track_effective_mm': ['track_w', () => R.wheels.track_effective_mm / 1000] };
async function sendLive(paths) {
  const todo = paths.filter((p) => LIVE[p]);
  if (!todo.length || !link.connected) return;
  try {
    for (const p of todo) {
      const [key, get] = LIVE[p];
      const ok = link.waitFor((l) => (l.startsWith('OK SET ' + key) || l.startsWith('ERR')) && l, 3000);
      await link.send(`SET ${key} ${+get().toFixed(6)}`);
      if ((await ok).startsWith('ERR')) throw new Error('ERR');
    }
    link.liveFor = JSON.stringify(R);   // the robot now runs these settings (until it restarts)
    toast(t('ms.live_ok'), 'ok');
  } catch (e) { toast(t('ms.live_fail'), 'warn'); }
}
let capturing = null;   // while a result is captured into the step's list: the paths save() would mark
function save(paths) { if (capturing) { capturing.push(...paths); return; } for (const p of paths) R.source[p] = 'MEASURED'; saveRobot(R); if (!link.connected || !paths.some((p) => LIVE[p])) toast(t('ms.saved'), 'ok'); render(); if (goTo) { const c = document.querySelector(`[data-step="${goTo}"]`); goTo = ''; if (c) setTimeout(() => c.scrollIntoView({ behavior: 'smooth', block: 'start' }), 50); } measurementDone(() => R, paths[0]); sendLive(paths); }
const tofNames = () => R.sensors.map(sensorWireName);  // the names the generated sketch prints
const hwOf = () => normalizeHardware(R.hardware, R.sensors.length);

// ---- step definitions: id, fields shown/typed {label, get, set, unit}, run(ui) ------------------------
const STEPS = [
  { id: 'physical', physical: true },
  { id: 'ticks', enc: true, fields: [['ms.f.ticks', () => R.wheels.ticks_per_rev, (v) => { R.wheels.ticks_per_rev = v; }, '', 'wheels.ticks_per_rev']],
    async run(ui) {
      // one count over all N turns; one section per wheel (either order): the robot turns that wheel slowly (CAL CREEP, lowest
      // PWM that moves it), the student presses Stop near N turns and lines the mark up by hand (back or forth: still counted)
      const n = reps.ticks;
      await link.send('CAL TICKS');
      const done = new Set();
      let finish; const allDone = new Promise((r) => { finish = r; });
      const grid = ui.append(el('div', { class: 'wheel-grid' }));
      for (const side of ['L', 'R']) {
        const name = t(side === 'L' ? 'fw.left' : 'fw.right'), Name = name.charAt(0).toUpperCase() + name.slice(1);
        const state = el('p', { class: 'muted small-note', text: '' });
        const ok = el('button', { class: 'primary', text: t('ms.ticks.side_done', { side: Name, n }) });
        // PWM of the slow turn, from the robot's replies; - stops at the lowest PWM where this wheel moved
        const word = side === 'L' ? 'left' : 'right';
        let pwm = null, minPwm = null, turning = false;
        const pwmTxt = el('input', { type: 'number', class: 'num pwm-val', min: 0, max: 255, step: 1, placeholder: '0–255', title: '0–255', 'aria-label': 'PWM 0–255' });
        const setBtn = el('button', { class: 'small', text: t('ms.ticks.set') });
        const minus = el('button', { class: 'small', text: '−', 'aria-label': t('ms.ticks.slower') });
        const plus = el('button', { class: 'small', text: '+', 'aria-label': t('ms.ticks.faster') });
        const upd = () => {
          if (document.activeElement !== pwmTxt) pwmTxt.value = pwm === null ? '' : String(pwm);
          pwmTxt.disabled = setBtn.disabled = !turning;
          minus.disabled = !turning || pwm === null || minPwm === null || pwm - 2 < minPwm;
          plus.disabled = !turning || pwm === null || pwm >= 255;
        };
        let mine = false;   // the replies after OUR creep command belong to this wheel
        const off = link.onLine((l) => {
          let m = new RegExp('^OK CREEP ' + word + ' from PWM (\\d+)').exec(l);
          if (m) { mine = true; pwm = +m[1]; upd(); return; }
          if (!mine) return;
          if ((m = /^CREEP moving at PWM (\d+)/.exec(l))) { pwm = +m[1]; minPwm = minPwm === null ? pwm : Math.min(minPwm, pwm); upd(); }
          else if (/^OK CREEP /.test(l)) mine = false;
        });
        const creep = (p) => { turning = true; link.send('CAL CREEP ' + side + (p ? ' ' + p : '')); state.textContent = t('ms.ticks.turning'); upd(); };
        minus.addEventListener('click', () => creep(Math.max(minPwm || 1, pwm - 2)));
        plus.addEventListener('click', () => creep(Math.min(255, pwm + 2)));
        // any PWM up to 255 (the student's call); below the lowest PWM where the wheel moved it would only stall
        const typed = () => { const v = Math.round(+pwmTxt.value); if (!Number.isFinite(v) || v < 0) return; creep(Math.min(255, Math.max(minPwm || 1, v))); };
        setBtn.addEventListener('click', typed);
        pwmTxt.addEventListener('keydown', (e) => { if (e.key === 'Enter') { typed(); pwmTxt.blur(); } });
        upd();
        const box = el('section', { class: 'card stack wheel-box' }, el('h4', { text: t('ms.ticks.wheel_h', { side: Name }) }),
          el('p', { text: t('ms.ticks.side', { side: Name, n }) }),
          el('div', { class: 'row' },
            el('button', { text: t('ms.ticks.creep', { side: name }), onclick: () => creep(null) }),
            el('button', { class: 'danger', text: t('ms.ticks.stop'), onclick: () => { link.send('STOP'); turning = false; state.textContent = t('ms.ticks.stopped'); upd(); } })),
          el('div', { class: 'row pwm-row' }, el('span', { text: t('ms.ticks.pwm') }), minus, pwmTxt, plus, setBtn,
            el('small', { class: 'muted', text: t('ms.ticks.pwm_note') })),
          state, ok);
        ok.addEventListener('click', async () => {
          await link.send('STOP'); ok.disabled = true; turning = false; upd(); off(); box.classList.add('done'); state.textContent = '✓ ' + t('ms.ticks.side_ok');
          done.add(side); if (done.size === 2) finish();
        });
        grid.append(box);
      }
      await allDone;
      const got = link.waitFor(P.parseTicks, 5000);
      await link.send('CAL END');
      const tot = await got;
      const v = P.ticksFromTotals(tot.left, tot.right, n);
      ui.result(v, 'ticks', [['ms.rep.n', String(n)], ['ms.rep.total', `${tot.left} / ${tot.right}`], ['ms.rep.left_avg', +v.left.toFixed(1)], ['ms.rep.right_avg', +v.right.toFixed(1)], ['ms.f.ticks', +v.ticks.toFixed(1)]],
        () => { R.wheels.ticks_per_rev = +v.ticks.toFixed(2); save(['wheels.ticks_per_rev']); });
    } },
  { id: 'maxspeed', enc: true, fields: [['ms.f.maxspeed', () => R.motor.max_speed_mps, (v) => { R.motor.max_speed_mps = v; }, 'm/s', 'motor.max_speed_mps']],
    async run(ui) {
      await link.send('CAL MAXSPEED');
      const v = await link.waitFor(P.parseMaxSpeed, 8000);
      ui.result(v, 'maxspeed', [['ms.f.maxspeed', v.max, 'm/s']], () => {
        R.motor.max_speed_mps = v.max;  // the cruise speed follows: base = v_min + speed_frac (v_max - v_min)
        save(['motor.max_speed_mps']);
      });
    } },
  { id: 'vmin', enc: true, fields: [['ms.f.vmin', () => R.motor.v_min_mps || 0, (v) => { R.motor.v_min_mps = v; }, 'm/s', 'motor.v_min_mps']],
    async run(ui) {
      await link.send('CAL VMIN');
      const v = await link.waitFor(P.parseVmin, 300000);
      const w = v.wheels, row = (k) => (w[k] ? `${fmt(w[k].v, 4)} m/s (PWM ${w[k].pwm})` : '—');
      ui.result(v, 'vmin', [['ms.f.vmin', v.vmin ?? NaN, 'm/s'], ['ms.vmin.lf', row('left_fwd')], ['ms.vmin.rf', row('right_fwd')], ['ms.vmin.lr', row('left_rev')], ['ms.vmin.rr', row('right_rev')]], () => {
        if (!(v.vmin > 0)) return;
        R.motor.v_min_mps = +v.vmin.toFixed(4); save(['motor.v_min_mps']);
      });
    } },
  { id: 'ff', enc: true, fields: [['ms.f.ff_static', () => R.motor.ff_static, (v) => { R.motor.ff_static = v; }, 'PWM', 'motor.ff_static'], ['ms.f.ff_gain', () => R.motor.ff_gain, (v) => { R.motor.ff_gain = v; }, 'PWM/tick', 'motor.ff_gain']],
    async run(ui) {
      await link.send('CAL FF');
      const lines = await link.collect((l) => /FF sweep done|CAL: FF/.test(l), 120000);
      const sug = Object.fromEntries(lines.map(P.parseSuggestion).filter(Boolean).map((s) => [s.key, s.value]));
      ui.result(sug, null, [['ms.f.ff_static', sug.ff_static, 'PWM'], ['ms.f.ff_gain', sug.ff_gain, 'PWM/tick']], () => {
        if (sug.ff_static !== undefined) R.motor.ff_static = sug.ff_static; if (sug.ff_gain !== undefined) R.motor.ff_gain = sug.ff_gain;
        save(['motor.ff_static', 'motor.ff_gain']);
      });
    } },
  { id: 'step', enc: true, fields: [['ms.f.tau', () => R.motor.step_tau_s, (v) => { R.motor.step_tau_s = v; }, 's', 'motor.step_tau_s']],
    async run(ui) {
      const target = stepTarget();
      const warns = [];
      const offW = link.onLine((l) => { if (/^WARN CAL STEP/.test(l)) warns.push(l.replace(/^WARN CAL STEP\s*/, '')); });
      const got = link.waitFor(P.parseStep, 15000);   // listen first
      await link.send(`CAL STEP ${target}`);
      const v = await got;
      await new Promise((r) => setTimeout(r, 300)); offW();
      if (v.tauL < 0 || v.tauR < 0) {   // a wheel never reached 63 %: nothing to save, say why
        ui.warn(t('ms.step.never', { w: [v.tauL < 0 ? t('fw.left') : null, v.tauR < 0 ? t('fw.right') : null].filter(Boolean).join(' + ') }));
        for (const w of warns) ui.warn(w);
        return;
      }
      ui.result(v, 'step', [['ms.f.tau', v.tau, 's'], ['ms.f.rise', (v.riseL + v.riseR) / 2, 's'], ['ms.f.over', (v.overL + v.overR) / 2, '%']], () => { R.motor.step_tau_s = +v.tau.toFixed(4); save(['motor.step_tau_s']); });
    } },
  { id: 'drive', enc: true, fields: [['ms.f.scale_l', () => R.wheels.scale_l, (v) => { R.wheels.scale_l = v; }, '', 'wheels.scale_l'], ['ms.f.scale_r', () => R.wheels.scale_r, (v) => { R.wheels.scale_r = v; }, '', 'wheels.scale_r']],
    async run(ui) {
      const m = driveM;
      await link.send(`CAL DRIVE ${m}`);
      await link.waitFor(P.parseDriveDone, Math.max(60000, m / 0.2 * 3000));   // drives at about 0.2 m/s
      const d = await ui.askNumber(t('ms.drive.ask'), 'm');
      await link.send(`CAL DIST ${d}`);
      const v = await link.waitFor(P.parseDist, 5000);
      ui.result(v, null, [['ms.f.scale_l', v.scale_l], ['ms.f.scale_r', v.scale_r]], () => { R.wheels.scale_l = v.scale_l; R.wheels.scale_r = v.scale_r; save(['wheels.scale_l', 'wheels.scale_r']); });
    } },
  { id: 'spin', enc: true, fields: [['ms.f.track', () => R.wheels.track_effective_mm, (v) => { R.wheels.track_effective_mm = v; }, 'mm', 'wheels.track_effective_mm']],
    async run(ui) {
      const n = reps.spin;
      await link.send(`CAL SPIN ${n}`);
      const s = await link.waitFor(P.parseSpinDone, 30000 * n);
      if (!s.trusted) ui.warn(t('ms.spin.untrusted'));
      let real;
      for (;;) {
        real = await ui.askNumber(t('ms.spin.ask_n', { n }), t('ms.turns'));
        if (P.turnsPlausible(real, n)) break;
        ui.warn(t('ms.spin.implausible', { r: real, n }));
      }
      const got = link.waitFor(P.parseTurns, 5000);
      await link.send(`CAL TURNS ${real}`);
      const v = await got;
      ui.result(v, 'spin', [['ms.rep.spins', `${n}`], ['ms.rep.counted', `${real}`], ['ms.rep.enc_turns', `${fmt(s.turns, 3)}`],
        ['ms.rep.per_turn', `${fmt(100 * (s.turns - real) / real, 2)} %`], ['ms.f.track', v.track_m * 1000, 'mm']],
      () => { R.wheels.track_effective_mm = +(v.track_m * 1000).toFixed(1); save(['wheels.track_effective_mm']); });
    } },
  { id: 'timed', noEncOnly: true, fields: [['ms.f.maxspeed', () => R.motor.max_speed_mps, (v) => { R.motor.max_speed_mps = v; }, 'm/s', 'motor.max_speed_mps']],
    async run(ui) {
      await link.send('CAL TIMED 2000');
      const tm = await link.waitFor(P.parseTimed, 10000);
      const d = await ui.askNumber(t('ms.timed.ask'), 'm');
      const v = P.timedSpeed(d, tm.ms, R.motor.step_tau_s);
      ui.result({ left: v, right: v, max: v }, 'maxspeed', [['ms.f.maxspeed', v, 'm/s']], () => {
        R.motor.max_speed_mps = +v.toFixed(4);
        save(['motor.max_speed_mps']);
      });
    } },
  { id: 'tof', get fields() { return R.sensors.flatMap((s, i) => [[`#${i + 1} ${t('ms.f.noise')}`, () => s.noise_mm, (v) => { s.noise_mm = v; }, 'mm', `sensors.${i}.noise_mm`], [`#${i + 1} ${t('ms.f.bias')}`, () => s.bias_mm, (v) => { s.bias_mm = v; }, 'mm', `sensors.${i}.bias_mm`]]); },
    async run(ui) {
      const d = await ui.askNumber(t('ms.tof.ask'), 'mm');
      await link.send(`CAL TOF 200 ${d}`);
      const lines = await link.collect((l) => /TOF done/.test(l), 70000);
      const stats = lines.map(P.parseTof).filter(Boolean), bias = lines.map(P.parseTofBias).filter(Boolean);
      const names = tofNames();
      const fields = [];
      for (const s of stats) {
        const i = names.indexOf(s.name.toLowerCase()); if (i < 0) continue;
        const b = bias.find((x) => x.name === s.name);
        fields.push([`#${i + 1} ${s.name}: ${t('ms.f.noise')}`, s.std, 'mm'], [`#${i + 1} ${s.name}: ${t('ms.f.bias')}`, b ? b.bias : 0, 'mm'], [`#${i + 1} ${s.name}: ${t('ms.f.drop')}`, s.dropPct, '%']);
        const c = P.sanity('tof', s, R); if (c) ui.warn(t(c[1], c[2]));
      }
      ui.result({}, null, fields, () => {
        const paths = [];
        for (const s of stats) {
          const i = names.indexOf(s.name.toLowerCase()); if (i < 0) continue;
          const b = bias.find((x) => x.name === s.name);
          R.sensors[i].noise_mm = +Math.max(0.5, s.std).toFixed(2); R.sensors[i].dropout_pct = s.dropPct; if (b) R.sensors[i].bias_mm = b.bias;
          paths.push(`sensors.${i}.noise_mm`, `sensors.${i}.bias_mm`);
        }
        save(paths);
      });
    } },
  { id: 'timing', fields: [['ms.f.loop', () => R.timing.loop_ms, (v) => { R.timing.loop_ms = v; }, 'ms', 'timing.loop_ms'], ['ms.f.age', () => R.timing.age_ms, (v) => { R.timing.age_ms = v; }, 'ms', 'timing.age_ms'], ['ms.f.age_j', () => R.timing.age_jitter_ms, (v) => { R.timing.age_jitter_ms = v; }, 'ms', 'timing.age_jitter_ms']],
    async run(ui) {
      await link.send('LOAD SENSORS');
      await new Promise((r) => setTimeout(r, 1500));
      const per = [], ages = [];
      for (let k = 0; k < 12; k++) {
        const lp = link.waitFor(P.parseStatusLoop, 3000), ag = link.waitFor(P.parseStatusAges, 3000);
        await link.send('STATUS');
        try { per.push((await lp).period_ms); ages.push((await ag).ages_ms); } catch (e) { /* missed one */ }
        ui.progress((k + 1) / 12);
        await new Promise((r) => setTimeout(r, 300));
      }
      await link.send('LOAD FINAL');
      if (!per.length) throw new Error(t('ms.timing.none'));
      const v = P.summarizeTiming(per, ages.length ? ages : [[R.timing.age_ms]]);
      ui.result(v, 'timing', [['ms.f.loop', v.loop_ms, 'ms'], ['ms.f.age', v.age_ms, 'ms'], ['ms.f.age_j', v.age_jitter_ms, 'ms']], () => { Object.assign(R.timing, v); save(['timing.loop_ms', 'timing.age_ms', 'timing.age_jitter_ms']); });
    } },
];

const open = new Set(['physical']);
const stepOf = () => (location.hash.match(/^#measure-(\w+)/) || [])[1] || '';   // #measure-<step>: open that step
const wanted = stepOf();
if (wanted) open.add(wanted);
// target of the speed step: 60 % of the measured top speed (near the top the motor is at full power and the step only
// shows that limit); 0.15 m/s while there is no top speed yet
const stepTarget = () => (isSet(R, 'motor.max_speed_mps') && R.motor.max_speed_mps > 0 ? +(0.6 * R.motor.max_speed_mps).toFixed(3) : 0.15);
const reps = { ticks: P.REPS.ticks.def, spin: P.REPS.spin.def };   // repetitions chosen per step
let driveM = P.DRIVE_M.def;                                          // straight drive distance (m)
function render() {
  R = loadRobot();
  const box = $('#steps'); box.innerHTML = '';
  const hw = hwOf(), noEnc = hw.encoder.type === 'none';
  $('#hw-line').textContent = t('ms.hw_line', { board: BOARDS[hw.board].label, enc: t('fw.enc.' + hw.encoder.type) });
  // without encoders the timed run replaces the encoder top-speed step; with encoders it is not shown
  const shown = STEPS.filter((s) => (noEnc ? s.id !== 'maxspeed' : !s.noEncOnly));
  shown.forEach((s, n) => box.append(stepCard(s, n + 1, hw)));
  // how far: steps whose values are all set (measured, typed or from the file), and the next one to do
  const todo = shown.filter((s) => s.fields && s.fields.length), doneN = todo.filter((s) => s.fields.every((f) => isSet(R, f[4]))).length;
  const next = todo.find((s) => !s.fields.every((f) => isSet(R, f[4])));
  const pr = $('#progress'); pr.innerHTML = '';
  pr.append(el('b', { text: t('ms.progress', { n: doneN + (shown.length - todo.length), total: shown.length }) }));   // steps with nothing to type count as done
  if (next) pr.append(' · ', t('ms.next_is', { name: t('ms.' + next.id + '.title') }), ' ', el('button', { class: 'small', text: t('ms.go'), onclick: () => {
    open.add(next.id); render(); const c = document.querySelector(`[data-step="${next.id}"]`); if (c) c.scrollIntoView({ behavior: 'smooth', block: 'start' });
  } }));
  else pr.append(' · ', t('ms.all_done'));
}
function stepCard(s, n, hw) {
  const blocked = s.enc && hw.encoder.type === 'none';
  const k = 'ms.' + s.id;
  const done = s.fields && s.fields.every((f) => R.source[f[4]] === 'MEASURED');
  const card = el('section', { class: 'step' + (open.has(s.id) ? ' open' : '') + (done ? ' done' : ''), 'data-step': s.id });
  const head = el('header', {}, el('span', { class: 'num', text: done ? '✓' : String(n) }), el('b', { text: t(k + '.title') }), STEP_MOTION[s.id] ? motionBadge(STEP_MOTION[s.id]) : null, s.id === 'drive' || s.id === 'spin' ? el('span', { class: 'pill', text: t('ms.repeat_badge') }) : null, el('span', { class: 'spacer' }),
    stepValue(s), done ? el('span', { class: 'pill ok', text: t('ms.measured') }) : null);
  head.addEventListener('click', () => { open.has(s.id) ? open.delete(s.id) : open.add(s.id); card.classList.toggle('open'); });
  const body = el('div', { class: 'body' });
  body.append(el('dl', {}, el('dt', { text: t('ms.what') }), el('dd', { text: t(k + '.what') }), el('dt', { text: t('ms.why') }), el('dd', { text: t(k + '.why') }),
    el('dt', { text: t('ms.how') }), el('dd', { text: t(k + '.how') })));
  if (s.id === 'drive' || s.id === 'spin') body.prepend(el('p', { class: 'notice repeat-note', text: t('ms.repeat') }));
  if (STEP_MOTION[s.id] === 'floor' && link.mode !== 'ble') {
    // this step drives: propose the wireless link first (the student may still go on with the cable: their call)
    const b = el('button', { class: 'primary', text: t('ms.connect_ble') });
    b.addEventListener('click', async () => { try { if (link.connected) await link.disconnect(); await link.connectBle(); } catch (e) { if (e && e.name !== 'NotFoundError') toast(t('ms.conn_err') + ' ' + (e.message || e), 'bad'); } open.add(s.id); conns.refresh(); });
    if (!bleSupported()) b.disabled = true;
    body.append(el('div', { class: 'usb-note stack' }, el('b', { text: t('ms.floor_first') }), el('span', { text: t('cmd.m_floor_h') }), el('div', { class: 'row' }, b)));
  }
  const media = stepMedia(s.id, { n: reps[s.id] || 1, label: t(k + '.title'), turnWord: t(s.id === 'spin' ? 'ms.rep.spin_word' : 'ms.rep.turn_word'), videoWord: t('ms.video') });
  if (media) body.append(media);
  if (s.id === 'step') body.append(el('p', { class: 'notice', text: t('ms.step.target', { v: stepTarget(), max: R.motor.max_speed_mps }) }));
  if (s.id === 'drive') {
    const inp = el('input', { type: 'number', min: P.DRIVE_M.min, step: 0.5, value: driveM, class: 'reps-input' });
    inp.addEventListener('change', () => { driveM = P.clampDist(inp.value); open.add(s.id); render(); });
    body.append(el('label', { class: 'field reps' }, el('span', { text: t('ms.drive.choose') }), inp), el('p', { class: 'muted', text: t('ms.drive.why_long') }));
  }
  if (reps[s.id] !== undefined) {
    const R0 = P.REPS[s.id];
    const inp = el('input', { type: 'number', min: R0.min, step: 1, value: reps[s.id], class: 'reps-input' });
    inp.addEventListener('change', () => { reps[s.id] = P.clampReps(inp.value, R0); open.add(s.id); render(); });
    body.append(el('label', { class: 'field reps' }, el('span', { text: t('ms.rep.choose_' + s.id) }), inp),
      el('p', { class: 'muted', text: t('ms.rep.why') }));
  }
  if (s.physical) {
    body.append(el('p', { text: t('ms.physical.p') }), el('a', { class: 'btn', href: 'builder.html', text: t('ms.physical.btn') }));
    card.append(head, body); return card;
  }
  const out = el('div', { class: 'stack' });
  const manual = $('#manual').checked || !link.connected || blocked;
  if (blocked) body.append(el('p', { class: 'notice warn', text: t('ms.needs_enc') }));
  if (!blocked && hw.encoder.type === 'single' && (s.id === 'ticks' || s.id === 'spin')) body.append(el('p', { class: 'notice', text: t('ms.note_single') }));
  if (!blocked && isLowRes(hw, sketchTicks(R, hw)) && (s.id === 'ff' || s.id === 'step' || s.id === 'maxspeed')) body.append(el('p', { class: 'notice', text: t('ms.note_lowres') }));
  const startBtn = el('button', { class: 'primary', text: t('ms.start'), disabled: !link.connected || blocked ? true : null });
  const ui = makeUI(out, s);
  startBtn.addEventListener('click', async () => {
    startBtn.disabled = true; out.innerHTML = '';
    try { await s.run(ui); } catch (e) { out.append(el('p', { class: 'notice bad', text: t('ms.failed') + ' ' + e.message })); }
    startBtn.disabled = false;
  });
  if (!blocked) body.append(el('div', { class: 'row' }, startBtn, link.connected ? null : el('span', { class: 'muted', text: t('ms.connect_first') })), out);
  if (manual) {
    const man = el('div', { class: 'card stack' }, el('b', { text: t('ms.type_h') }));
    for (const [lab, get, set, unit, path] of s.fields) {
      const inp = el('input', { type: 'number', step: 'any', value: get() });
      man.append(el('label', { class: 'field' }, el('span', { text: (lab.startsWith('ms.') ? t(lab) : lab) + (unit ? ` (${unit})` : '') }), inp));
      inp.addEventListener('change', () => { const v = parseFloat(inp.value); if (Number.isFinite(v)) { set(v); R.source[path] = 'MEASURED'; saveRobot(R); measurementDone(() => R, s.id); } });
    }
    if (s.id === 'ticks' || s.id === 'spin') man.append(calcBox(s.id, man));
    man.append(el('small', { class: 'muted', text: t('ms.type_note') }));
    body.append(man);
  }
  if (s.fields) body.append(histBox(s));
  card.append(head, body);
  return card;
}
/** manual mode: compute the value from N repetitions (total ticks over N turns, or counted turns of N spins) */
function calcBox(id, man) {
  const num = (v) => el('input', { type: 'number', step: 'any', value: v });
  const res = el('p', { class: 'mono' });
  const box = el('details', { class: 'calc' }, el('summary', { text: t('ms.calc.h_' + id) }));
  const target = () => man.querySelector('input');
  const put = (v) => { const i = target(); i.value = v; i.dispatchEvent(new Event('change')); };
  if (id === 'ticks') {
    const n = num(reps.ticks), l = num(''), r = num('');
    const go = () => {
      const v = P.ticksFromTotals(+l.value, +r.value, P.clampReps(n.value, P.REPS.ticks));
      if (!v || !(+l.value > 0) || !(+r.value > 0)) { res.textContent = ''; return; }
      const c = P.sanity('ticks', v, R);
      res.textContent = t('ms.calc.ticks_res', { n: v.n, l: fmt(v.left, 1), r: fmt(v.right, 1), v: fmt(v.ticks, 1) }) + (c ? '  ⚠ ' + t(c[1], c[2]) : '');
      res.dataset.v = v.ticks.toFixed(2);
    };
    for (const i of [n, l, r]) i.addEventListener('input', go);
    box.append(el('label', { class: 'field' }, el('span', { text: t('ms.calc.turns') }), n), el('label', { class: 'field' }, el('span', { text: t('ms.calc.total_l') }), l),
      el('label', { class: 'field' }, el('span', { text: t('ms.calc.total_r') }), r));
  } else {
    const tw = num(R.wheels.track_effective_mm || R.wheels.track_mm), n = num(reps.spin), real = num('');
    const go = () => {
      const v = P.trackFromSpin(+tw.value, +n.value, +real.value);
      if (!v) { res.textContent = ''; return; }
      const warn = P.turnsPlausible(+real.value, +n.value) ? '' : '  ⚠ ' + t('ms.spin.implausible', { r: real.value, n: n.value });
      res.textContent = t('ms.calc.spin_res', { v: fmt(v.track_m, 1), e: fmt(v.perTurnErrPct, 2) }) + warn;
      res.dataset.v = v.track_m.toFixed(1);
    };
    for (const i of [tw, n, real]) i.addEventListener('input', go);
    box.append(el('label', { class: 'field' }, el('span', { text: t('ms.calc.track_used') }), tw), el('label', { class: 'field' }, el('span', { text: t('ms.calc.spins_cmd') }), n),
      el('label', { class: 'field' }, el('span', { text: t('ms.calc.spins_real') }), real));
  }
  box.append(res, el('button', { type: 'button', text: t('ms.calc.use'), onclick: () => { if (res.dataset.v) put(res.dataset.v); } }));
  return box;
}
// ---- every result of a step stays in its list; one of them is the current value ----
function isCurrent(s, e) { return Object.keys(e.vals).length > 0 && s.fields.every((f) => !(f[4] in e.vals) || Math.abs(f[1]() - e.vals[f[4]]) <= 1e-9 * Math.max(1, Math.abs(e.vals[f[4]]))); }
/** "8291.6 ticks" in the step header: the value in use now (N/A if not set yet) */
function stepValue(s) {
  if (!s.fields || !s.fields.length) return null;
  const txt = s.fields.slice(0, 2).map(([lab, get, , unit, path]) => (isSet(R, path) ? `${fmt(get(), 4)}${unit ? ' ' + unit : ''}` : 'N/A')).join(' · ');
  return el('span', { class: 'step-val' + (txt.includes('N/A') ? ' unset' : ''), text: txt });
}
function chooseEntry(s, e) {
  for (const f of s.fields) if (f[4] in e.vals) f[2](e.vals[f[4]]);
  const i = STEPS.indexOf(s), next = STEPS.slice(i + 1).find((x) => !x.physical && isVisibleStep(x));
  if (s.id === 'drive' || s.id === 'spin' || !next) open.add(s.id);   // repeat until right: stay
  else { open.delete(s.id); open.add(next.id); goTo = next.id; }
  save(e.paths);   // = the robot's value now: saved in the browser, in the robot file, and sent to the robot (SET)
}
let goTo = '';   // after render: scroll to this step
function isVisibleStep(x) { const enc = R.hardware && R.hardware.encoder && R.hardware.encoder.type !== 'none'; return !(x.noEncOnly && enc); }
const histEls = {};
function histBox(s) {
  const list = (R.history && R.history[s.id]) || [];
  const box = el('div', { class: 'hist' });
  if (list.length) {
    box.append(el('h4', { text: t('ms.hist_h', { n: list.length }) }));
    for (const e of [...list].reverse()) {
      const cur = isCurrent(s, e);
      const when = new Date(e.t).toLocaleString([], { month: 'short', day: 'numeric', hour: '2-digit', minute: '2-digit' });
      box.append(el('div', { class: 'hist-row' + (cur ? ' current' : '') + (e.bad ? ' bad' : '') },
        el('span', { class: 'muted', text: when }),
        el('span', { class: 'hist-vals', text: e.rows.map(([a, b]) => `${a}: ${b}`).join(' · ') }),
        cur ? el('b', { class: 'hist-cur', text: '● ' + t('ms.current') }) : el('button', { class: 'small', text: t('ms.choose'), onclick: () => chooseEntry(s, e) })));
    }
  }
  histEls[s.id] = box;
  return box;
}
function refreshHist(s) { const old = histEls[s.id]; if (old && old.isConnected) old.replaceWith(histBox(s)); }
function makeUI(out, s) {
  let resolveAns = null;
  return {
    ask(text, btn) {
      out.querySelectorAll('.ask').forEach((e) => e.remove());
      out.append(el('div', { class: 'ask stack' }, el('p', { class: 'notice', text }), el('button', { class: 'primary', text: btn, onclick: (ev) => { ev.target.disabled = true; if (resolveAns) resolveAns(); } })));
    },
    answered() { return new Promise((r) => { resolveAns = r; }); },
    /** any element into the step's output */
    append(node) { out.append(node); return node; },
    /** a row of extra buttons under the current question: [[label, onclick, class], ...] */
    controls(list) {
      const q = out.querySelector('.ask');
      (q || out).append(el('div', { class: 'row' }, ...list.map(([label, fn, cls]) => el('button', { class: cls || '', text: label, onclick: fn }))));
    },
    askNumber(text, unit) {
      return new Promise((res) => {
        const inp = el('input', { type: 'number', step: 'any' });
        out.append(el('p', { class: 'notice', text }), el('div', { class: 'row' }, inp, el('span', { text: unit }), el('button', { class: 'primary', text: t('ms.ok'), onclick: () => { const v = parseFloat(inp.value); if (Number.isFinite(v)) res(v); } })));
      });
    },
    warn(text) { out.append(el('p', { class: 'notice warn', text })); },
    /** a table that fills row by row (one row per repetition) */
    repTable(heads) {
      const tb = el('table', { class: 'reps-table' }, el('tr', {}, ...heads.map((h) => el('th', { text: t(h) }))));
      out.append(tb);
      return { add: (cells) => tb.append(el('tr', {}, ...cells.map((c) => el('td', { class: 'num', text: String(c) })))) };
    },
    progress(f) { let b = out.querySelector('.progress'); if (!b) { b = el('div', { class: 'progress' }, el('div')); out.append(b); } b.firstChild.style.width = (100 * f) + '%'; },
    result(v, check, rows, apply) {
      const c = check ? P.sanity(check, v, R) : null;
      out.append(el('table', {}, ...rows.map(([lab, val, unit]) => el('tr', {}, el('th', { text: lab.startsWith('ms.') ? t(lab) : lab }), el('td', { class: 'num', text: typeof val === 'string' ? val : `${fmt(val, 4)} ${unit || ''}` })))));
      if (c) out.append(el('p', { class: 'notice ' + (c[0] === 'bad' ? 'bad' : 'warn'), text: t(c[1], c[2]) }));
      else out.append(el('p', { class: 'pill ok', text: t('ms.plausible') }));
      // what this result would set (run apply() with save() recording, then put the old values back)
      const before = s.fields.map((f) => f[1]());
      capturing = [];
      try { apply(); } finally { /* below */ }
      const paths = capturing; capturing = null;
      const vals = {}; s.fields.forEach((f, i) => { if (paths.includes(f[4])) vals[f[4]] = f[1](); f[2](before[i]); });
      const entry = { t: Date.now(), rows: rows.map(([lab, val, unit]) => [lab.startsWith('ms.') ? t(lab) : lab, typeof val === 'string' ? val : `${fmt(val, 4)} ${unit || ''}`.trim()]), vals, paths, bad: !!(c && c[0] === 'bad') };
      R.history = R.history || {};
      (R.history[s.id] = R.history[s.id] || []).push(entry);
      if (R.history[s.id].length > 30) R.history[s.id].shift();
      saveRobot(R);
      out.append(el('button', { class: 'primary', text: t('ms.choose'), onclick: () => chooseEntry(s, entry) }));
      refreshHist(s);
    },
  };
}
ready = true;
render();
const goStep = (id) => { if (!id) return; open.add(id); render(); setTimeout(() => { const c = document.querySelector(`[data-step="${CSS.escape(id)}"]`); if (c) c.scrollIntoView({ block: 'start' }); }, 150); };
if (wanted) goStep(wanted);
window.addEventListener('hashchange', () => goStep(stepOf()));
// values typed on the other tabs: use them (the steps re-read the robot when they draw)
window.addEventListener('robot-changed', (e) => { if (e.detail !== R) { R = loadRobot(); render(); } });   // e.g. a robot file loaded on another tab
