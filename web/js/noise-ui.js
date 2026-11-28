// noise-ui.js - "Advanced: noise" (sensor / encoder noise, a weaker wheel, delay), shared by Train PID and the
// Playground. Saved in this browser (rt.env noise), so the noise you train with is the noise you test with.
import { el, t, slider, toggle } from './common.js';
import { loadEnv, saveEnv } from './corridor.js';

/** fills `box` with the noise sliders; onChange(noise) after every change */
export function noiseBox(box, onChange) {
  const env = loadEnv(), nz = env.noise;
  const changed = () => { const e = loadEnv(); e.noise = { ...nz }; saveEnv(e); onChange && onChange({ ...nz }); };
  const det = el('details', { class: 'noise-box' }, el('summary', { text: t('noise.adv_h') }),
    el('p', { class: 'muted small-note', text: t('noise.adv_p') }),
    slider({ key: 'noise.global', unit: '×', min: 0, max: 3, step: 0.1, value: nz.global, onInput: (v) => { nz.global = v; changed(); }, hint: t('noise.global_hint') }),
    slider({ key: 'noise.sensor', unit: '×', min: 0, max: 5, step: 0.1, value: nz.sensor, onInput: (v) => { nz.sensor = v; changed(); } }),
    slider({ key: 'noise.encoder', unit: '×', min: 0, max: 5, step: 0.1, value: nz.encoder, onInput: (v) => { nz.encoder = v; changed(); } }),
    slider({ key: 'noise.mismatch', unit: '%', min: -15, max: 15, step: 0.5, value: nz.mismatch_pct, onInput: (v) => { nz.mismatch_pct = v; changed(); }, hint: t('noise.mismatch_hint') }),
    slider({ key: 'noise.delay', unit: 'ms', min: 0, max: 300, step: 5, value: nz.delay_ms, onInput: (v) => { nz.delay_ms = v; changed(); }, hint: t('noise.delay_hint') }),
    toggle({ key: 'noise.angle_bias', value: nz.angle_bias, onChange: (v) => { nz.angle_bias = v; changed(); } }));
  box.append(det);
}
