// simgate.js - before simulating: every REQUIRED robot value must be set (robotfile.js missingForSim). Otherwise the
// page shows what is missing, links each value to its field in the Robot builder, and the simulator stays locked.
import { el, t } from './common.js';
import { loadRobot, saveRobot } from './store.js';
import { missingForSim, fieldLink, getPath } from './robotfile.js';

/** call right after page(); returns true when the robot is ready to simulate */
export function robotReady() {
  const R = loadRobot(); R.source = R.source || {};
  const miss = missingForSim(R);
  if (!miss.length) return true;
  const main = document.querySelector('main'), head = main.querySelector('.page-head');
  for (const c of main.children) if (c !== head) { c.classList.add('gated'); c.setAttribute('inert', ''); }
  const card = el('section', { class: 'card gate', id: 'sim-gate' },
    el('h2', { text: t('gate.h') }), el('p', { text: t('gate.p', { n: miss.length }) }),
    el('a', { class: 'btn primary', href: fieldLink(miss[0]), text: t('gate.go', { name: miss[0].key }) }),
    el('ul', {}, ...miss.map((f) => { const v = getPath(R, f.path), plain = f.note ? f.note.charAt(0).toUpperCase() + f.note.slice(1) : f.key.replace(/_/g, ' ');
      return el('li', {}, el('a', { href: fieldLink(f), text: plain }), el('span', { class: 'muted', text: ` (${f.key}${f.unit ? ', ' + f.unit : ''})` }),
        typeof v === 'number' || (typeof v === 'string' && v) ? el('span', { class: 'muted', text: ' · ' + t('gate.typical', { v }) }) : null); })),
    el('div', { class: 'row' }, el('button', { type: 'button', text: t('gate.use_typical'), onclick: () => {
      for (const f of miss) { const m = /^sensors\.(\d+)\.(x_mm|y_mm|angle_deg)$/.exec(f.path); R.source[m ? `sensors.${m[1]}` : f.path] = 'TYPICAL'; }
      saveRobot(R); location.reload();
    } }), el('small', { class: 'muted', text: t('gate.typical_note') })),
    el('p', { class: 'muted', text: t('gate.file') }));
  (head || main.firstChild).after(card);
  return false;
}
