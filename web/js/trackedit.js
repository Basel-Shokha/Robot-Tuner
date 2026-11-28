// trackedit.js - "Draw a track" pop-up, shared by Train PID and the Playground. Click to add corners (snapped to
// 5 cm), the corridor is drawn around the line at once. Saved to "My tracks" (tracklib.js, this browser).
import { el, t, toast } from './common.js';
import { buildTrack } from './corridor.js';
import { saveMyTrack } from './tracklib.js';
import { overlaps } from './trackset.js';

/** opens the editor; resolves with the new My-tracks id, or null when cancelled */
export function drawTrack(robot, width_mm = 250) {
  return new Promise((resolve) => {
    const AREA = [4, 3], S = 150;   // m shown, px per m
    const cv = el('canvas', { width: AREA[0] * S, height: AREA[1] * S, class: 'draw-cv' });
    let pts = [[0.3, 1.5]], closed = false;
    const name = el('input', { type: 'text', value: t('ts.draw_default_name') });
    const width = el('input', { type: 'number', min: 60, max: 1000, step: 5, value: width_mm });
    const loop = el('input', { type: 'checkbox' });
    const note = el('p', { class: 'muted small-note' });
    const g = cv.getContext('2d');
    const build = () => (pts.length >= 2 ? buildTrack(pts, (+width.value || width_mm) / 1000, 0.25, 0, 1, closed && pts.length >= 3) : null);
    const draw = () => {
      g.clearRect(0, 0, cv.width, cv.height);
      g.strokeStyle = '#e4e4de'; g.lineWidth = 1;
      for (let x = 0; x <= AREA[0]; x += 0.1) { g.beginPath(); g.moveTo(x * S, 0); g.lineTo(x * S, cv.height); g.stroke(); }
      for (let y = 0; y <= AREA[1]; y += 0.1) { g.beginPath(); g.moveTo(0, y * S); g.lineTo(cv.width, y * S); g.stroke(); }
      const b = build();
      if (b) { g.strokeStyle = '#222'; g.lineWidth = 2; g.beginPath(); const w = b.walls; for (let k = 0; k < w.length; k += 4) { g.moveTo(w[k] * S, cv.height - w[k + 1] * S); g.lineTo(w[k + 2] * S, cv.height - w[k + 3] * S); } g.stroke(); }
      g.strokeStyle = '#1b7f5a'; g.setLineDash([5, 4]); g.beginPath(); pts.forEach(([x, y], i) => (i ? g.lineTo(x * S, cv.height - y * S) : g.moveTo(x * S, cv.height - y * S))); g.stroke(); g.setLineDash([]);
      g.fillStyle = '#1b7f5a'; for (const [x, y] of pts) { g.beginPath(); g.arc(x * S, cv.height - y * S, 4, 0, 7); g.fill(); }
      const bad = b && overlaps(b, (+width.value) / 1000);
      note.textContent = pts.length < 2 ? t('ts.draw_help') : bad ? t('ts.draw_overlap') : t('ts.draw_len', { m: b.length.toFixed(2) });
      note.classList.toggle('warn', !!bad);
      save.disabled = pts.length < 2 || !!bad;
    };
    cv.addEventListener('click', (e) => {
      const r = cv.getBoundingClientRect(), x = (e.clientX - r.left) / r.width * AREA[0], y = AREA[1] - (e.clientY - r.top) / r.height * AREA[1];
      pts.push([Math.round(x * 20) / 20, Math.round(y * 20) / 20]); draw();
    });
    const save = el('button', { class: 'primary', text: t('ts.draw_save'), onclick: () => {
      const id = saveMyTrack(name.value.trim() || t('ts.draw_default_name'), { points: pts, width_mm: +width.value, radius_mm: 250, closed: closed && pts.length >= 3 });
      toast(t('ts.draw_saved'), 'ok'); dlg.close(); dlg.remove(); resolve(id);
    } });
    loop.addEventListener('change', () => { closed = loop.checked; draw(); });
    width.addEventListener('input', draw);
    const dlg = el('dialog', { class: 'cmd-dialog draw-dialog' },
      el('h3', { text: t('ts.draw_h') }), el('p', { class: 'muted', text: t('ts.draw_p') }), cv, note,
      el('div', { class: 'row' },
        el('label', { class: 'field' }, el('span', { text: t('ts.draw_name') }), name),
        el('label', { class: 'field' }, el('span', { text: t('ts.draw_width') }), width),
        el('label', { class: 'toggle' }, loop, el('span', { text: t('ts.draw_loop') }))),
      el('div', { class: 'row' },
        el('button', { text: t('ts.draw_undo'), onclick: () => { if (pts.length > 1) pts.pop(); draw(); } }),
        el('button', { text: t('ts.draw_clear'), onclick: () => { pts = [pts[0]]; draw(); } }),
        save,
        el('button', { text: t('ts.draw_cancel'), onclick: () => { dlg.close(); dlg.remove(); resolve(null); } })));
    dlg.addEventListener('cancel', () => { dlg.remove(); resolve(null); });
    document.body.append(dlg); dlg.showModal(); draw();
  });
}
