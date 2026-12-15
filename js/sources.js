'use strict';
// Where each number on the page comes from. A simulator shows things no drone can know (the true position, the true
// temperatures), things the drone's own code worked out (read straight from the boards),
// and the simulator's own analysis of the design; these tags keep them apart. Mark an element with
// data-src="sim board" and applySrcTags() puts the tags in it; srcTag()/srcDot() make them for built content.

const SRC = {
  sim: ['Simulated', 'The simulated world itself: what really happens (true position, thrust, temperatures). A real drone can\'t know this.'],
  real: ['Real drone', 'What the real drone reports over its link: its attitude, its height, its motors, and its place as far as it knows it.'],
  sensor: ['Sensor', 'What the drone\'s simulated sensors report: the truth with each sensor\'s noise, delay and limits. This is all the drone gets.'],
  board: ['On board', 'Worked out by the drone\'s own flight code, read straight from its boards, as if a cable were plugged in. Nothing here went over the radio.'],
  calc: ['Calculated', 'The simulator\'s analysis of your design. The drone never works this out.'],
  you: ['You', 'What you set or do: settings, targets, the sticks.'],
};

function srcTag(k) {
  const d = SRC[k]; if (!d) return document.createTextNode('');
  const t = document.createElement('span'); t.className = 'src src-' + k; t.title = `${d[0]}: ${d[1]}`;
  const i = document.createElement('i'); t.append(i, d[0]);
  return t;
}
function srcDot(k) {
  const d = SRC[k]; const t = document.createElement('i'); t.className = 'src-dot src-' + k;
  if (d) { t.title = `${d[0]}: ${d[1]}`; t.setAttribute('aria-label', d[0]); t.setAttribute('role', 'img'); }
  return t;
}
function srcTags(keys) {
  const s = document.createElement('span'); s.className = 'srcs';
  for (const k of keys) s.append(srcTag(k));
  return s;
}
// Tags for every element marked data-src (once each). In a section heading they go after the title.
function applySrcTags(root) {
  for (const e of (root || document).querySelectorAll('[data-src]')) {
    if (e.querySelector(':scope > .srcs')) continue;
    const tags = srcTags(e.dataset.src.split(/\s+/).filter(Boolean));
    const small = e.querySelector(':scope > small');
    if (small) e.insertBefore(tags, small); else e.append(tags);
  }
}
// The key: the tags in a line, and what each means when opened.
function srcLegend(keys) {
  const d = UI.details({class:'src-legend',title:[el('span',{class:'lbl',text:'Where it comes from'}),...keys.map(srcTag)]});
  const dl = document.createElement('dl');
  for (const k of keys) { const dt = document.createElement('dt'), dd = document.createElement('dd'); dt.append(srcTag(k)); dd.textContent = SRC[k][1]; dl.append(dt, dd); }
  d.append(dl);
  return d;
}

// The static panels: their tags, and the key at the foot of the simulator's readouts .
applySrcTags();
UI_PANELS.follow(srcLegend(['sim', 'sensor', 'board', 'calc', 'you']), { tabs: READOUT_TABS.map(t => t.key), at: 'end' });   // (with the readouts, wherever they are)
