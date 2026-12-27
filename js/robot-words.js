'use strict';
// What the page calls the selected robot, and what it shows of it. One without a propeller stays on the ground: it drives,
// or stands and moves its joints. LiftLab's own words speak of a drone: ROBOT_SAYS says them of the robot there is, in the
// HTML by itself, in what code builds through robotWords(node) once it is built, or robotSays(text). Where that isn't
// enough, in the HTML: data-robot-text, data-robot-title and data-robot-label are the words, the title and the label for one
// on the ground; data-robot="fly" or "ground" is there only for such a robot. A tab's words: its "ground" (ui-shell.js).
// Words that change as it runs are asked for each time. The document's "robotkind" event tells of a change.
const robotWord = () => robotFlies() ? 'drone' : 'robot';
// (never a person's words: a name, a program, a map's)
const ROBOT_SAYS = [
  [/\b([Dd])rone(s?)\b/g, (_, d, s) => (d === 'D' ? 'Robot' : 'robot') + s],
  [/\bFlight (program|controller|code|log)/g, (_, w) => w[0].toUpperCase() + w.slice(1)], [/\bflight (program|controller|code|log)/g, '$1'],
  [/\b(starts?|start) every flight again\b/gi, '$1 everything again'], [/\bevery flight (starts|started) again\b/g, 'everything $1 again'],
  [/\bFlight physics\b/g, 'Physics'], [/\bin flight\b/g, 'while it moves'], [/\bflies\b/g, 'moves'],
  [/\bairframe\b/g, 'frame'], [/\bAirframe\b/g, 'Frame'], [/ Props off\./g, ''],
];
const robotReword = text => ROBOT_SAYS.reduce((t, [of, to]) => t.replace(of, to), text);
const robotSays = text => robotFlies() ? text : robotReword(text);

const ROBOT_TEXT = { all: [], by: new WeakMap() };   // { node, attr ('': its text), fly, ground, kept (it was there when the page opened) }; by: node → its own, by attr
const robotTextOf = e => e.attr ? e.node.getAttribute(e.attr) : e.node.nodeType === 3 ? e.node.data : e.node.textContent;
const robotTextPut = (e, t) => { if (e.attr) e.node.setAttribute(e.attr, t); else if (e.node.nodeType === 3) e.node.data = t; else e.node.textContent = t; };
// The words of root, LiftLab's own only: said of the robot there is, now and whenever that changes. (Words that code has put
// in their place since are left alone.)
function robotWords(root, kept = false) {
  if (!root) return; const now = [];
  const add = (node, attr, fly, ground) => {
    const own = ROBOT_TEXT.by.get(node), was = own?.[attr]; if (!fly || (was ? fly === was.fly || fly === was.ground : ground === fly)) return;
    if (was) { Object.assign(was, { fly, ground }); now.push(was); return; } const e = { node, attr, fly, ground, kept }; now.push(e); ROBOT_TEXT.by.set(node, { ...own, [attr]: e });
  };
  const walk = document.createTreeWalker(root, NodeFilter.SHOW_ELEMENT | NodeFilter.SHOW_TEXT, n => n.nodeType === 1 && /^(SCRIPT|STYLE|CODE|PRE|KBD|TEXTAREA)$/i.test(n.tagName) || n.parentElement?.dataset?.robotText ? NodeFilter.FILTER_REJECT : NodeFilter.FILTER_ACCEPT);
  for (let n = root; n; n = walk.nextNode()) {
    if (n.nodeType === 3) { add(n, '', n.data, robotReword(n.data)); continue; }
    if (n.nodeType !== 1) continue;
    const D = n.dataset || {}; if (D.robotText) add(n, '', n.textContent, D.robotText);
    for (const [a, own] of [['title', D.robotTitle], ['aria-label', D.robotLabel], ['placeholder', null]]) { const t = n.getAttribute(a); if (t) add(n, a, t, own || robotReword(t)); }
  }
  ROBOT_TEXT.all = [...new Set([...ROBOT_TEXT.all.filter(e => e.kept || e.node.isConnected), ...now])]; if (document.documentElement.dataset.robotKind === 'ground') robotTextShow(now, true);
}
function robotTextShow(list, ground) { for (const e of list) if (robotTextOf(e) === (ground ? e.fly : e.ground)) robotTextPut(e, ground ? e.ground : e.fly); }
// What a text is called for a drone (a card is remembered by that name, card-pins.js)
const robotOwnText = n => ROBOT_TEXT.by.get(n)?.['']?.fly ?? n.textContent;
// The selected robot may be another kind now: a part went or came, another design, another robot (ui.js updateLive)
function robotKindSync() {
  const kind = robotFlies() ? 'fly' : 'ground', H = document.documentElement, was = H.dataset.robotKind; if (was === kind) return;
  H.dataset.robotKind = kind; if (was || kind === 'ground') robotTextShow(ROBOT_TEXT.all, kind === 'ground'); UI_PANELS.say(kind);
  document.dispatchEvent(new Event('robotkind'));
}
robotWords(document.body, true);
