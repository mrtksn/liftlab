#!/usr/bin/env node
'use strict';
// What LiftLab says to the person: every button and place a message names is there (press X, Computers → X), and the words
// that only its code knows stay in the code.   node tools/test_ui_words.js
const fs = require('fs'), path = require('path'), root = path.join(__dirname, '..');
const pages = ['index.html', 'fc-ide.html'], scripts = fs.readdirSync(path.join(root, 'js')).filter(f => f.endsWith('.js')).map(f => 'js/' + f);
let fails = 0; const CHECK = (ok, what) => { if (!ok) { fails++; console.log('  FAIL ' + what); } };
// The string literals of a script, with their lines: comments and regular expressions left out (good enough for these files)
function strings(src) {
  const out = []; let i = 0, line = 1, last = '';
  const inTpl = [];   // the { depth of each open ${ }
  const tpl = () => { let s = ''; const at = line; for (; i < src.length; i++) { const c = src[i]; if (c === '\n') line++; if (c === '\\') { s += src[++i]; continue; } if (c === '`') { i++; break; } if (c === '$' && src[i + 1] === '{') { i += 2; inTpl.push(0); s += '\u0001'; out.push([at, s]); return; } s += c; } out.push([at, s]); last = 'x'; };
  while (i < src.length) {
    const c = src[i], n = src[i + 1];
    if (c === '\n') { line++; i++; } else if (/\s/.test(c)) i++;
    else if (c === '/' && n === '/') { while (i < src.length && src[i] !== '\n') i++; }
    else if (c === '/' && n === '*') { const e = src.indexOf('*/', i + 2); line += src.slice(i, e).split('\n').length - 1; i = e + 2; }
    else if (c === '/' && !/[\w)\]$]/.test(last)) { let cls = false; for (i++; i < src.length; i++) { const d = src[i]; if (d === '\\') i++; else if (d === '[') cls = true; else if (d === ']') cls = false; else if ((d === '/' && !cls) || d === '\n') break; } i++; last = 'x'; }
    else if (c === "'" || c === '"') { let s = ''; for (i++; src[i] !== c && i < src.length; i++) s += src[i] === '\\' ? src[++i] : src[i]; i++; out.push([line, s]); last = 'x'; }
    else if (c === '`') { i++; tpl(); }
    else if (c === '{') { if (inTpl.length) inTpl[inTpl.length - 1]++; last = c; i++; }
    else if (c === '}') { if (inTpl.length && inTpl[inTpl.length - 1] === 0) { inTpl.pop(); i++; tpl(); } else { if (inTpl.length) inTpl[inTpl.length - 1]--; last = c; i++; } }
    else { last = /[A-Za-z_$0-9]/.test(c) ? (() => { const m = /^[\w$]+/.exec(src.slice(i))[0]; i += m.length - 1; return /^(return|typeof|case|in|of)$/.test(m) ? '(' : 'x'; })() : c; i++; }
  }
  return out;
}
const said = [], html = {};
for (const f of pages) { html[f] = fs.readFileSync(path.join(root, f), 'utf8').replace(/<!--[\s\S]*?-->/g, m => m.replace(/[^\n]/g, ' ')); html[f].split('\n').forEach((l, k) => said.push([f, k + 1, l.replace(/<(script|link)[^>]*>/g, '')])); }
for (const f of scripts) for (const [l, s] of strings(fs.readFileSync(path.join(root, f), 'utf8'))) said.push([f, l, s]);
// The programs' own controls count too (a message may name Arm)
const progs = fs.readdirSync(path.join(root, 'defaults/programs')).map(f => JSON.parse(JSON.parse(fs.readFileSync(path.join(root, 'defaults/programs', f), 'utf8')).panel));
const norm = s => s.replace(/&amp;/g, '&').replace(/[….…:]+$/, '').replace(/\s+/g, ' ').trim().toLowerCase();
const labels = new Set([...progs.flatMap(p => [...p.knobs.map(k => k.label || k.name), ...(p.tags || []).map(t => t.name)]), ...said.filter(x => x[0].startsWith('js/')).map(x => x[2].split('\u0001')[0]),
  ...pages.flatMap(f => [...html[f].matchAll(/>([^<>]+)</g)].map(m => m[1])), ...pages.flatMap(f => [...html[f].matchAll(/(?:title|aria-label)="([^"]+)"/g)].map(m => m[1]))].map(norm));
const exists = n => { const w = norm(n).split(' '); for (let k = w.length; k > 0; k--) if (labels.has(w.slice(0, k).join(' '))) return true; return false; };
CHECK(labels.size > 500 && !exists('Frobnicate') && exists('Run'), 'the labels are found');
let named = 0;
for (const [f, l, s] of said) {
  for (const m of s.matchAll(/\b[Pp]ress(?: the)? ([A-Z][A-Za-z]*(?: [a-z]+){0,3})/g)) { if (/^(Esc|Enter|Space|Return|Shift|Ctrl|Cmd|H|G)\b/.test(m[1])) continue; named++; CHECK(exists(m[1]), `${f}:${l}: "press ${m[1]}": there is no such button`); }
  for (const m of s.matchAll(/([A-Z][A-Za-z]*(?: [a-z]+)?) → ([A-Z][A-Za-z]*(?: [A-Za-z]+){0,2})/g)) { if (/raspi|Performance|Overlay/.test(s)) continue; named++; CHECK(exists(m[1]) && exists(m[2]), `${f}:${l}: "${m[0]}": there is no such place`); }
}
CHECK(named > 30, `names looked up: ${named}`);
// Words of the code, and names things had before
const CODE = [[/\bdfb_pi\b/, 'the Pi\'s software', /<code>|`|bin\/|--probe|printf|lab_tap|\.[ch]\b/], [/panick/i, 'stopped', /^still panicked|^cleared/], [/flight core/i, 'flight control'], [/FC IDE/, 'FC lab'], [/lab port/i, 'a UDP port'],
  [/[Dd]eploy the Pi/, 'update the Pi\'s software'], [/Upload settings|Send this design|Send to drone|Run on bench/, 'Send wiring, Send changes', /^(Upload settings)$/], [/runtime firmware|the runtime's/, 'the ESP32\'s software'], [/stop pulse until/, 'stopped until']];
for (const [f, l, s] of said) for (const [re, better, but] of CODE) if (re.test(s) && !(but && but.test(s)) && !/^js\/(agent|laws)/.test(f)) CHECK(false, `${f}:${l}: "${re.exec(s)[0]}" is the code's word (${better}): ${s.slice(0, 90)}`);
// What drones fly in is a map, everywhere: "world" is only its name in the code (ids, classes, saved data)
for (const f of ['survey/index.html', 'survey/app.js', 'survey/graph.js', 'survey/ui.js']) { const src = fs.readFileSync(path.join(root, f), 'utf8'); for (const [l, s] of f.endsWith('.js') ? strings(src) : src.replace(/<!--[\s\S]*?-->/g, m => m.replace(/[^\n]/g, ' ')).split('\n').map((s, k) => [k + 1, s])) said.push([f, l, s]); }
for (const [f, l, s] of said) { const m = /(?:^|[\s>"“(])([Ww]orlds?)(?=[\s.,:;?!<”")'’]|$)/.exec(s); if (m && s.trim() !== 'world') CHECK(false, `${f}:${l}: "${m[1]}" is a map: ${s.trim().slice(Math.max(0, m.index - 40), m.index + 60)}`); }
console.log(fails ? `${fails} failed` : `ok   ${named} buttons and places named in messages, all there; none of the code's own words`);
process.exit(fails ? 1 : 0);
