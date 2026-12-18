// The design system holds: the stylesheets take their colours, type and shape from css/tokens.css, every token they
// name exists, and tools/components.html shows every component of css/components.css. docs/ui-design-system.md
const fs = require('fs'), path = require('path'), root = path.join(__dirname, '..');
const read = f => fs.readFileSync(path.join(root, f), 'utf8'), ls = (d, e) => fs.readdirSync(path.join(root, d)).filter(f => f.endsWith(e)).map(f => `${d}/${f}`);
const bad = [], bare = s => s.replace(/\/\*[\s\S]*?\*\//g, c => c.replace(/[^\n]/g, ' '));
const tokens = bare(read('css/tokens.css')), sheets = [...ls('css', '.css'), ...ls('css/pages', '.css'), 'survey/ui.css'].filter(f => f !== 'css/tokens.css');

// 1. no literals: a colour, a size of type, a corner, a shadow, a typeface is a token's
const RULES = [
  [/#[0-9a-f]{3,8}\b|\brgba?\(|\bhsla?\(/i, 'a colour', /^(?!--)/],
  [/\b(white|black)\b/, 'a colour', /^(color|background|background-color|fill|stroke|border.*|outline)$/],
  [/[\d.]+px/, 'a type size (--text-*)', /^(font|font-size)$/],
  [/[\d.]+(px|%)/, 'a corner (--radius-*)', /radius$/],
  [/\b[5-9]00\b/, '--weight-strong', /^(font|font-weight)$/],
  [/^(?!var\(|inherit)/, 'a typeface (--f-*)', /^font-family$/],
  [/uppercase/, 'no capitals: sentence case', /^text-transform$/],
  [/^(?!var\(|none)(?!.*(inset|0 0 0 )).*px/, 'a shadow (--shadow-pop)', /^box-shadow$/],
];
for (const f of sheets) {
  const css = bare(read(f));
  for (const m of css.matchAll(/\{([^{}]*)\}/g)) for (const d of m[1].split(/;(?![^(]*\))/)) {
    const i = d.indexOf(':'); if (i < 0) continue;
    const prop = d.slice(0, i).trim(), value = d.slice(i + 1).trim();
    for (const [re, what, where] of RULES) if (where.test(prop) && re.test(value)) bad.push(`${f}:${css.slice(0, m.index + m[0].indexOf(d) + i).split('\n').length} ${prop}: ${value} → ${what}`);
  }
}

// 2. every token named is one: defined in a stylesheet, or set by a script or an element
const code = [...ls('js', '.js'), ...ls('survey', '.js'), 'index.html', 'fc-ide.html', 'survey/index.html', 'tools/components.html'];
const all = [...sheets, ...code].map(f => [f, read(f)]), defined = new Set();
for (const [, t] of [['', tokens], ...all]) for (const m of t.matchAll(/(--[a-z][\w-]*)\s*['"]?\s*[:,\]]/g)) defined.add(m[1]);
for (const [f, t] of all) for (const m of t.matchAll(/var\((--[a-z][\w-]*)\)/g)) if (!defined.has(m[1])) bad.push(`${f}: ${m[1]} is no token`);
const names = k => new Set([...tokens.matchAll(new RegExp(`--palette-([\\w-]+)-${k}:`, 'g'))].map(m => m[1])), light = names('light'), dark = names('dark');
for (const n of light) if (!dark.has(n)) bad.push(`css/tokens.css: ${n} has no dark`);
for (const n of dark) if (!light.has(n)) bad.push(`css/tokens.css: ${n} has no light`);

// 3. the gallery shows every component
const gallery = new Set(read('tools/components.html').match(/[\w-]+/g)), STATES = new Set(['left', 'armed', 'busy', 'alert', 'pending', 'dirty', 'on', 'app-build', 'srcs', 'kbd', 'board-name', 'design-title']);
for (const m of bare(read('css/components.css')).replace(/\{[^{}]*\}/g, '{}').matchAll(/\.([a-z][\w-]*)/g)) if (!gallery.has(m[1]) && !STATES.has(m[1])) { bad.push(`tools/components.html doesn't show .${m[1]}`); STATES.add(m[1]); }

if (bad.length) { console.error([...new Set(bad)].join('\n')); console.error(`${bad.length} to fix`); process.exit(1); }
console.log(`design tokens: ${sheets.length} stylesheets hold to ${light.size} colours; every component is in the gallery`);
