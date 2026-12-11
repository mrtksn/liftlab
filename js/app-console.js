'use strict';

(() => {
  const embedded = (() => {
    try { return window.parent !== window && window.parent.liftlabConsole; } catch { return null; }
  })();
  const levels = { info: 'Info', warning: 'Warning', error: 'Error' };
  const changes = new EventTarget();
  const entries = { info: [], warning: [], error: [] };
  let nextId = 0, unread = 0, pending = false;
  const notify = () => {
    if (pending) return;
    pending = true;
    setTimeout(() => { pending = false; changes.dispatchEvent(new Event('change')); }, 100);
  };
  const history = window.liftlabConsole = embedded || {
    changes,
    write(level, source, text, context = {}) {
      if (!Object.hasOwn(levels, level) || !text) return;
      const rows = entries[level], time = Date.now(), { file, line, step, detail } = context;
      text = String(text).slice(0, 4000);
      const last = rows.at(-1);
      if (last && time - last.time < 1000 && last.source === source && last.text === text &&
          last.file === file && last.line === line && last.detail === detail) {
        last.repeat++;
        last.time = time;
      } else {
        rows.push({ id: ++nextId, time, level, source, text, file, line, step, detail, repeat: 1 });
        if (rows.length > (level === 'info' ? 500 : 250)) rows.shift();
        if (level === 'error') unread++;
      }
      notify();
    },
    runtime(source, text, context) {
      const level = /^(error:|halted:|not running: the program failed|stopped: |rejected|the new program was rejected|panic: (?!from the IDE))/.test(text) ? 'error' : 'info';
      this.write(level, source, text, context);
    },
    rows: () => Object.values(entries).flat().sort((a, b) => a.id - b.id),
    get unread() { return unread; },
    acknowledge() { if (unread) { unread = 0; notify(); } },
    clear() {
      for (const rows of Object.values(entries)) rows.length = 0;
      unread = 0;
      notify();
    },
  };

  const source = location.pathname.endsWith('/fc-ide.html') ? 'FC lab' : 'LiftLab';
  const valueText = value => {
    if (value instanceof Error) return value.toString();
    if (typeof value === 'string') return value;
    try { return JSON.stringify(value) ?? String(value); } catch { return Object.prototype.toString.call(value); }
  };
  for (const [method, level] of Object.entries({ log: 'info', info: 'info', warn: 'warning', error: 'error' })) {
    const native = console[method].bind(console);
    console[method] = (...args) => {
      native(...args);
      const error = args.find(arg => arg instanceof Error);
      history.write(level, source, args.map(valueText).join(' '), { detail: error?.stack?.slice(0, 4000) });
    };
  }
  window.addEventListener('error', event => {
    if (event instanceof ErrorEvent) {
      history.write('error', source, event.message, {
        file: event.filename, line: event.lineno,
        detail: event.error?.stack?.slice(0, 4000) || (event.colno ? `Column ${event.colno}` : ''),
      });
    } else if (event.target.matches?.('script[src], link[rel="stylesheet"]')) {
      history.write('error', source, 'Could not load a script or stylesheet.', { file: event.target.src || event.target.href });
    }
  }, true);
  window.addEventListener('unhandledrejection', event => {
    history.write('error', source, `Unhandled promise rejection: ${valueText(event.reason)}`, { detail: event.reason?.stack?.slice(0, 4000) });
  });

  function mount() {
    const button = document.querySelector('[data-console-open]');
    const badge = document.querySelector('[data-console-badge]');
    const list = document.querySelector('[data-console-list]');
    const filter = document.querySelector('[data-console-filter]');
    const type = document.querySelector('[data-console-level]');
    const hold = document.querySelector('[data-console-hold]');
    const clear = document.querySelector('[data-console-clear]');
    const dialog = list.closest('dialog');
    let dirty = true;
    const label = (tag, text, css) => {
      const node = document.createElement(tag);
      node.textContent = text;
      if (css) node.className = css;
      return node;
    };
    const render = () => {
      const count = history.unread;
      badge.hidden = !count;
      badge.textContent = count > 99 ? '99+' : count || '';
      button.setAttribute('aria-label', count ? `Console, ${count} unread ${count === 1 ? 'error' : 'errors'}` : 'Console');
      if (!dirty || hold.getAttribute('aria-pressed') === 'true' || !list.getClientRects().length) return;
      dirty = false;
      const stick = list.scrollTop + list.clientHeight >= list.scrollHeight - 12;
      const query = filter.value.trim().toLowerCase();
      const rows = history.rows().filter(row =>
        (!type.value || row.level === type.value) &&
        (!query || [row.source, row.text, row.file, row.detail].some(value => value && value.toLowerCase().includes(query)))
      ).slice(-400);
      const body = document.createDocumentFragment();
      for (const row of rows) {
        const item = label('div', '', 'app-console-row');
        item.dataset.level = row.level;
        const meta = label('div', '', 'app-console-meta');
        meta.append(label('time', new Date(row.time).toLocaleTimeString()), label('strong', levels[row.level], 'app-console-level'), label('span', row.source));
        if (row.step != null) meta.append(label('span', `Loop #${row.step}`));
        if (row.repeat > 1) meta.append(label('span', `×${row.repeat}`));
        item.append(meta, label('div', row.text));
        if (row.file) {
          const location = row.file + (row.line ? `:${row.line}` : '');
          const go = window.fcIde?.goTo;
          if (go && row.line && /^(FC lab compiler|Simulator compiler|Bench program|Simulator program|Drone program|Pi program|Simulated Pi program)$/.test(row.source)) {
            const link = label('button', location, 'app-console-location');
            link.type = 'button';
            link.addEventListener('click', () => go(row.file, row.line));
            item.append(link);
          } else item.append(label('div', location, 'app-console-location'));
        }
        if (row.detail) {
          const details = label('details', '');
          details.append(label('summary', 'Details'), label('pre', row.detail));
          // Keep the entry readable during incoming telemetry.
          details.open = list.querySelector(`[data-entry="${row.id}"] details`)?.open || false;
          item.append(details);
        }
        item.dataset.entry = row.id;
        body.append(item);
      }
      if (!rows.length) body.append(label('p', query || type.value ? 'No matching messages.' : 'No messages yet.', 'app-console-empty'));
      list.replaceChildren(body);
      if (stick) list.scrollTop = list.scrollHeight;
    };
    const refresh = () => { dirty = true; render(); };
    const subscription = new AbortController();
    history.changes.addEventListener('change', refresh, { signal: subscription.signal });
    window.addEventListener('pagehide', event => { if (!event.persisted) subscription.abort(); });
    filter.addEventListener('input', refresh);
    type.addEventListener('change', refresh);
    hold.addEventListener('click', () => {
      const paused = hold.getAttribute('aria-pressed') !== 'true';
      hold.setAttribute('aria-pressed', String(paused));
      hold.textContent = paused ? 'Resume' : 'Hold';
      render();
    });
    clear.addEventListener('click', () => {
      history.clear();
      if (hold.getAttribute('aria-pressed') === 'true') hold.click();
      refresh();
    });
    button.addEventListener('click', () => {
      if (history.unread) {
        type.value = 'error';
        filter.value = '';
      }
      if (dialog && !dialog.open) dialog.showModal();
      history.acknowledge();
      refresh();
    });
    dialog?.addEventListener('keydown', event => {
      if (event.key === 'Escape') {
        event.preventDefault();
        dialog.close();
      }
    });
    render();
  }
  document.addEventListener('DOMContentLoaded', mount);
})();
