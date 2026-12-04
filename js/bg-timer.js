'use strict';
// Timers that keep their pace in a hidden tab. A browser slows a hidden page's own timers to once a second (Chrome, after
// five minutes, to once a minute), but not a worker's: here a worker keeps the time and the page does the work when it
// says so. For what the drone needs in the background: the knobs, its heartbeat (rt_hb, half a second by default), and
// the hello that keeps the Pi's stream coming (lab_tap.h LAB_HOLD, three seconds). Where a worker can't start,
// these are setInterval's.
const bgTimer = (() => {
  const SRC = 'const T=new Map();onmessage=e=>{const[id,ms]=e.data;clearInterval(T.get(id));T.delete(id);if(ms)T.set(id,setInterval(()=>postMessage(id),ms));};';
  const jobs = new Map();   // id → { fn, ms, iv (the page's own timer, when there's no worker) }
  let w = null, next = 1;
  const own = j => { if (!j.iv) j.iv = setInterval(j.fn, j.ms); };
  try {
    w = new Worker(URL.createObjectURL(new Blob([SRC], { type: 'text/javascript' })));
    w.onmessage = e => { const j = jobs.get(e.data); if (j) j.fn(); };
    w.onerror = () => { w = null; jobs.forEach(own); };   // (it didn't start: the page's own timers, from here on)
  } catch (e) { w = null; }
  return {
    every(fn, ms) { const id = next++, j = { fn, ms, iv: 0 }; jobs.set(id, j); if (w) w.postMessage([id, ms]); else own(j); return id; },
    clear(id) { const j = jobs.get(id); if (!j) return; jobs.delete(id); clearInterval(j.iv); if (w) w.postMessage([id, 0]); },
  };
})();
