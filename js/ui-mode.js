'use strict';
// The layout: Phone (a one-line header, buttons of its own on the view, no Keys, a lean view) or Full. Auto picks Phone
// while the view is taller than it is wide, or 640 px wide or less, and follows the window as it turns or is resized. What
// you pick in Settings is kept, and each layout keeps its own buttons and its own choice of what the view draws.
// Loaded in the page's head, before anything is drawn, so nothing moves as the page opens; the rest is in ui.js.
const UIMODE_LS = 'drone-force-bench-ui';
let uiPref = 'auto'; try { const m = localStorage.getItem(UIMODE_LS); if (m === 'phone' || m === 'full') uiPref = m; } catch (e) {}
const autoPhone = () => window.innerHeight > window.innerWidth || window.innerWidth <= 640;
const phoneMode = () => uiPref === 'phone' || (uiPref === 'auto' && autoPhone());
document.documentElement.classList.toggle('phone', phoneMode());
