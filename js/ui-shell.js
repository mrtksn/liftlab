'use strict';
// Tab content belongs here; appearance and interactions belong to the dock (dock.js).
const EDITOR_TABS = [
  {
    key: "air",
    id: "tabAir",
    panel: "paneAir",
    label: "Airframe",
    icon: `<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><circle cx="5" cy="5" r="2.4"/><circle cx="15" cy="5" r="2.4"/><circle cx="5" cy="15" r="2.4"/><circle cx="15" cy="15" r="2.4"/><path d="M6.8 6.8l2 2m4.4-2-2 2m-4.4 4.4 2-2m4.4 2-2-2"/></svg>`,
    ground: { label: "Frame", icon: `<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><path d="M2.5 6.5h15v4.5h-15z"/><circle cx="6" cy="13.5" r="2.6"/><circle cx="14" cy="13.5" r="2.6"/></svg>` },   // (a robot that stays on the ground: robot-words.js)
  },
  {
    key: "form",
    id: "tabForm",
    panel: "paneForm",
    label: "Computers",
    icon: `<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><rect x="5" y="5" width="10" height="10" rx="1.5"/><path d="M8 2.5V5m4-2.5V5M8 15v2.5m4-2.5v2.5M2.5 8H5m-2.5 4H5m10-4h2.5M15 12h2.5"/></svg>`,
    badge: {"id": "editedCount"},
  },
  {
    key: "tuning",
    id: "tabTuning",
    panel: "paneTuning",
    label: "Tuning & calibration",
    icon: `<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><path d="M3 5h8m4 0h2M3 10h2m4 0h8M3 15h6m4 0h4"/><circle cx="13" cy="5" r="1.9"/><circle cx="7" cy="10" r="1.9"/><circle cx="11" cy="15" r="1.9"/></svg>`,
    title: "Tune the flight program (its gains, filters and constants) and calibrate the drone's sensors",
    ground: { title: "Tune its program (its gains and constants) and calibrate its sensors" },
  },
  {
    key: "navigation",
    id: "tabNavigation",
    panel: "paneNavigation",
    label: "Navigation",
    icon: '<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linejoin="round"><circle cx="10" cy="10" r="8.4"/><path d="m14 5-2.4 6.6L5 14l2.4-6.6z"/></svg>',
  },
  {
    key: "gs",
    id: "tabGs",
    panel: "paneGs",
    label: "Ground",
    icon: `<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><path d="M10 11v7M7 18h6"/><circle cx="10" cy="9" r="1.6"/><path d="M6.5 5.5a5 5 0 0 0 0 7M13.5 5.5a5 5 0 0 1 0 7M4 3a8.5 8.5 0 0 0 0 12M16 3a8.5 8.5 0 0 1 0 12"/></svg>`,
    title: "Ground station: what comes down the radio",
    "aria-label": "Ground station",
  },
  {
    key: "ai",
    id: "tabAi",
    panel: "paneAi",
    label: "AI",
    icon: `<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><path d="M10 2.5 11.6 8.4 17.5 10l-5.9 1.6L10 17.5l-1.6-5.9L2.5 10l5.9-1.6z"/></svg>`,
    title: "An AI agent that can fly, build and tune the simulated drone",
    ground: { title: "An AI agent that can drive, build and tune the simulated robot" },
    "aria-label": "AI agent",
  },
];
const READOUT_TABS = [
  {
    key: "flight",
    id: "rtab-flight",
    panel: "rpane-flight",
    label: "Flight",
    icon: `<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><path d="M2 11h3l2-5 3 9 2.5-6 1.5 2H18"/></svg>`,
    title: "What it does now: the actuators, the traces, the cargo",
    ground: { label: "Status" },
  },
  {
    key: "health",
    id: "rtab-health",
    panel: "rpane-health",
    label: "Health",
    icon: `<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><path d="M10 16.5s-6.5-3.9-6.5-8.4A3.4 3.4 0 0 1 10 6a3.4 3.4 0 0 1 6.5 2.1c0 4.5-6.5 8.4-6.5 8.4z"/></svg>`,
    title: "The parts and the sensors",
  },
  {
    key: "control",
    id: "rtab-control",
    panel: "rpane-control",
    label: "Control",
    icon: `<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><path d="M4 4v12M10 4v12M16 4v12"/><circle cx="4" cy="12" r="1.8" fill="currentColor"/><circle cx="10" cy="7" r="1.8" fill="currentColor"/><circle cx="16" cy="11" r="1.8" fill="currentColor"/></svg>`,
    title: "Fly the program: arming, moves, sticks; headroom and mass",
    ground: { title: "Its program's controls: arming, moves, sticks; what it can do, and its mass" },
  },
  {   // (the Map editor's own: one pane, in whichever view is on screen: dock.js)
    key: "environment",
    id: "rtab-environment",
    panel: "paneWorldEnvironment",
    label: "Environment",
    icon: '<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><path d="M2.5 8h9a2.3 2.3 0 1 0-2.2-3"/><path d="M2.5 11.5h12.2a2.2 2.2 0 1 1-2.1 2.9"/><path d="M2.5 15h5.5"/></svg>',
    title: "The map's wind, air, light and fields, while you fly",
    ground: { title: "The map's wind, air, light, ground and fields, while it runs" },
  },
];

// The Map editor's: the maps and what the open one is made of on the left (Map: maps.js), the selected object on the right
// (world-edit.js).
const WORLD_TABS = [
  {
    key: "world-map",
    id: "tabWorldMap",
    panel: "paneWorldMap",
    label: "Map",
    icon: '<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><path d="M2.8 5.2 7.5 3l5 2.2L17.2 3v11.8L12.5 17l-5-2.2L2.8 17z"/><path d="M7.5 3v11.8M12.5 5.2V17"/></svg>',
    title: "Your maps: open, make, save, share or delete them",
  },
  {
    key: "world-objects",
    id: "tabWorldObjects",
    panel: "paneWorldObjects",
    label: "Objects",
    icon: '<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><path d="M10 2.6 16.5 6v8L10 17.4 3.5 14V6z"/><path d="M3.5 6 10 9.5 16.5 6M10 9.5v7.9"/></svg>',
    title: "What stands on the map: your objects and the city's blocks",
  },
  {
    key: "world-environment",
    id: "tabWorldEnvironment",
    panel: "paneWorldEnvironment",
    label: "Environment",
    icon: '<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><path d="M2.5 8h9a2.3 2.3 0 1 0-2.2-3"/><path d="M2.5 11.5h12.2a2.2 2.2 0 1 1-2.1 2.9"/><path d="M2.5 15h5.5"/></svg>',
    title: "Wind, air, light, and the fields sensors read",
  },
  {
    key: "world-seeds",
    id: "tabWorldSeeds",
    panel: "paneWorldSeeds",
    label: "Seeds",
    icon: '<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><rect x="3" y="3" width="14" height="14" rx="2"/><path d="M7 7h.01M13 7h.01M10 10h.01M7 13h.01M13 13h.01" stroke-width="2.2"/></svg>',
    title: "Where everything random comes from: the city, gusts, sensor noise",
  },
];
const WORLD_OBJECT_TABS = [
  {
    key: "world-transform",
    id: "tabWorldTransform",
    panel: "paneWorldTransform",
    label: "Transform",
    icon: '<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><path d="M10 2.5v15M2.5 10h15"/><path d="M8 4.5l2-2 2 2M8 15.5l2 2 2-2M4.5 8l-2 2 2 2M15.5 8l2 2-2 2"/></svg>',
    title: "The selected object: its name, place, turn and size",
  },
  {
    key: "world-collision",
    id: "tabWorldCollision",
    panel: "paneWorldCollision",
    label: "Collision",
    icon: '<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><rect x="6" y="6" width="8" height="8"/><path d="M3 6V3h3M14 3h3v3M17 14v3h-3M6 17H3v-3"/></svg>',
    title: "What the drone bumps into and its sensors see: the selected object's solid shape",
  },
  {
    key: "world-animation",
    id: "tabWorldAnimation",
    panel: "paneWorldAnimation",
    label: "Animation",
    icon: '<svg viewBox="0 0 20 20" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><circle cx="10" cy="10" r="7.5"/><path d="M8.3 7v6l4.7-3z"/></svg>',
    title: "How the selected object moves, what starts it, and its sounds",
  },
];

// The panels beside the 3D view hold these tabs, any of them in any panel (dock.js: drag a tab to move it). The
// Simulator's start as two, the design (left) and the readouts (right), and so do the Map editor's, the map and
// the selected object. What each tab does when it shows is here.
const UI_PANELS = (() => {
  const legacy = (k, d) => { try { return localStorage.getItem(k) || d; } catch (e) { return d; } };
  let air = legacy('drone-force-bench-v1-tab', 'air'); if (air === 'sw') air = 'tuning';   // (the FC lab tab, until 2026-12-10)
  const rt = legacy('drone-force-bench-v1-rtab', 'flight');
  let sideW = {}; try { sideW = JSON.parse(localStorage.getItem('liftlab.sideW')) || {}; } catch (e) {}   // (the two panels' widths, until the dock)
  const keys = list => list.map(t => t.key), pick = (list, k) => keys(list).includes(k) ? k : list[0].key;
  return makeDock({
    work: document.querySelector('.work'), view: document.querySelector('.work > .view'),
    spaces: {
      sim: {
        key: 'liftlab.dock', newId: 'panel-', tabs: [...EDITOR_TABS, ...READOUT_TABS],
        layout: { cols: ['airframe', 'view', 'telemetry'], panels: {
          airframe: { tabs: keys(EDITOR_TABS), active: pick(EDITOR_TABS, air), w: sideW.left || null },
          telemetry: { tabs: keys(READOUT_TABS), active: pick(READOUT_TABS, rt), w: sideW.right || null },
        } },
        width: id => id === 'airframe' ? Math.min(440, Math.max(320, innerWidth - 920)) : 320,
      },
      world: {
        key: 'liftlab.dock.world', newId: 'world-panel-', tabs: [...WORLD_TABS, ...WORLD_OBJECT_TABS],
        layout: { cols: ['worldSide', 'view', 'worldObject'], panels: {
          worldSide: { tabs: keys(WORLD_TABS), active: 'world-map', w: null },
          worldObject: { tabs: keys(WORLD_OBJECT_TABS), active: 'world-transform', w: null },
        } },
        width: id => id === 'worldSide' ? Math.min(400, Math.max(320, innerWidth * .27)) : 320,
      },
    },
    onShow(key) {
      if (key.startsWith('world-')) { if (typeof worldPanesSync === 'function') worldPanesSync(); return; }
      if (key === 'gs') renderGs(true);
      if (key === 'tuning' && typeof tuningTab === 'function') tuningTab();
      if (key === 'health') renderHealth(true);
      if (key === 'control' && typeof softwarePanel === 'function') softwarePanel();
    },
    onChange(key) {
      if (key?.startsWith('world-')) return;
      if (typeof closePlace === 'function') closePlace();
      if (typeof benchSync === 'function') benchSync();
    },
  });
})();
// Undo and redo go with the design's tabs
UI_PANELS.follow(document.getElementById('sidebarHistory'), { tabs: ['air', 'form'], at: 'end' });
// What a map did (saved, loaded, couldn't) stays in sight under the map's tabs
UI_PANELS.follow(document.getElementById('mapSay'), { tabs: WORLD_TABS.map(t => t.key), at: 'end' });
