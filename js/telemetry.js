'use strict';

// Adapters publish snapshots in UI units (degrees, degrees/s, m/s², metres, volts, and motor commands from 0 to 1).
// Missing fields mean the source has no reading. Packet layout, rate negotiation and reconnects belong to adapters.
const TELEMETRY_SIM = { label: 'Simulator', live: false };
const TELEMETRY = { source: TELEMETRY_SIM, generation: 0, sample: null, batteryHistory: [], batteryAt: -Infinity, listeners: new Set() };
function telemetrySelect(source) {
  TELEMETRY.source = source;
  TELEMETRY.generation++;
  TELEMETRY.sample = null;
  TELEMETRY.batteryHistory = [];
  TELEMETRY.batteryAt = -Infinity;
  for (const receive of TELEMETRY.listeners) receive(null);
}
function telemetryPublish(source, sample) {
  if (source !== TELEMETRY.source || !Number.isFinite(sample.time)) return;
  if (TELEMETRY.sample && sample.time < TELEMETRY.sample.time) telemetrySelect(source);
  TELEMETRY.sample = { ...sample, received: performance.now() / 1000 };
  if (Number.isFinite(sample.battery?.volts) && sample.time - TELEMETRY.batteryAt >= 0.5) {
    TELEMETRY.batteryAt = sample.time;
    TELEMETRY.batteryHistory.push(sample.battery.volts);
    if (TELEMETRY.batteryHistory.length > 120) TELEMETRY.batteryHistory.shift();
  }
  for (const receive of TELEMETRY.listeners) receive(TELEMETRY.sample);
}
function telemetryAge(now = performance.now() / 1000) {
  return TELEMETRY.sample ? Math.max(0, now - TELEMETRY.sample.received) : Infinity;
}
function telemetryTitle() {
  const { source, sample } = TELEMETRY;
  if (!sample) return source.label + ' · waiting for telemetry';
  if (!source.live) return source.label;
  const age = telemetryAge();
  return age > 1.5 ? `${source.label} · last sample ${Math.floor(age)} s ago` : source.label;
}
