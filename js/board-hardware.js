'use strict';
// Firmware profiles: what the flight firmware does on each board type that has it (types.js, a type's firmware and pins).
// These limits are distinct from the simulated board's budget.
const ESP_PROFILES = (typeof typesTable === 'function' ? typesTable : require('./types.js').typesTable)('espProfiles');
function checkFirmwareImage(bytes, profile, name) {
  if (bytes.length < 24 || bytes[0] !== 0xe9) throw new Error(name + ' is not an ESP firmware image');
  const id = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength).getUint16(12, true);
  if (id !== profile.imageId) throw new Error(name + ' is for a different chip; expected ' + profile.label);
}
function checkBoardWiring(profile, motors, servos, nm, ns) {
  const parse = text => text.trim() ? text.split(',').map(x => { if (!/^\s*\d+\s*$/.test(x)) throw new Error('Pins must be comma-separated GPIO numbers'); return +x; }) : [];
  const m = parse(motors), s = parse(servos), pins = [...m, ...s];
  if (m.length !== nm || s.length !== ns) throw new Error('Provide one pin per motor and servo in this design');
  if (pins.length > profile.outputs) throw new Error(profile.label + ' supports ' + profile.outputs + ' total motor/servo outputs');
  if (new Set(pins).size !== pins.length) throw new Error('A GPIO is assigned more than once');
  for (const p of pins) if (!profile.pins.includes(p)) throw new Error('GPIO ' + p + ' is reserved or unavailable on ' + profile.label);
  if (pins.some(p => profile.i2c.includes(p))) throw new Error('An output overlaps the default I2C pins; change I2C wiring/settings first');
  return { motors: m, servos: s };
}
if (typeof module !== 'undefined') module.exports = { ESP_PROFILES, checkFirmwareImage, checkBoardWiring };
