import { apply, buildLabel, initialState } from '../js/store.js';
import {
  BRIDGE_IDENTITY_STALE_MS,
  networkLabel,
  renderBridge,
  rssiBucket,
  stationLabel,
} from '../js/views/bridge.js';
import { assert, assertEqual, autorun, test } from './harness.js';

const NOW = 1_700_000_000_000;

function bridgeMessage(overrides = {}) {
  return {
    type: 'bridge',
    ts: NOW - 1500,
    rssi_dbm: -61,
    channel: 6,
    station: 'associated',
    ssid: 'Home Network',
    provisioned: true,
    setup_open: false,
    link_ready: true,
    uart_dropped_bytes: 12,
    dma_stalls: 1,
    crc_failures: 2,
    resyncs: 3,
    wdt_feeds: 40,
    wdt_withheld: 4,
    ...overrides,
  };
}

function snapshot(overrides = {}) {
  return {
    type: 'snapshot',
    protocol: 1,
    boot_id: null,
    ts: NOW,
    streams: [],
    last_terminal: null,
    events: [],
    event_cursor: null,
    catalogue: null,
    bridge: null,
    ...overrides,
  };
}

function text(id) {
  return document.getElementById(id)?.textContent ?? null;
}

function dataAttr(id, name) {
  const node = document.getElementById(id);
  return node ? node.getAttribute(`data-${name}`) : null;
}

test('apply stores the bridge message and snapshot.bridge', () => {
  const message = bridgeMessage();
  let state = apply(initialState(), message);
  assertEqual(state.bridge, message);

  const fromSnapshot = bridgeMessage({ station: 'connecting', rssi_dbm: null, channel: null });
  state = apply(state, snapshot({ bridge: fromSnapshot }));
  assertEqual(state.bridge, fromSnapshot);
});

test('a robot Boot Id change clears robot state but keeps the bridge status', () => {
  let state = apply(initialState(), snapshot({ boot_id: 1, bridge: bridgeMessage() }));
  state = apply(state, {
    type: 'snapshot',
    protocol: 1,
    boot_id: 1,
    ts: NOW + 10,
    streams: [{ name: 'pose', seq: 1, ts: NOW + 10, v: { x_cm: 10, y_cm: 20, yaw_deg: 0 } }],
    last_terminal: null,
    events: [],
    event_cursor: 0,
    catalogue: { procedures: [{ id: 5, label: 'Coast and Avoid' }] },
    bridge: bridgeMessage(),
  });
  const bridge = state.bridge;

  state = apply(state, snapshot({ boot_id: 2, streams: [], catalogue: null, bridge: null }));
  assertEqual(state.bootId, 2);
  assertEqual(state.streams, {}, 'the Boot Id change clears the robot streams');
  assertEqual(state.catalogue, [], 'the Boot Id change clears the Catalogue');
  assertEqual(state.bridge, bridge, 'the Bridge Status survives the Boot Id change');

  state = apply(state, { type: 'connection', state: 'connected', boot_id: 3, ts: NOW + 20 });
  assertEqual(state.bootId, 3);
  assertEqual(state.bridge, bridge, 'a connection Boot Id change also keeps the Bridge Status');
});

test('station and RSSI labels include the null and boundary values', () => {
  assertEqual(stationLabel('associated'), 'Associated');
  assertEqual(stationLabel('connecting'), 'Connecting');
  assertEqual(stationLabel('down'), 'Down');
  assertEqual(stationLabel(null), 'Unknown');
  assertEqual(stationLabel(undefined), 'Unknown');

  assertEqual(rssiBucket(null), '—');
  assertEqual(rssiBucket(undefined), '—');
  assertEqual(rssiBucket(-40), 'Strong');
  assertEqual(rssiBucket(-55), 'Strong');
  assertEqual(rssiBucket(-56), 'Good');
  assertEqual(rssiBucket(-67), 'Good');
  assertEqual(rssiBucket(-68), 'Fair');
  assertEqual(rssiBucket(-75), 'Fair');
  assertEqual(rssiBucket(-76), 'Weak');
  assertEqual(rssiBucket(-95), 'Weak');
});

test('renderBridge writes the station, RSSI and every counter', () => {
  renderBridge({ bridge: bridgeMessage() }, NOW);

  assertEqual(text('bridge-chip-station'), 'Associated');
  assertEqual(text('bridge-chip-rssi'), 'Good');
  assertEqual(text('bridge-rssi'), '-61 dBm');
  assertEqual(text('bridge-rssi-bucket'), 'Good');
  assertEqual(text('bridge-channel'), '6');
  assertEqual(text('bridge-network'), 'Home Network');
  assertEqual(text('bridge-provisioned'), 'Yes');
  assertEqual(text('bridge-setup'), 'No');
  assertEqual(text('bridge-link-ready'), 'Yes');
  assertEqual(text('bridge-uart'), '12');
  assertEqual(text('bridge-dma'), '1');
  assertEqual(text('bridge-crc'), '2');
  assertEqual(text('bridge-resyncs'), '3');
  assertEqual(text('bridge-wdt-feeds'), '40');
  assertEqual(text('bridge-wdt-withheld'), '4');
  assertEqual(text('bridge-age'), '1.5 s old');
});

test('renderBridge leaves "—" in every missing value slot', () => {
  renderBridge({ bridge: { ts: null, station: 'down' } }, NOW);

  assertEqual(text('bridge-chip-station'), 'Down');
  assertEqual(text('bridge-chip-rssi'), '—');
  assertEqual(text('bridge-rssi'), '—');
  assertEqual(text('bridge-rssi-bucket'), '—');
  assertEqual(text('bridge-channel'), '—');
  assertEqual(text('bridge-network'), '—');
  assertEqual(text('bridge-provisioned'), '—');
  assertEqual(text('bridge-setup'), '—');
  assertEqual(text('bridge-link-ready'), '—');
  for (const id of [
    'bridge-uart',
    'bridge-dma',
    'bridge-crc',
    'bridge-resyncs',
    'bridge-wdt-feeds',
    'bridge-wdt-withheld',
  ]) {
    assertEqual(text(id), '—', `${id} keeps a placeholder`);
  }
  assertEqual(text('bridge-age'), 'age unknown');

  renderBridge({ bridge: null }, NOW);
  assertEqual(text('bridge-chip-station'), 'Unknown');
  assertEqual(text('bridge-chip-rssi'), '—');
  assertEqual(text('bridge-rssi'), '—');
  assertEqual(text('bridge-network'), '—');
  assertEqual(text('bridge-age'), 'not reported');
});

test('the network row keeps the SSID or shows the unknown placeholder', () => {
  const longest = 'Home Network 0123456789 abcdefgh';
  assertEqual(longest.length, 32, 'the fixture is a maximum-length SSID');

  renderBridge({ bridge: bridgeMessage({ ssid: longest }) }, NOW);
  assertEqual(text('bridge-network'), longest, 'a full-length SSID is rendered whole');

  renderBridge({ bridge: bridgeMessage({ ssid: 'Caf\uFFFD' }) }, NOW);
  assertEqual(text('bridge-network'), 'Caf\uFFFD', 'the daemon replacement character is shown as-is');

  renderBridge({ bridge: bridgeMessage({ ssid: null }) }, NOW);
  assertEqual(text('bridge-network'), '—', 'null is the unknown state');

  renderBridge({ bridge: { ts: NOW, station: 'down' } }, NOW);
  assertEqual(text('bridge-network'), '—', 'an older daemon without the field is unknown');
});

test('a network label keeps spaces and rejects a missing or blank name', () => {
  assertEqual(networkLabel('Rover Lab'), 'Rover Lab');
  assertEqual(networkLabel(' Rover Lab '), ' Rover Lab ', 'surrounding spaces are the network name');
  assertEqual(networkLabel(null), '—');
  assertEqual(networkLabel(undefined), '—');
  assertEqual(networkLabel(''), '—', 'an empty name is not a network');
  assertEqual(networkLabel('   '), '—', 'a blank name is not a network');
  assertEqual(networkLabel(42), '—', 'a non-string is not a network');
});

test('the chip keeps a stable station and RSSI data attribute', () => {
  renderBridge({ bridge: bridgeMessage({ station: 'associated', rssi_dbm: -70 }) }, NOW);
  assertEqual(dataAttr('bridge-chip', 'station'), 'associated');
  assertEqual(dataAttr('bridge-chip', 'rssi'), 'fair');
  assertEqual(dataAttr('bridge-panel', 'station'), 'associated');

  renderBridge({ bridge: { ts: NOW, station: 'connecting' } }, NOW);
  assertEqual(dataAttr('bridge-chip', 'station'), 'connecting');
  assertEqual(dataAttr('bridge-chip', 'rssi'), 'unknown');

  renderBridge({ bridge: null }, NOW);
  assertEqual(dataAttr('bridge-chip', 'station'), 'unknown');
  assertEqual(dataAttr('bridge-chip', 'rssi'), 'unknown');
  assert(dataAttr('bridge-chip', 'station') !== null, 'the station attribute stays set');
  assert(dataAttr('bridge-chip', 'rssi') !== null, 'the RSSI attribute stays set');
});

test('the bridge view is status only and setup mode stays a connection state', () => {
  renderBridge({ bridge: bridgeMessage({ setup_open: true }) }, NOW);
  assertEqual(text('bridge-setup'), 'Yes');
  assertEqual(text('bridge-chip-station'), 'Associated', 'setup-open does not replace the station');
  assertEqual(dataAttr('bridge-chip', 'station'), 'associated');

  renderBridge({ bridge: bridgeMessage({ station: 'setup_mode' }) }, NOW);
  assertEqual(text('bridge-chip-station'), 'Unknown', 'setup mode is not a bridge station');
  assertEqual(dataAttr('bridge-chip', 'station'), 'unknown');

  const panel = document.getElementById('bridge-panel');
  assertEqual(panel.querySelectorAll('button, input, select, textarea').length, 0,
    'the panel shows status only: no Link screen or token action');
});

test('the System section renders the robot, Bridge and Relay builds', () => {
  const robot = { version: { major: 2, minor: 1, patch: 0 }, commit: 'abcdef12', dirty: false };
  const bridge = { version: { major: 1, minor: 0, patch: 0 }, commit: '01234567', dirty: true };
  const relay = { version: { major: 0, minor: 1, patch: 0 }, commit: '89abcdef', dirty: false };

  renderBridge({ bridge: bridgeMessage(), identity: { robot, bridge, relay } }, NOW);

  assertEqual(text('system-robot'), '2.1.0 abcdef12');
  assertEqual(text('system-bridge'), '1.0.0 01234567 (dirty)', 'a dirty build is marked');
  assertEqual(text('system-relay'), '0.1.0 89abcdef');
});

test('a snapshot identity reaches the System section and null reads "—"', () => {
  const bridge = { version: { major: 1, minor: 2, patch: 3 }, commit: 'abcdef12', dirty: false };

  let state = apply(initialState(), snapshot({ identity: { robot: null, bridge, relay: null } }));
  renderBridge(state, NOW);
  assertEqual(text('system-bridge'), '1.2.3 abcdef12', 'the snapshot bridge identity appears');

  state = apply(state, snapshot({ identity: { robot: null, bridge: null, relay: null } }));
  renderBridge(state, NOW);
  assertEqual(text('system-bridge'), '—', 'a null Bridge identity reads as unknown');
});

test('the System section shows "—" for every unknown build', () => {
  renderBridge({ bridge: null, identity: { robot: null, bridge: null, relay: null } }, NOW);
  for (const id of ['system-robot', 'system-bridge', 'system-relay']) {
    assertEqual(text(id), '—', `${id} keeps the unknown placeholder`);
  }

  renderBridge({ bridge: null }, NOW);
  assertEqual(text('system-robot'), '—', 'a missing identity slot is unknown');
  assertEqual(text('system-relay'), '—');

  renderBridge(
    { bridge: null, identity: { robot: { version: { major: 1, minor: 0, patch: 0 }, commit: null, dirty: true } } },
    NOW,
  );
  assertEqual(text('system-robot'), '—', 'a null commit never invents a build');
});

test('a stale Bridge Status hides the retained Bridge build', () => {
  const bridge = { version: { major: 1, minor: 0, patch: 0 }, commit: 'abcdef12', dirty: false };
  const identity = { robot: null, bridge, relay: null };

  renderBridge({ bridge: bridgeMessage({ ts: NOW - BRIDGE_IDENTITY_STALE_MS - 1 }), identity }, NOW);
  assertEqual(text('system-bridge'), '—', 'an absent Bridge does not show its last build');

  renderBridge({ bridge: bridgeMessage({ ts: NOW - BRIDGE_IDENTITY_STALE_MS + 1 }), identity }, NOW);
  assertEqual(text('system-bridge'), '1.0.0 abcdef12', 'a fresh Bridge Status shows the build');
});

test('buildLabel names a build only when the version and commit are both known', () => {
  assertEqual(buildLabel({ version: { major: 1, minor: 2, patch: 3 }, commit: 'abc12345', dirty: false }), '1.2.3 abc12345');
  assertEqual(buildLabel({ version: { major: 1, minor: 2, patch: 3 }, commit: 'abc12345', dirty: true }), '1.2.3 abc12345 (dirty)');
  assertEqual(buildLabel({ version: { major: 1, minor: 2, patch: 3 }, commit: null }), '—');
  assertEqual(buildLabel({ version: { major: 1, minor: 2, patch: 3 }, commit: '' }), '—');
  assertEqual(buildLabel(null), '—');
  assertEqual(buildLabel(undefined), '—');
});

autorun();
