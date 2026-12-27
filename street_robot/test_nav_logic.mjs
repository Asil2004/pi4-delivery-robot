/**
 * test_nav_logic.mjs — Pure Node.js unit tests for nav_engine.js & mission_fsm.js.
 */
import assert from "node:assert/strict";
import {
  HeadingFusion,
  computeRouteControl,
  haversineMeters,
  initialBearingDeg,
  offsetLatLon,
  wrapDeg180,
} from "./static/js/nav_engine.js";
import { MissionController, STATE } from "./static/js/mission_fsm.js";

function run(name, fn) {
  fn();
  console.log(`PASS: ${name}`);
}

run("haversine and bearing accuracy", () => {
  const a = { lat: 41.311081, lon: 69.240562 };
  const b = offsetLatLon(a.lat, a.lon, 30.0, 0.0); // 30 m due North
  const dist = haversineMeters(a.lat, a.lon, b.lat, b.lon);
  const brg = initialBearingDeg(a.lat, a.lon, b.lat, b.lon);
  assert.ok(Math.abs(dist - 30.0) < 0.25, `expected ~30m, got ${dist}`);
  assert.ok(Math.abs(wrapDeg180(brg - 0.0)) < 0.5, `expected ~0 deg bearing, got ${brg}`);

  const c = offsetLatLon(a.lat, a.lon, 0.0, 40.0); // 40 m due East
  const brgE = initialBearingDeg(a.lat, a.lon, c.lat, c.lon);
  assert.ok(Math.abs(wrapDeg180(brgE - 90.0)) < 0.5, `expected ~90 deg bearing, got ${brgE}`);
});

run("heading fusion handles 359 <-> 1 degree wraparound", () => {
  const fusion = new HeadingFusion({ compassAlpha: 0.2 });
  fusion.reset(358.0);
  fusion.updateCompass(2.0);
  // Must move across 0 toward 358.8 (NOT jump backward through 180!)
  assert.ok(Math.abs(wrapDeg180(fusion.headingDeg - 358.8)) < 0.2, `got ${fusion.headingDeg}`);
  fusion.predictGyro(5.0, 0.4); // +2 deg clockwise -> ~0.8
  assert.ok(Math.abs(wrapDeg180(fusion.headingDeg - 0.8)) < 0.25, `got ${fusion.headingDeg}`);
});

run("route steering and arrival", () => {
  const a = { lat: 41.311081, lon: 69.240562, name: "A" };
  const b = offsetLatLon(a.lat, a.lon, 0, 20); // due East
  const ctrl = computeRouteControl(
    { lat: a.lat, lon: a.lon, headingDeg: 60 }, // target is 30 deg RIGHT (90 - 60)
    [a, { ...b, name: "B" }],
    1,
    { maxLinearMps: 0.30 }
  );
  assert.ok(ctrl.vx > 0.1, "should drive forward");
  assert.ok(ctrl.wz < 0, "positive CW heading error must produce negative wz (turn right)");
  assert.equal(ctrl.reachedWp, false);

  const arrived = computeRouteControl(
    { lat: b.lat, lon: b.lon, headingDeg: 90 },
    [a, { ...b, name: "B" }],
    1,
    { wpReachM: 2.2 }
  );
  assert.equal(arrived.reachedWp, true);
  assert.equal(arrived.finished, true);
});

run("LITTER_PAUSE stops 1.2s, triggers capture, deduplicates <3m", () => {
  const fsm = new MissionController({ litterPauseS: 1.2, litterCaptureAtS: 0.95, minDupDistM: 3.0 });
  const a = { lat: 41.311081, lon: 69.240562, name: "A" };
  const b = offsetLatLon(a.lat, a.lon, 40, 0);
  fsm.setRoute([a, { ...b, name: "B" }]);
  fsm.start(0);

  const pose = { initialized: true, lat: a.lat, lon: a.lon, accuracyM: 2.0, headingDeg: 0 };
  const baseIn = { pose, sectors: [100, 100, 100, 100, 100], hasHazard: false, bleConnected: true, relayOnline: true };

  // Enter LITTER_PAUSE
  let out = fsm.step({ ...baseIn, litterCandidate: { label: "bottle", confidence: 0.9, source: "coco" } }, 0.1);
  assert.equal(out.state, STATE.LITTER_PAUSE);
  assert.equal(out.vx, 0);

  let captured = null;
  for (let i = 0; i < 14; i++) {
    out = fsm.step(baseIn, 0.1);
    if (out.captureLitter) captured = out.captureLitter;
  }
  assert.ok(captured !== null, "expected captureLitter trigger during pause");
  assert.equal(captured.label, "bottle");
  assert.equal(out.state, STATE.NAVIGATING, "must resume NAVIGATING after 1.2 s");

  // Same spot (<3 m) must be ignored as duplicate
  out = fsm.step({ ...baseIn, litterCandidate: { label: "bottle", confidence: 0.9, source: "coco" } }, 0.1);
  assert.equal(out.state, STATE.NAVIGATING);
});

run("OBSTACLE_WAIT 4s then OBSTACLE_AVOID toward clearest sector", () => {
  const fsm = new MissionController({ obstacleWaitS: 4.0, blockPct: 45 });
  const a = { lat: 41.311081, lon: 69.240562, name: "A" };
  const b = offsetLatLon(a.lat, a.lon, 40, 0);
  fsm.setRoute([a, { ...b, name: "B" }]);
  fsm.start(0);

  const pose = { initialized: true, lat: a.lat, lon: a.lon, accuracyM: 2.0, headingDeg: 0 };
  // Left blocked (20,25), Center blocked (15), Right wide open (90,95)
  const blocked = { pose, sectors: [20, 25, 15, 90, 95], hasHazard: true, bleConnected: true, relayOnline: true };

  let out = fsm.step(blocked, 0.1);
  assert.equal(out.state, STATE.OBSTACLE_WAIT);
  assert.equal(out.vx, 0);

  for (let i = 0; i < 41; i++) {
    out = fsm.step(blocked, 0.1);
  }
  assert.equal(out.state, STATE.OBSTACLE_AVOID);
  assert.ok(out.wz < 0, `should steer RIGHT toward clearer sectors, got wz=${out.wz}`);
});

run("4G offline continues navigating, BLE loss and GPS >12m trigger SAFETY_STOP", () => {
  const fsm = new MissionController({ maxGpsAccuracyM: 12.0 });
  const a = { lat: 41.311081, lon: 69.240562, name: "A" };
  const b = offsetLatLon(a.lat, a.lon, 40, 0);
  fsm.setRoute([a, { ...b, name: "B" }]);
  fsm.start(0);

  const goodPose = { initialized: true, lat: a.lat, lon: a.lon, accuracyM: 3.0, headingDeg: 0 };
  // 4G offline -> MUST keep navigating!
  let out = fsm.step({ pose: goodPose, sectors: [100, 100, 100, 100, 100], bleConnected: true, relayOnline: false }, 0.1);
  assert.equal(out.state, STATE.NAVIGATING);
  assert.ok(out.vx > 0);

  // GPS accuracy > 12 m -> immediate SAFETY_STOP
  const badPose = { initialized: true, lat: a.lat, lon: a.lon, accuracyM: 14.5, headingDeg: 0 };
  out = fsm.step({ pose: badPose, sectors: [100, 100, 100, 100, 100], bleConnected: true, relayOnline: true }, 0.1);
  assert.equal(out.state, STATE.SAFETY_STOP);
  assert.equal(out.vx, 0);

  // BLE lost -> immediate SAFETY_STOP
  fsm.start(1.0);
  out = fsm.step({ pose: goodPose, sectors: [100, 100, 100, 100, 100], bleConnected: false, relayOnline: true }, 0.1);
  assert.equal(out.state, STATE.SAFETY_STOP);
  assert.equal(out.vx, 0);
});

console.log("ALL JS NAV/FSM TESTS PASSED");
