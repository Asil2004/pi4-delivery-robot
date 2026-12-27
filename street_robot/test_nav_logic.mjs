/**
 * test_nav_logic.mjs — Pure Node.js unit tests for nav_engine.js & mission_fsm.js.
 */
import assert from "node:assert/strict";
import {
  GpsSmoother,
  HeadingFusion,
  computeRouteControl,
  computeTiltCompensatedHeading,
  computeWorldYawRateCwDps,
  haversineMeters,
  initialBearingDeg,
  offsetLatLon,
  wrapDeg180,
} from "./static/js/nav_engine.js";
import { analyzeFramePixels } from "./static/js/vision_engine.js";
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

run("2D Kalman GPS filter rejects multipath spike and shrinks stationary accuracy", () => {
  const kf = new GpsSmoother();
  const base = { lat: 41.311081, lon: 69.240562 };
  kf.updateFix(base.lat, base.lon, 3.0, 1000);
  const acc0 = kf.getPose().accuracyM;

  // Repeated stationary fixes shrink variance monotonically via ZUPT
  for (let i = 1; i <= 5; i++) {
    kf.predictMotion(0.0, 0.0, 0.25, true);
    kf.updateFix(base.lat, base.lon, 3.0, 1000 + i * 1000);
  }
  const settled = kf.getPose();
  assert.ok(settled.accuracyM < acc0 && settled.accuracyM < 2.0, `expected tightened accuracy, got ${settled.accuracyM}`);

  // Single +20 m multipath spike MUST be rejected
  const spike = offsetLatLon(base.lat, base.lon, 20.0, 0.0);
  kf.updateFix(spike.lat, spike.lon, 3.0, 7000);
  const afterSpike = kf.getPose();
  assert.equal(afterSpike.rejectedCount, 1, "expected 1 rejected multipath spike");
  assert.ok(haversineMeters(base.lat, base.lon, afterSpike.lat, afterSpike.lon) < 0.5, "position must not jump on single spike");
});

run("inverse-variance litter GPS favors tight ±2m fix over noisy ±10m fix", () => {
  const fsm = new MissionController({ litterPauseS: 1.2, litterCaptureAtS: 0.95 });
  const a = { lat: 41.311081, lon: 69.240562, name: "A" };
  const b = offsetLatLon(a.lat, a.lon, 40, 0);
  const noisy = offsetLatLon(a.lat, a.lon, 10.0, 0.0);
  fsm.setRoute([a, { ...b, name: "B" }]);
  fsm.start(0);

  const tightPose = { initialized: true, lat: a.lat, lon: a.lon, accuracyM: 2.0, headingDeg: 0 };
  const noisyPose = { initialized: true, lat: noisy.lat, lon: noisy.lon, accuracyM: 10.0, headingDeg: 0 };
  const baseIn = { sectors: [100, 100, 100, 100, 100], hasHazard: false, bleConnected: true, relayOnline: true };

  fsm.step({ ...baseIn, pose: tightPose, litterCandidate: { label: "cup", confidence: 0.9, source: "coco" } }, 0.1);
  let captured = null;
  for (let i = 0; i < 12; i++) {
    const p = i % 2 === 0 ? tightPose : noisyPose;
    const out = fsm.step({ ...baseIn, pose: p }, 0.1);
    if (out.captureLitter) captured = out.captureLitter;
  }
  assert.ok(captured !== null);
  const errFromTight = haversineMeters(a.lat, a.lon, captured.lat, captured.lon);
  assert.ok(errFromTight < 1.5, `expected weighted pin near tight fix (<1.5 m), got ${errFromTight.toFixed(2)} m`);
});

run("3D tilt-compensated compass and gyro work both flat and upright", () => {
  // Flat phone (beta=0): top edge points North (alpha=0) and East (alpha=270)
  assert.ok(Math.abs(wrapDeg180(computeTiltCompensatedHeading(0, 0, 0) - 0)) < 0.5);
  assert.ok(Math.abs(wrapDeg180(computeTiltCompensatedHeading(270, 0, 0) - 90)) < 0.5);

  // Robot mount 20 deg forward-down tilt (beta=70) & upright (beta=90): rear camera points N / E / S
  assert.ok(Math.abs(wrapDeg180(computeTiltCompensatedHeading(0, 70, 0) - 0)) < 0.5);
  assert.ok(Math.abs(wrapDeg180(computeTiltCompensatedHeading(270, 70, 0) - 90)) < 0.5);
  assert.ok(Math.abs(wrapDeg180(computeTiltCompensatedHeading(180, 90, 0) - 180)) < 0.5);

  // Gyro projection: flat uses rrAlpha, upright uses rrGamma (CCW positive -> CW heading negative)
  assert.ok(Math.abs(computeWorldYawRateCwDps(12, 0, 0, 0, 0) - (-12)) < 0.1);
  assert.ok(Math.abs(computeWorldYawRateCwDps(0, 0, 15, 90, 0) - (-15)) < 0.1);
});

run("Vision-Veto blocks GPS drift into ariq and cliffRisk stops immediately", () => {
  const fsm = new MissionController({ sideSafePct: 62, nearStopPct: 58 });
  const a = { lat: 41.311081, lon: 69.240562, name: "A" };
  // Target is due EAST (90 deg) while robot faces NORTH (0 deg) -> GPS demands RIGHT turn (wz < 0)
  const b = offsetLatLon(a.lat, a.lon, 0, 30);
  fsm.setRoute([a, { ...b, name: "B" }]);
  fsm.start(0);

  const pose = { initialized: true, lat: a.lat, lon: a.lon, accuracyM: 3.0, headingDeg: 0 };
  // Right edge is ariq/grass ([20, 25]), left & center are safe sidewalk ([90, 92, 88])
  let out = fsm.step({ pose, sectors: [90, 92, 88, 25, 20], hasHazard: false, bleConnected: true, relayOnline: true }, 0.1);
  assert.equal(out.state, STATE.NAVIGATING);
  assert.ok(out.wz >= 0, `expected Vision-Veto to block right turn into ariq, got wz=${out.wz}`);

  // Cliff / ariq lip straight ahead -> immediate stop
  out = fsm.step({ pose, sectors: [85, 85, 85, 85, 85], cliffRisk: true, nearFreePct: 35, bleConnected: true, relayOnline: true }, 0.1);
  assert.equal(out.state, STATE.OBSTACLE_WAIT);
  assert.equal(out.vx, 0);
  assert.equal(out.wz, 0);

  // Narrow sidewalk blocked on BOTH sides -> refuses to steer off sidewalk even after 4 s wait!
  const narrow = { pose, sectors: [25, 30, 20, 25, 20], hasHazard: false, bleConnected: true, relayOnline: true };
  for (let i = 0; i < 45; i++) {
    out = fsm.step(narrow, 0.1);
  }
  assert.equal(out.state, STATE.OBSTACLE_WAIT);
  assert.equal(out.vx, 0);
  assert.equal(out.wz, 0);
});

run("Static ZUPT Lock freezes indoor drift and unlocks when moving", () => {
  const kf = new GpsSmoother();
  const base = { lat: 41.311081, lon: 69.240562 };
  kf.updateFix(base.lat, base.lon, 8.0, 1000, true);

  // 10 indoor multipath jumps at ±8 m while stationary MUST produce 0.00 m drift
  for (let i = 1; i <= 10; i++) {
    const j = offsetLatLon(base.lat, base.lon, i % 2 === 0 ? 12.0 : -12.0, 6.0);
    kf.updateFix(j.lat, j.lon, 8.0, 1000 + i * 1000, true);
  }
  const locked = kf.getPose();
  assert.equal(locked.zuptLocked, true);
  assert.equal(haversineMeters(base.lat, base.lon, locked.lat, locked.lon), 0.0);

  // Strictly much tighter fix (±2.0 m vs ±8.0 m) refines the locked coordinate
  const better = offsetLatLon(base.lat, base.lon, 1.5, 0.0);
  kf.updateFix(better.lat, better.lon, 2.0, 12000, true);
  assert.ok(haversineMeters(base.lat, base.lon, kf.getPose().lat, kf.getPose().lon) > 0.5);

  // Unlock when moving -> tracks new position normally
  const moved = offsetLatLon(kf.getPose().lat, kf.getPose().lon, 2.0, 0.0);
  const prevLat = kf.getPose().lat;
  kf.updateFix(moved.lat, moved.lon, 2.5, 13000, false);
  const unlocked = kf.getPose();
  assert.equal(unlocked.zuptLocked, false);
  assert.ok(unlocked.lat > prevLat, "must resume tracking when unlocked");
});

run("vision detects ariq bottle, bright wrapper, suppresses empty concrete & car wheel", () => {
  const w = 160, h = 120;
  const makeFrame = (r, g, b) => {
    const arr = new Uint8ClampedArray(w * h * 4);
    for (let i = 0; i < w * h * 4; i += 4) {
      arr[i] = r; arr[i + 1] = g; arr[i + 2] = b; arr[i + 3] = 255;
    }
    return arr;
  };
  const fillRect = (arr, x0, y0, x1, y1, r, g, b) => {
    for (let y = y0; y < y1; y++) {
      for (let x = x0; x < x1; x++) {
        const i = (y * w + x) * 4;
        arr[i] = r; arr[i + 1] = g; arr[i + 2] = b; arr[i + 3] = 255;
      }
    }
  };

  // 1) Empty concrete -> ZERO false positives
  const empty = makeFrame(165, 162, 158);
  const rEmpty = analyzeFramePixels(empty, w, h, { r: 165, g: 162, b: 158 }, { minConf: 0.35 }, []);
  assert.equal(rEmpty.groundBlob, null);
  assert.equal(rEmpty.ariqBlob, null);

  // 2) Teal plastic bottle inside dark concrete ariq -> ariq_chiqindi detected!
  const ariq = makeFrame(170, 166, 160);
  fillRect(ariq, 30, 48, 90, 96, 18, 18, 22);       // dark trench
  fillRect(ariq, 56, 62, 68, 76, 40, 195, 185);     // teal plastic bottle inside ariq
  const rAriq = analyzeFramePixels(ariq, w, h, { r: 170, g: 166, b: 160 }, { minConf: 0.35 }, []);
  assert.ok(rAriq.ariqBlob !== null, "expected ariq_chiqindi inside dark trench");
  assert.equal(rAriq.ariqBlob.label, "ariq_chiqindi");

  // 3) Dark wrapper overlapping a car HAZARD box -> suppressed!
  const carScene = makeFrame(165, 162, 158);
  fillRect(carScene, 60, 62, 74, 72, 30, 30, 35);
  const rWithCar = analyzeFramePixels(carScene, w, h, { r: 165, g: 162, b: 158 }, { minConf: 0.35 }, [
    { label: "car", kind: "hazard", confidence: 0.9, bbox: [0.30, 0.42, 0.30, 0.35], source: "coco" },
  ]);
  assert.equal(rWithCar.groundBlob, null, "blob inside car hazard must be suppressed");
  assert.equal(rWithCar.ariqBlob, null, "ariq blob inside car hazard must be suppressed");

  // 4) High-contrast white/dark wrapper packet on concrete -> chiqindi_obyekt detected!
  const wrapper = makeFrame(165, 162, 158);
  fillRect(wrapper, 76, 62, 86, 68, 245, 245, 242);
  fillRect(wrapper, 78, 63, 83, 66, 28, 28, 35);
  const rWrap = analyzeFramePixels(wrapper, w, h, { r: 165, g: 162, b: 158 }, { minConf: 0.35 }, []);
  assert.ok(rWrap.groundBlob !== null, "expected chiqindi_obyekt on printed packet");
  assert.equal(rWrap.groundBlob.label, "chiqindi_obyekt");
});

console.log("ALL JS NAV/FSM TESTS PASSED");
