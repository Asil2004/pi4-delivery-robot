/**
 * mission_fsm.js — Pure ES module (Browser + Node.js).
 * Street robot mission state machine implementing exact agreed behavior:
 *  - Litter detected -> LITTER_PAUSE (1.2 s stop -> capture sharp photo + avg GPS -> resume)
 *  - Spatial deduplicator (3.0 m / 8 s cooldown)
 *  - Obstacle/hazard -> OBSTACLE_WAIT (4.0 s countdown) -> OBSTACLE_AVOID (clearest sector)
 *  - 4G/Relay offline -> KEEP NAVIGATING (cache reports in IndexedDB)
 *  - BLE/bridge lost OR GPS accuracy > 12 m OR Operator STOP -> immediate SAFETY_STOP
 */
import { clamp, computeRouteControl, haversineMeters } from "./nav_engine.js";

export const STATE = Object.freeze({
  IDLE: "IDLE",
  NAVIGATING: "NAVIGATING",
  LITTER_PAUSE: "LITTER_PAUSE",
  OBSTACLE_WAIT: "OBSTACLE_WAIT",
  OBSTACLE_AVOID: "OBSTACLE_AVOID",
  ARRIVED: "ARRIVED",
  PAUSED: "PAUSED",
  MANUAL: "MANUAL",
  SAFETY_STOP: "SAFETY_STOP",
});

export class MissionController {
  constructor(opts = {}) {
    this.cfg = {
      maxGpsAccuracyM: opts.maxGpsAccuracyM ?? 12.0,
      litterPauseS: opts.litterPauseS ?? 1.2,
      litterCaptureAtS: opts.litterCaptureAtS ?? 0.95,
      obstacleWaitS: opts.obstacleWaitS ?? 4.0,
      avoidClearS: opts.avoidClearS ?? 0.6,
      blockPct: opts.blockPct ?? 45,
      sideSafePct: opts.sideSafePct ?? 62,
      corridorKeepGain: opts.corridorKeepGain ?? 0.55,
      nearStopPct: opts.nearStopPct ?? 58,
      maxLinearMps: opts.maxLinearMps ?? 0.30,
      maxAngularRads: opts.maxAngularRads ?? 1.10,
      wpReachM: opts.wpReachM ?? 2.2,
      minDupDistM: opts.minDupDistM ?? 3.0,
      dupCooldownS: opts.dupCooldownS ?? 8.0,
      manualLeaseS: opts.manualLeaseS ?? 1.0,
    };

    this.state = STATE.IDLE;
    this.reason = "Kutilmoqda";
    this.waypoints = [];
    this.wpIndex = 0;
    this.routeMode = "A_TO_B";
    this.missionActive = false;

    this.stateTimerS = 0.0;
    this.clearTimerS = 0.0;
    this.backupTimerS = 0.0;
    this.avoidDir = 1; // +1 left, -1 right

    this.manualCmd = { vx: 0, vy: 0, wz: 0, untilS: 0 };
    this.nowS = 0.0;

    this.pendingLitter = null;
    this.litterCaptured = false;
    this.litterGpsSamples = [];
    this.recentLitters = []; // { lat, lon, tsS, label }
    this.lastCaptureEvent = null;
  }

  updateConfig(partial = {}) {
    Object.assign(this.cfg, partial);
  }

  setRoute(waypoints, mode = "A_TO_B") {
    if (!Array.isArray(waypoints) || waypoints.length < 2) {
      return false;
    }
    this.waypoints = waypoints.map((w, i) => ({
      lat: Number(w.lat),
      lon: Number(w.lon),
      name: String(w.name || `WP${i + 1}`),
    }));
    this.routeMode = mode;
    this.wpIndex = 0;
    return true;
  }

  start(nowS = this.nowS) {
    this.nowS = nowS;
    if (this.waypoints.length < 2) {
      this.state = STATE.IDLE;
      this.reason = "Marshrut kiritilmagan";
      return false;
    }
    if (this.state === STATE.ARRIVED || this.state === STATE.IDLE || this.state === STATE.SAFETY_STOP) {
      if (this.state === STATE.ARRIVED) this.wpIndex = 0;
    }
    this.missionActive = true;
    this.state = STATE.NAVIGATING;
    this.reason = "A→B harakatlanmoqda";
    this.stateTimerS = 0.0;
    this.clearTimerS = 0.0;
    return true;
  }

  returnHome(nowS = this.nowS) {
    if (this.waypoints.length < 2) return false;
    this.waypoints = [...this.waypoints].reverse();
    this.wpIndex = 0;
    this.routeMode = "RETURN_HOME";
    return this.start(nowS);
  }

  pause() {
    if (this.state === STATE.NAVIGATING || this.state === STATE.LITTER_PAUSE ||
        this.state === STATE.OBSTACLE_WAIT || this.state === STATE.OBSTACLE_AVOID) {
      this.state = STATE.PAUSED;
      this.reason = "Operator pauzasi";
    }
  }

  stop(reason = "STOP buyrug'i") {
    this.missionActive = false;
    this.state = STATE.SAFETY_STOP;
    this.reason = reason;
    this.stateTimerS = 0.0;
    this.pendingLitter = null;
    this.litterCaptured = false;
    this.manualCmd.untilS = 0;
  }

  setManual(vx, vy, wz, nowS = this.nowS) {
    this.nowS = nowS;
    this.missionActive = false;
    this.state = STATE.MANUAL;
    this.reason = "Qo'lda boshqaruv";
    this.manualCmd = {
      vx: clamp(Number(vx) || 0, -this.cfg.maxLinearMps, this.cfg.maxLinearMps),
      vy: clamp(Number(vy) || 0, -this.cfg.maxLinearMps, this.cfg.maxLinearMps),
      wz: clamp(Number(wz) || 0, -this.cfg.maxAngularRads, this.cfg.maxAngularRads),
      untilS: nowS + this.cfg.manualLeaseS,
    };
  }

  isDuplicateLitter(lat, lon, nowS) {
    this.recentLitters = this.recentLitters.filter((r) => (nowS - r.tsS) < 300.0);
    for (const r of this.recentLitters) {
      const dist = haversineMeters(lat, lon, r.lat, r.lon);
      if (dist < this.cfg.minDupDistM) return true;
      if ((nowS - r.tsS) < this.cfg.dupCooldownS && dist < this.cfg.minDupDistM * 1.5) return true;
    }
    return false;
  }

  /**
   * Advances FSM by one step.
   * Note: inputs.relayOnline is intentionally NOT a safety-stop trigger!
   * When 4G drops during autonomous navigation, robot keeps going and caches reports.
   */
  step(inputs, dtS = 0.1) {
    const dt = clamp(Number(dtS) || 0.05, 0.0, 0.5);
    this.nowS += dt;
    this.lastCaptureEvent = null;

    const pose = inputs.pose || { lat: 0, lon: 0, accuracyM: 999, headingDeg: 0, initialized: false };
    const sectors = Array.isArray(inputs.sectors) && inputs.sectors.length === 5
      ? inputs.sectors
      : [100, 100, 100, 100, 100];
    const hasHazard = Boolean(inputs.hasHazard);
    const cliffRisk = Boolean(inputs.cliffRisk);
    const nearFreePct = Number.isFinite(inputs.nearFreePct) ? inputs.nearFreePct : 100;
    const cliffTriggered = cliffRisk || nearFreePct < this.cfg.nearStopPct;
    const litterCandidate = inputs.litterCandidate || null;
    const bridgeOk = Boolean(inputs.bleConnected || inputs.wifiBridgeOk || inputs.simMode);
    const centerBlocked = sectors[2] < this.cfg.blockPct || hasHazard || cliffTriggered;
    const leftAvg = (sectors[0] + sectors[1]) / 2;
    const rightAvg = (sectors[3] + sectors[4]) / 2;

    // Zero output helper
    const zeroOut = (extra = {}) => ({
      state: this.state,
      reason: this.reason,
      vx: 0.0,
      vy: 0.0,
      wz: 0.0,
      wpIndex: this.wpIndex,
      wpCount: this.waypoints.length,
      distToWp: extra.distToWp ?? 0.0,
      headingErrDeg: extra.headingErrDeg ?? 0.0,
      waitRemainingS: extra.waitRemainingS ?? 0.0,
      captureLitter: null,
    });

    // Global safety checks for active motion states
    if (this.state === STATE.MANUAL) {
      if (!bridgeOk) {
        this.stop("Plata (Wi-Fi) aloqasi uzildi");
        return zeroOut();
      }
      if (this.nowS > this.manualCmd.untilS) {
        this.state = STATE.IDLE;
        this.reason = "Qo'lda boshqaruv tugadi";
        return zeroOut();
      }
      return {
        state: this.state,
        reason: this.reason,
        vx: Number(this.manualCmd.vx.toFixed(3)),
        vy: Number(this.manualCmd.vy.toFixed(3)),
        wz: Number(this.manualCmd.wz.toFixed(3)),
        wpIndex: this.wpIndex,
        wpCount: this.waypoints.length,
        distToWp: 0.0,
        headingErrDeg: 0.0,
        waitRemainingS: 0.0,
        captureLitter: null,
      };
    }

    const activeAutonomy = (
      this.state === STATE.NAVIGATING ||
      this.state === STATE.LITTER_PAUSE ||
      this.state === STATE.OBSTACLE_WAIT ||
      this.state === STATE.OBSTACLE_AVOID
    );

    if (!activeAutonomy) {
      return zeroOut();
    }

    // 1. Hardware motor link check
    if (!bridgeOk) {
      this.stop("Plata (Wi-Fi) aloqasi uzildi");
      return zeroOut();
    }

    // 2. GPS accuracy check (>12 m -> immediate SAFETY_STOP)
    if (!pose.initialized || !Number.isFinite(pose.accuracyM) || pose.accuracyM > this.cfg.maxGpsAccuracyM) {
      const accTxt = Number.isFinite(pose.accuracyM) ? `${pose.accuracyM.toFixed(1)} m` : "yo'q";
      this.stop(`GPS aniqligi past (${accTxt} > ${this.cfg.maxGpsAccuracyM} m)`);
      return zeroOut();
    }

    // ------------------------------------------------------------------ LITTER_PAUSE
    if (this.state === STATE.LITTER_PAUSE) {
      this.stateTimerS += dt;
      this.litterGpsSamples.push({ lat: pose.lat, lon: pose.lon, acc: pose.accuracyM });

      let captureEvent = null;
      if (!this.litterCaptured && this.stateTimerS >= this.cfg.litterCaptureAtS) {
        this.litterCaptured = true;
        // Inverse-variance weighting: tight ±2 m fixes dominate noisy ±10 m fixes
        let wSum = 0.0, latSum = 0.0, lonSum = 0.0;
        for (const p of this.litterGpsSamples) {
          const effAcc = Math.max(0.5, Number.isFinite(p.acc) && p.acc > 0 ? p.acc : 12.0);
          const w = 1.0 / (effAcc * effAcc);
          wSum += w;
          latSum += w * p.lat;
          lonSum += w * p.lon;
        }
        const avgLat = wSum > 0 ? latSum / wSum : pose.lat;
        const avgLon = wSum > 0 ? lonSum / wSum : pose.lon;
        const avgAcc = wSum > 0 ? Math.max(0.5, 1.0 / Math.sqrt(wSum)) : pose.accuracyM;
        captureEvent = {
          lat: avgLat,
          lon: avgLon,
          accuracyM: avgAcc,
          headingDeg: pose.headingDeg ?? 0,
          label: this.pendingLitter?.label || "chiqindi",
          confidence: this.pendingLitter?.confidence ?? 0.7,
          source: this.pendingLitter?.source || "blob",
          bbox: this.pendingLitter?.bbox || null,
        };
        this.recentLitters.push({ lat: avgLat, lon: avgLon, tsS: this.nowS, label: captureEvent.label });
        this.lastCaptureEvent = captureEvent;
      }

      if (this.stateTimerS >= this.cfg.litterPauseS) {
        this.state = STATE.NAVIGATING;
        this.reason = "A→B harakatlanmoqda";
        this.stateTimerS = 0.0;
        this.pendingLitter = null;
        this.litterCaptured = false;
        this.litterGpsSamples = [];
      }

      const out = zeroOut({ waitRemainingS: Math.max(0, this.cfg.litterPauseS - this.stateTimerS) });
      out.captureLitter = captureEvent;
      return out;
    }

    // ------------------------------------------------------------------ OBSTACLE_WAIT
    if (this.state === STATE.OBSTACLE_WAIT) {
      if (!centerBlocked) {
        this.clearTimerS += dt;
        if (this.clearTimerS >= 0.35) {
          this.state = STATE.NAVIGATING;
          this.reason = "Yo'l ochildi — davom etmoqda";
          this.stateTimerS = 0.0;
          this.clearTimerS = 0.0;
        }
        return zeroOut({ waitRemainingS: Math.max(0, this.cfg.obstacleWaitS - this.stateTimerS) });
      }
      this.clearTimerS = 0.0;
      this.stateTimerS += dt;
      if (this.stateTimerS >= this.cfg.obstacleWaitS) {
        if (cliffTriggered || (leftAvg < this.cfg.sideSafePct && rightAvg < this.cfg.sideSafePct)) {
          // Refuse to steer off a narrow sidewalk or into a ditch/ariq
          this.stateTimerS = this.cfg.obstacleWaitS;
          this.reason = "Trotuar tor/ariq — xavfsiz to'xtash";
          return zeroOut({ waitRemainingS: 0 });
        }
        this.avoidDir = leftAvg >= rightAvg ? 1 : -1;
        this.backupTimerS = Math.max(leftAvg, rightAvg) < this.cfg.sideSafePct * 1.1 ? 0.35 : 0.0;
        this.state = STATE.OBSTACLE_AVOID;
        this.stateTimerS = 0.0;
        this.clearTimerS = 0.0;
        this.reason = this.avoidDir > 0 ? "Chapdan aylanib o'tmoqda" : "O'ngdan aylanib o'tmoqda";
      }
      return zeroOut({ waitRemainingS: Math.max(0, this.cfg.obstacleWaitS - this.stateTimerS) });
    }

    // ------------------------------------------------------------------ OBSTACLE_AVOID
    if (this.state === STATE.OBSTACLE_AVOID) {
      if (cliffTriggered || (leftAvg < this.cfg.sideSafePct && rightAvg < this.cfg.sideSafePct)) {
        this.state = STATE.OBSTACLE_WAIT;
        this.stateTimerS = this.cfg.obstacleWaitS;
        this.clearTimerS = 0.0;
        this.reason = "Trotuar tor/ariq — xavfsiz to'xtash";
        return zeroOut({ waitRemainingS: 0 });
      }
      this.stateTimerS += dt;
      let vx = this.cfg.maxLinearMps * 0.55;
      let vy = 0.0;
      let wz = this.avoidDir * this.cfg.maxAngularRads * 0.55;

      if (this.backupTimerS > 0) {
        this.backupTimerS = Math.max(0, this.backupTimerS - dt);
        vx = -this.cfg.maxLinearMps * 0.45;
        wz = -this.avoidDir * this.cfg.maxAngularRads * 0.35;
      } else if (!centerBlocked) {
        this.clearTimerS += dt;
        wz = 0.0;
        if (this.clearTimerS >= this.cfg.avoidClearS) {
          this.state = STATE.NAVIGATING;
          this.reason = "A→B marshrutga qaytdi";
          this.stateTimerS = 0.0;
          this.clearTimerS = 0.0;
        }
      } else {
        this.clearTimerS = 0.0;
        // Re-pick clearer side if completely stuck after 3.5 s
        if (this.stateTimerS > 3.5) {
          const leftScore = sectors[0] + sectors[1];
          const rightScore = sectors[3] + sectors[4];
          this.avoidDir = leftScore >= rightScore ? 1 : -1;
          this.stateTimerS = 0.0;
        }
      }
      return {
        state: this.state,
        reason: this.reason,
        vx: Number(vx.toFixed(3)),
        vy: Number(vy.toFixed(3)),
        wz: Number(wz.toFixed(3)),
        wpIndex: this.wpIndex,
        wpCount: this.waypoints.length,
        distToWp: 0.0,
        headingErrDeg: 0.0,
        waitRemainingS: 0.0,
        captureLitter: null,
      };
    }

    // ------------------------------------------------------------------ NAVIGATING
    // Priority 1: Ariq / curb drop-off, obstacle, human, or car
    if (centerBlocked) {
      this.state = STATE.OBSTACLE_WAIT;
      this.stateTimerS = 0.0;
      this.clearTimerS = 0.0;
      this.reason = cliffTriggered
        ? "Ariq/bordyur xavfi — to'xtadi!"
        : (hasHazard ? "Odam/transport — kutmoqda" : "To'siq — kutmoqda");
      return zeroOut({ waitRemainingS: this.cfg.obstacleWaitS });
    }

    // Priority 2: Litter detected (non-duplicate) -> 1.2 s crisp photo pause
    if (litterCandidate && !this.isDuplicateLitter(pose.lat, pose.lon, this.nowS)) {
      this.state = STATE.LITTER_PAUSE;
      this.stateTimerS = 0.0;
      this.pendingLitter = litterCandidate;
      this.litterCaptured = false;
      this.litterGpsSamples = [{ lat: pose.lat, lon: pose.lon, acc: pose.accuracyM }];
      this.reason = `Chiqindi (${litterCandidate.label}) — rasmga olish`;
      return zeroOut({ waitRemainingS: this.cfg.litterPauseS });
    }

    // Priority 3: Follow A -> B route (NEVER bypass Vision-Veto when advancing waypoint!)
    let ctrl = computeRouteControl(pose, this.waypoints, this.wpIndex, this.cfg);
    if (ctrl.reachedWp) {
      if (ctrl.finished) {
        this.missionActive = false;
        this.state = STATE.ARRIVED;
        this.reason = "Manzilga yetib keldi!";
        return zeroOut({ distToWp: ctrl.distToWp });
      }
      this.wpIndex += 1;
      this.reason = `Nuqta ${this.wpIndex + 1}/${this.waypoints.length} tomon`;
      ctrl = computeRouteControl(pose, this.waypoints, this.wpIndex, this.cfg);
    }

    // Vision-Veto over GPS: NEVER let GPS drift pull the robot off the sidewalk into an ariq/curb!
    let vx = ctrl.vx;
    let wz = ctrl.wz;
    const rightUnsafe = rightAvg < this.cfg.sideSafePct;
    const leftUnsafe = leftAvg < this.cfg.sideSafePct;

    if (wz < 0 && rightUnsafe) {
      // GPS asks to turn RIGHT, but right edge is unsafe -> VETO right turn!
      wz = leftUnsafe ? 0.0 : Math.max(0.0, 0.35);
      vx *= 0.65;
      this.reason = "O'ng chet/ariq — GPS burilishi bloklandi";
    } else if (wz > 0 && leftUnsafe) {
      // GPS asks to turn LEFT, but left edge is unsafe -> VETO left turn!
      wz = rightUnsafe ? 0.0 : Math.min(0.0, -0.35);
      vx *= 0.65;
      this.reason = "Chap chet/ariq — GPS burilishi bloklandi";
    } else if (leftAvg < 70 || rightAvg < 70) {
      // Strong sidewalk-centering correction when either curb approaches
      const corridorBias = ((sectors[0] * 2 + sectors[1]) - (sectors[3] + sectors[4] * 2)) / 300.0;
      wz = clamp(wz + this.cfg.corridorKeepGain * corridorBias, -this.cfg.maxAngularRads, this.cfg.maxAngularRads);
    }

    return {
      state: this.state,
      reason: this.reason,
      vx: Number(vx.toFixed(3)),
      vy: 0.0,
      wz: Number(wz.toFixed(3)),
      wpIndex: this.wpIndex,
      wpCount: this.waypoints.length,
      distToWp: ctrl.distToWp,
      headingErrDeg: ctrl.headingErrDeg,
      waitRemainingS: 0.0,
      captureLitter: null,
    };
  }
}
