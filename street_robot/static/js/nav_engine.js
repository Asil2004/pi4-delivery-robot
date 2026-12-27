/**
 * nav_engine.js — Pure ES module (Browser + Node.js).
 * WGS-84 navigation math, complementary heading fusion (gyro + compass + GPS COG),
 * GPS smoother with dead-reckoning, and Stanley/Pure-Pursuit route controller.
 */

const EARTH_RADIUS_M = 6371000.0;
const DEG2RAD = Math.PI / 180.0;
const RAD2DEG = 180.0 / Math.PI;

export function wrapDeg360(deg) {
  const r = deg % 360.0;
  return r < 0 ? r + 360.0 : r;
}

export function wrapDeg180(deg) {
  let r = (deg + 180.0) % 360.0;
  if (r < 0) r += 360.0;
  return r - 180.0;
}

/**
 * 3D tilt-compensated compass heading [0, 360) from W3C DeviceOrientation Euler angles.
 * Projects the rear camera forward vector (-Z_dev) onto the horizontal plane when tilted/upright
 * (e.g. beta ~70° on the robot mount), and falls back to top-of-phone (+Y_dev) when lying flat.
 */
export function computeTiltCompensatedHeading(alphaDeg, betaDeg, gammaDeg, screenAngleDeg = 0) {
  if (!Number.isFinite(alphaDeg)) return null;
  const a = alphaDeg * DEG2RAD;
  const b = (Number.isFinite(betaDeg) ? betaDeg : 0.0) * DEG2RAD;
  const g = (Number.isFinite(gammaDeg) ? gammaDeg : 0.0) * DEG2RAD;

  const ca = Math.cos(a), sa = Math.sin(a);
  const cb = Math.cos(b), sb = Math.sin(b);
  const cg = Math.cos(g), sg = Math.sin(g);

  // Rear camera look direction (-Z_dev) projected onto ENU (East, North)
  const camE = -(ca * sg + sa * sb * cg);
  const camN = -(sa * sg - ca * sb * cg);
  let heading;
  if (Math.hypot(camE, camN) >= 0.25) {
    heading = Math.atan2(camE, camN) * RAD2DEG;
  } else {
    // Lying flat: use top edge of phone (+Y_dev) projected onto ENU
    const topE = -sa * cb;
    const topN = ca * cb;
    heading = Math.atan2(topE, topN) * RAD2DEG;
  }
  return wrapDeg360(heading + (Number.isFinite(screenAngleDeg) ? screenAngleDeg : 0.0));
}

/**
 * Projects DeviceMotionEvent.rotationRate (deg/s) onto Earth vertical (+Up),
 * returning clockwise compass yaw rate (deg/s) for ANY phone tilt (flat OR upright).
 */
export function computeWorldYawRateCwDps(rrAlpha, rrBeta, rrGamma, betaDeg = 0, gammaDeg = 0) {
  const b = (Number.isFinite(betaDeg) ? betaDeg : 0.0) * DEG2RAD;
  const g = (Number.isFinite(gammaDeg) ? gammaDeg : 0.0) * DEG2RAD;
  const cb = Math.cos(b), sb = Math.sin(b);
  const cg = Math.cos(g), sg = Math.sin(g);

  // Earth Up vector expressed in device frame (Row 3 of R = Rz*Rx*Ry)
  const ux = -cb * sg;
  const uy = sb;
  const uz = cb * cg;

  const rA = Number.isFinite(rrAlpha) ? rrAlpha : 0.0; // around Z
  const rB = Number.isFinite(rrBeta) ? rrBeta : 0.0;   // around X
  const rG = Number.isFinite(rrGamma) ? rrGamma : 0.0; // around Y
  const yawCcw = ux * rB + uy * rG + uz * rA;
  return -yawCcw;
}

export function clamp(val, lo, hi) {
  return Math.max(lo, Math.min(hi, val));
}

export function haversineMeters(lat1, lon1, lat2, lon2) {
  const dLat = (lat2 - lat1) * DEG2RAD;
  const dLon = (lon2 - lon1) * DEG2RAD;
  const a =
    Math.sin(dLat / 2) * Math.sin(dLat / 2) +
    Math.cos(lat1 * DEG2RAD) * Math.cos(lat2 * DEG2RAD) *
    Math.sin(dLon / 2) * Math.sin(dLon / 2);
  return 2.0 * EARTH_RADIUS_M * Math.atan2(Math.sqrt(a), Math.sqrt(Math.max(0.0, 1.0 - a)));
}

export function initialBearingDeg(lat1, lon1, lat2, lon2) {
  const phi1 = lat1 * DEG2RAD;
  const phi2 = lat2 * DEG2RAD;
  const dLon = (lon2 - lon1) * DEG2RAD;
  const y = Math.sin(dLon) * Math.cos(phi2);
  const x = Math.cos(phi1) * Math.sin(phi2) - Math.sin(phi1) * Math.cos(phi2) * Math.cos(dLon);
  return wrapDeg360(Math.atan2(y, x) * RAD2DEG);
}

export function offsetLatLon(lat, lon, northM, eastM) {
  const dLat = (northM / EARTH_RADIUS_M) * RAD2DEG;
  const cosLat = Math.max(0.01, Math.cos(lat * DEG2RAD));
  const dLon = (eastM / (EARTH_RADIUS_M * cosLat)) * RAD2DEG;
  return { lat: lat + dLat, lon: lon + dLon };
}

export function latLonToLocalEN(refLat, refLon, lat, lon) {
  const north = (lat - refLat) * DEG2RAD * EARTH_RADIUS_M;
  const east = (lon - refLon) * DEG2RAD * EARTH_RADIUS_M * Math.cos(refLat * DEG2RAD);
  return { east, north };
}

/**
 * Signed cross-track error in meters relative to segment A -> B.
 * Positive means robot is to the RIGHT of the segment direction (steer left).
 */
export function segmentCrossTrackError(poseLat, poseLon, aLat, aLon, bLat, bLon) {
  const b = latLonToLocalEN(aLat, aLon, bLat, bLon);
  const p = latLonToLocalEN(aLat, aLon, poseLat, poseLon);
  const segLen = Math.hypot(b.east, b.north);
  if (segLen < 0.05) return 0.0;
  // Right-hand perpendicular of segment unit vector (ue, un) is (un, -ue)
  const ue = b.east / segLen;
  const un = b.north / segLen;
  return p.east * un - p.north * ue;
}

/**
 * Complementary filter fusing gyro Z rate (high-pass), compass heading (low-pass),
 * and GPS course-over-ground when moving reliably.
 */
export class HeadingFusion {
  constructor(opts = {}) {
    this.initialized = false;
    this.headingDeg = 0.0;
    this.compassAlpha = opts.compassAlpha ?? 0.08;
    this.cogAlpha = opts.cogAlpha ?? 0.12;
    this.gyroBiasDps = 0.0;
  }

  reset(initialHeadingDeg = 0.0) {
    this.headingDeg = wrapDeg360(initialHeadingDeg);
    this.initialized = true;
  }

  predictGyro(gyroZDps, dtS) {
    if (!Number.isFinite(gyroZDps) || !Number.isFinite(dtS) || dtS <= 0 || dtS > 0.5) return this.headingDeg;
    if (!this.initialized) return this.headingDeg;
    // Standard phone flat screen facing up: counter-clockwise rotation is +alphaZ,
    // while compass heading increases clockwise. Caller passes clockwise deg/s.
    this.headingDeg = wrapDeg360(this.headingDeg + (gyroZDps - this.gyroBiasDps) * dtS);
    return this.headingDeg;
  }

  calibrateStationaryGyro(gyroZDps, isStationary) {
    if (!isStationary || !Number.isFinite(gyroZDps)) return;
    if (Math.abs(gyroZDps) > 3.0) return; // Ignore real bumps/handling
    this.gyroBiasDps = clamp(this.gyroBiasDps * 0.98 + gyroZDps * 0.02, -3.0, 3.0);
  }

  updateCompass(compassDeg, weight = null) {
    if (!Number.isFinite(compassDeg)) return this.headingDeg;
    const meas = wrapDeg360(compassDeg);
    if (!this.initialized) {
      this.headingDeg = meas;
      this.initialized = true;
      return this.headingDeg;
    }
    const alpha = weight ?? this.compassAlpha;
    const err = wrapDeg180(meas - this.headingDeg);
    this.headingDeg = wrapDeg360(this.headingDeg + alpha * err);
    return this.headingDeg;
  }

  updateGpsCog(cogDeg, speedMps, accuracyM) {
    if (!Number.isFinite(cogDeg) || !Number.isFinite(speedMps) || !Number.isFinite(accuracyM)) {
      return this.headingDeg;
    }
    if (speedMps < 0.35 || accuracyM > 8.0) return this.headingDeg;
    if (!this.initialized) {
      this.headingDeg = wrapDeg360(cogDeg);
      this.initialized = true;
      return this.headingDeg;
    }
    const err = wrapDeg180(cogDeg - this.headingDeg);
    this.headingDeg = wrapDeg360(this.headingDeg + this.cogAlpha * err);
    return this.headingDeg;
  }
}

/**
 * 2D Kalman GPS filter with Zero-Velocity Update (ZUPT) and multipath outlier rejection.
 * When stationary, variance stays tight (tiny Q) so repeated fixes average down jitter.
 */
export class GpsSmoother {
  constructor() {
    this.reset();
  }

  reset() {
    this.initialized = false;
    this.lat = 0.0;
    this.lon = 0.0;
    this.varM2 = 999.0 * 999.0;
    this.accuracyM = 999.0;
    this.rawAccuracyM = 999.0;
    this.bestAccM = 999.0;
    this.zuptLocked = false;
    this.rejectedCount = 0;
    this.consecutiveOutliers = 0;
    this.lastFixTs = 0;
  }

  predictMotion(speedMps, headingDeg, dtS, isStationary = null) {
    if (!this.initialized || !Number.isFinite(dtS) || dtS <= 0 || dtS > 0.5) return;
    const stationary = isStationary !== null ? Boolean(isStationary) : Math.abs(speedMps) < 0.01;
    if (stationary) {
      // ZUPT: robot is still — do not wander; add minimal drift process noise
      this.varM2 += 0.002 * dtS;
      this.accuracyM = Math.sqrt(Math.max(0.25, this.varM2));
      return;
    }
    this.zuptLocked = false;
    const dist = speedMps * dtS;
    const rad = headingDeg * DEG2RAD;
    const next = offsetLatLon(this.lat, this.lon, dist * Math.cos(rad), dist * Math.sin(rad));
    this.lat = next.lat;
    this.lon = next.lon;
    this.varM2 += (0.12 + 0.65 * speedMps * speedMps) * dtS;
    this.accuracyM = Math.sqrt(Math.max(0.25, this.varM2));
  }

  updateFix(lat, lon, accuracyM, tsMs = Date.now(), isStationaryLocked = false) {
    if (!Number.isFinite(lat) || !Number.isFinite(lon)) return this.getPose();
    const acc = Number.isFinite(accuracyM) && accuracyM > 0 ? accuracyM : 15.0;
    this.rawAccuracyM = acc;

    if (!this.initialized) {
      this.lat = lat;
      this.lon = lon;
      this.varM2 = Math.max(0.25, acc * acc);
      this.accuracyM = Math.sqrt(this.varM2);
      this.bestAccM = acc;
      this.zuptLocked = Boolean(isStationaryLocked);
      this.lastFixTs = tsMs;
      this.consecutiveOutliers = 0;
      this.initialized = true;
      return this.getPose();
    }

    // Static ZUPT Lock: freeze coordinate while accelerometer + motors confirm stillness.
    // Only refine position when a strictly much tighter GNSS fix arrives (or initial lock was >15 m).
    if (isStationaryLocked) {
      this.zuptLocked = true;
      const significantlyBetter = acc < this.bestAccM * 0.78 || this.bestAccM > 15.0;
      if (!significantlyBetter) {
        this.lastFixTs = tsMs;
        this.consecutiveOutliers = 0;
        return this.getPose();
      }
      this.bestAccM = Math.min(this.bestAccM, acc);
    } else {
      this.zuptLocked = false;
      this.bestAccM = Math.max(acc, this.bestAccM * 0.99);
    }

    const dtSinceFix = Math.max(0.0, (tsMs - this.lastFixTs) / 1000.0);

    // Reject degraded cell/Wi-Fi fallback spikes when we already hold a tight GNSS lock
    if (acc > 25.0 && this.accuracyM < 10.0 && dtSinceFix < 8.0) {
      this.rejectedCount += 1;
      return this.getPose();
    }

    const jump = haversineMeters(this.lat, this.lon, lat, lon);
    const maxSpeedMps = 2.5;
    const maxPlausibleJump = Math.max(6.0, 3.0 * Math.sqrt(this.varM2 + acc * acc) + maxSpeedMps * dtSinceFix);

    if (jump > maxPlausibleJump) {
      this.consecutiveOutliers += 1;
      if (this.consecutiveOutliers < 3) {
        this.rejectedCount += 1;
        return this.getPose();
      }
      // 3 consecutive fixes confirm a genuine relocation -> re-initialize cleanly
      this.lat = lat;
      this.lon = lon;
      this.varM2 = Math.max(0.25, acc * acc);
      this.accuracyM = Math.sqrt(this.varM2);
      this.bestAccM = acc;
      this.lastFixTs = tsMs;
      this.consecutiveOutliers = 0;
      return this.getPose();
    }

    this.consecutiveOutliers = 0;
    const R = Math.max(0.25, acc * acc);
    const K = clamp(this.varM2 / (this.varM2 + R), 0.04, 0.92);
    this.lat = this.lat + K * (lat - this.lat);
    this.lon = this.lon + K * (lon - this.lon);
    this.varM2 = Math.max(0.25, (1.0 - K) * this.varM2);
    this.accuracyM = Math.sqrt(this.varM2);
    this.bestAccM = Math.min(this.bestAccM, acc);
    this.lastFixTs = tsMs;
    return this.getPose();
  }

  getPose() {
    return {
      initialized: this.initialized,
      lat: this.lat,
      lon: this.lon,
      accuracyM: this.accuracyM,
      rawAccuracyM: this.rawAccuracyM,
      zuptLocked: this.zuptLocked,
      rejectedCount: this.rejectedCount,
      lastFixTs: this.lastFixTs,
    };
  }
}

/**
 * Computes linear (vx) and angular (wz) commands toward waypoints[wpIndex].
 * Convention:
 *   headingErrDeg > 0 -> target is clockwise (RIGHT) -> negative wz (Uno right-hand Z-up)
 *   Wait: Uno skid/omni uses positive wz = turn LEFT (CCW), negative wz = turn RIGHT (CW).
 */
export function computeRouteControl(pose, waypoints, wpIndex, cfg = {}) {
  if (!waypoints || waypoints.length === 0 || wpIndex >= waypoints.length) {
    return {
      vx: 0.0,
      vy: 0.0,
      wz: 0.0,
      distToWp: 0.0,
      headingErrDeg: 0.0,
      cteM: 0.0,
      targetBearingDeg: pose.headingDeg ?? 0.0,
      reachedWp: false,
      finished: true,
    };
  }

  const reachM = cfg.wpReachM ?? 2.2;
  const maxVx = cfg.maxLinearMps ?? 0.30;
  const maxWz = cfg.maxAngularRads ?? 1.10;
  const kpHeading = cfg.kpHeading ?? 0.022;
  const kStanley = cfg.kStanley ?? 0.25;

  const target = waypoints[wpIndex];
  const distToWp = haversineMeters(pose.lat, pose.lon, target.lat, target.lon);
  if (distToWp <= reachM) {
    const isLast = wpIndex >= waypoints.length - 1;
    return {
      vx: 0.0,
      vy: 0.0,
      wz: 0.0,
      distToWp,
      headingErrDeg: 0.0,
      cteM: 0.0,
      targetBearingDeg: pose.headingDeg ?? 0.0,
      reachedWp: true,
      finished: isLast,
    };
  }

  const bearingToWp = initialBearingDeg(pose.lat, pose.lon, target.lat, target.lon);
  let cteM = 0.0;
  let desiredBearing = bearingToWp;

  if (wpIndex > 0) {
    const prev = waypoints[wpIndex - 1];
    cteM = segmentCrossTrackError(pose.lat, pose.lon, prev.lat, prev.lon, target.lat, target.lon);
    // Gentle Stanley CTE correction clamped to ±20 deg so robot doesn't swing wildly
    const cteCorrDeg = clamp(Math.atan2(kStanley * cteM, Math.max(0.2, maxVx)) * RAD2DEG, -20.0, 20.0);
    // Positive CTE (right of line) -> steer left (subtract degrees from CW bearing)
    desiredBearing = wrapDeg360(bearingToWp - cteCorrDeg);
  }

  const headingErrDeg = wrapDeg180(desiredBearing - (pose.headingDeg ?? 0.0));
  const absErr = Math.abs(headingErrDeg);

  // Uno convention: +wz = CCW (left), -wz = CW (right).
  // headingErrDeg > 0 means target is CW (right) -> wz should be negative.
  const wz = clamp(-kpHeading * headingErrDeg, -maxWz, maxWz);

  let vx = maxVx;
  if (absErr > 65.0) {
    vx = 0.0; // Turn in place first for large heading error
  } else if (absErr > 20.0) {
    vx = maxVx * clamp(1.0 - (absErr - 20.0) / 60.0, 0.30, 1.0);
  }
  if (distToWp < 3.5 && wpIndex === waypoints.length - 1) {
    vx *= clamp(distToWp / 3.5, 0.40, 1.0);
  }

  return {
    vx: Number(vx.toFixed(3)),
    vy: 0.0,
    wz: Number(wz.toFixed(3)),
    distToWp,
    headingErrDeg,
    cteM,
    targetBearingDeg: desiredBearing,
    reachedWp: false,
    finished: false,
  };
}
