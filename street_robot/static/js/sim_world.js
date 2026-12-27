/**
 * sim_world.js — Built-in offline desk simulator for /robot.
 * Simulates real WGS-84 GPS movement, heading/gyro, sidewalk perspective video,
 * virtual litter bottles/bags, and crossing pedestrian obstacles.
 */
import { haversineMeters, initialBearingDeg, offsetLatLon, wrapDeg360 } from "./nav_engine.js";

const DEFAULT_ORIGIN = { lat: 41.311081, lon: 69.240562 }; // Toshkent markazi

export class SimWorld {
  constructor() {
    this.lat = DEFAULT_ORIGIN.lat;
    this.lon = DEFAULT_ORIGIN.lon;
    this.headingDeg = 90.0;
    this.accuracyM = 1.8;
    this.simulateBadGps = false;
    this.simulateOffline4G = false;
    this.virtualObstacleActive = false;

    this.litterItems = [];
    this.obstaclePos = null;
    this.spawnedForRouteKey = "";

    this.canvas = document.createElement("canvas");
    this.canvas.width = 480;
    this.canvas.height = 360;
    this.ctx = this.canvas.getContext("2d");
  }

  seedForRoute(waypoints) {
    if (!waypoints || waypoints.length < 2) {
      this.litterItems = [];
      this.obstaclePos = null;
      return;
    }
    const key = waypoints.map((w) => `${w.lat.toFixed(5)},${w.lon.toFixed(5)}`).join("|");
    if (key === this.spawnedForRouteKey) return;
    this.spawnedForRouteKey = key;

    // Place robot at Point A facing Point 2
    this.lat = waypoints[0].lat;
    this.lon = waypoints[0].lon;
    this.headingDeg = initialBearingDeg(waypoints[0].lat, waypoints[0].lon, waypoints[1].lat, waypoints[1].lon);

    // Scatter 2 virtual litter objects along the first segment
    this.litterItems = [];
    const a = waypoints[0], b = waypoints[1];
    const labels = [
      { label: "bottle", color: "#38bdf8" },
      { label: "cup", color: "#f97316" },
    ];
    for (let i = 0; i < 2; i++) {
      const f = i === 0 ? 0.32 : 0.70;
      this.litterItems.push({
        id: `sim_lit_${i}`,
        lat: a.lat + (b.lat - a.lat) * f,
        lon: a.lon + (b.lon - a.lon) * f,
        label: labels[i].label,
        color: labels[i].color,
        detected: false,
      });
    }
    // Virtual obstacle midway
    this.obstaclePos = {
      lat: a.lat + (b.lat - a.lat) * 0.50,
      lon: a.lon + (b.lon - a.lon) * 0.50,
    };
  }

  stepKinematics(vx, wz, dtS) {
    // Visual/test speed multiplier so a 40 m street route finishes in ~15 seconds on desk!
    const SPEED_SCALE = 8.0;
    const rad = (this.headingDeg * Math.PI) / 180.0;
    const dist = vx * dtS * SPEED_SCALE;
    const next = offsetLatLon(this.lat, this.lon, dist * Math.cos(rad), dist * Math.sin(rad));
    this.lat = next.lat;
    this.lon = next.lon;
    // Uno convention: +wz = CCW (left) -> subtract degrees from clockwise compass heading
    const dHeadingDeg = (-wz * 180.0 / Math.PI) * dtS * 1.4;
    this.headingDeg = wrapDeg360(this.headingDeg + dHeadingDeg);

    const jitter = this.simulateBadGps ? 18.5 : (1.2 + Math.random() * 1.1);
    this.accuracyM = jitter;
  }

  getPose() {
    return {
      initialized: true,
      lat: this.lat,
      lon: this.lon,
      accuracyM: this.accuracyM,
      headingDeg: this.headingDeg,
      lastFixTs: Date.now(),
    };
  }

  /**
   * Renders a synthetic sidewalk camera view + returns simulated detections matching the road.
   */
  renderCameraFrame() {
    const ctx = this.ctx;
    const w = this.canvas.width;
    const h = this.canvas.height;
    const horizon = h * 0.40;

    // Sky
    const skyGrad = ctx.createLinearGradient(0, 0, 0, horizon);
    skyGrad.addColorStop(0, "#1d3557");
    skyGrad.addColorStop(1, "#60a5fa");
    ctx.fillStyle = skyGrad;
    ctx.fillRect(0, 0, w, horizon);

    // Grass / sidewalk shoulders
    ctx.fillStyle = "#3f6212";
    ctx.fillRect(0, horizon, w, h - horizon);

    // Asphalt sidewalk trapezoid
    ctx.fillStyle = "#6e737a";
    ctx.beginPath();
    ctx.moveTo(w * 0.36, horizon);
    ctx.lineTo(w * 0.64, horizon);
    ctx.lineTo(w * 0.96, h);
    ctx.lineTo(w * 0.04, h);
    ctx.closePath();
    ctx.fill();

    // Curbs
    ctx.strokeStyle = "#cbd5e1";
    ctx.lineWidth = 4;
    ctx.beginPath();
    ctx.moveTo(w * 0.36, horizon);
    ctx.lineTo(w * 0.04, h);
    ctx.moveTo(w * 0.64, horizon);
    ctx.lineTo(w * 0.96, h);
    ctx.stroke();

    // Center dashed line
    ctx.strokeStyle = "#e2e8f0";
    ctx.setLineDash([12, 16]);
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(w / 2, horizon + 6);
    ctx.lineTo(w / 2, h);
    ctx.stroke();
    ctx.setLineDash([]);

    const detections = [];
    const sectors = [92, 95, 96, 95, 92];

    // Virtual litter objects ahead
    for (const item of this.litterItems) {
      const dist = haversineMeters(this.lat, this.lon, item.lat, item.lon);
      if (dist < 14.0 && !item.detected) {
        const t = Math.max(0.08, Math.min(1.0, 1.0 - dist / 14.0));
        const y = horizon + t * (h * 0.44);
        const x = w * 0.48 + (item.label === "cup" ? 26 : -22) * t;
        const bw = 18 + t * 34;
        const bh = 22 + t * 44;

        ctx.fillStyle = item.color;
        ctx.fillRect(x - bw / 2, y - bh, bw, bh);
        ctx.fillStyle = "#fff";
        ctx.fillRect(x - bw * 0.25, y - bh - 5, bw * 0.5, 5);

        if (dist < 4.5) {
          detections.push({
            label: item.label,
            confidence: 0.91,
            bbox: [(x - bw / 2) / w, (y - bh) / h, bw / w, bh / h],
            kind: "litter",
            source: "sim",
          });
          if (dist < 2.2) item.detected = true;
        }
      }
    }

    // Virtual crossing pedestrian obstacle (toggleable or triggered by button)
    if (this.virtualObstacleActive) {
      const px = w * 0.50;
      const py = h * 0.80;
      ctx.fillStyle = "#dc2626";
      ctx.fillRect(px - 28, py - 108, 56, 108);
      ctx.fillStyle = "#fde68a";
      ctx.beginPath();
      ctx.arc(px, py - 124, 18, 0, Math.PI * 2);
      ctx.fill();
      sectors[1] = 52;
      sectors[2] = 18;
      sectors[3] = 54;
      detections.push({
        label: "person",
        confidence: 0.94,
        bbox: [(px - 30) / w, (py - 144) / h, 60 / w, 144 / h],
        kind: "hazard",
        source: "sim",
      });
    }

    return {
      canvas: this.canvas,
      detections,
      sectors,
    };
  }
}
