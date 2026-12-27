/**
 * vision_engine.js — 100% offline 2-layer smartphone camera vision engine.
 *
 * Layer 1: Fast 5-sector sidewalk/road free-space analyzer (160x120 canvas, shadow-tolerant).
 * Layer 2: Lazy-loaded TensorFlow.js COCO-SSD (graceful offline fallback) +
 *          Ground Litter Blob Detector (3-frame persistence for small trash on asphalt).
 */

const HAZARD_CLASSES = new Set([
  "person", "car", "bicycle", "motorcycle", "bus", "truck", "dog", "cat", "horse",
]);

const LITTER_CLASSES = new Set([
  "bottle", "cup", "wine glass", "bowl", "banana", "apple", "orange",
  "sandwich", "donut", "cake", "backpack", "handbag", "suitcase", "book",
  "umbrella", "sports ball", "cell phone", "mouse", "remote", "vase",
  "scissors", "toothbrush", "fork", "knife", "spoon", "frisbee",
  "teddy bear", "clock", "tie",
]);

const ANALYZE_W = 160;
const ANALYZE_H = 120;
const AI_W = 320;
const AI_H = 240;
const NUM_SECTORS = 5;

function loadExternalScript(src) {
  return new Promise((resolve, reject) => {
    if (document.querySelector(`script[src="${src}"]`)) {
      resolve();
      return;
    }
    const s = document.createElement("script");
    s.src = src;
    s.async = true;
    s.crossOrigin = "anonymous";
    s.onload = () => resolve();
    s.onerror = () => reject(new Error(`Yuklab bo'lmadi: ${src}`));
    document.head.appendChild(s);
  });
}

export class VisionEngine {
  constructor() {
    this.canvas = document.createElement("canvas");
    this.canvas.width = ANALYZE_W;
    this.canvas.height = ANALYZE_H;
    this.ctx = this.canvas.getContext("2d", { willReadFrequently: true });

    // Dedicated higher-res canvas for COCO-SSD small litter accuracy
    this.aiCanvas = document.createElement("canvas");
    this.aiCanvas.width = AI_W;
    this.aiCanvas.height = AI_H;
    this.aiCtx = this.aiCanvas.getContext("2d");

    this.refR = 115;
    this.refG = 118;
    this.refB = 122;
    this.calibrated = false;

    this.colorThresh = 105;
    this.edgeThresh = 58;
    this.minConf = 0.35;

    this.sectors = [100, 100, 100, 100, 100];
    this.detections = []; // { label, confidence, bbox:[x,y,w,h] norm 0..1, kind:'hazard'|'litter', source:'coco'|'blob' }
    this.blobStreak = 0;
    this.lastBlobCandidate = null;

    this.cocoModel = null;
    this.cocoStatus = "yuklanmagan"; // yuklanmagan | yuklanmoqda | tayyor | oflayn
    this.cocoBusy = false;
    this.lastCocoMs = 0;

    // Pre-allocated typed buffers reused every vision tick (zero GC stutter!)
    this._freeCnt = new Int32Array(NUM_SECTORS);
    this._totCnt = new Int32Array(NUM_SECTORS);
    this._anomalyMask = new Uint8Array(ANALYZE_W * ANALYZE_H);
    this._blobGrid = new Uint8Array(20 * 15);
    this._blobVisited = new Uint8Array(20 * 15);
  }

  setMinConf(val) {
    const n = Number(val);
    if (!Number.isFinite(n)) return;
    this.minConf = Math.max(0.15, Math.min(0.95, n));
  }

  async initCocoSsd() {
    if (this.cocoStatus === "tayyor" || this.cocoStatus === "yuklanmoqda") return;
    this.cocoStatus = "yuklanmoqda";
    try {
      if (!window.tf) {
        await loadExternalScript("https://cdn.jsdelivr.net/npm/@tensorflow/tfjs@4.20.0/dist/tf.min.js");
      }
      if (!window.cocoSsd) {
        await loadExternalScript("https://cdn.jsdelivr.net/npm/@tensorflow-models/coco-ssd@2.2.3/dist/coco-ssd.min.js");
      }
      if (window.tf && window.tf.setBackend) {
        try {
          await window.tf.setBackend("webgl");
          await window.tf.ready();
        } catch (_e) {
          await window.tf.ready().catch(() => {});
        }
      }
      this.cocoModel = await window.cocoSsd.load({ base: "lite_mobilenet_v2" });
      this.cocoStatus = "tayyor";
    } catch (_err) {
      this.cocoStatus = "oflayn";
      this.cocoModel = null;
    }
  }

  calibrateRoad(sourceEl) {
    if (!sourceEl) return false;
    this.ctx.drawImage(sourceEl, 0, 0, ANALYZE_W, ANALYZE_H);
    const data = this.ctx.getImageData(0, 0, ANALYZE_W, ANALYZE_H).data;
    // Sample lower-center patch (clean road directly ahead of chassis)
    let rSum = 0, gSum = 0, bSum = 0, count = 0;
    for (let y = Math.floor(ANALYZE_H * 0.72); y < ANALYZE_H - 6; y++) {
      for (let x = Math.floor(ANALYZE_W * 0.34); x < Math.floor(ANALYZE_W * 0.66); x++) {
        const idx = (y * ANALYZE_W + x) * 4;
        rSum += data[idx];
        gSum += data[idx + 1];
        bSum += data[idx + 2];
        count++;
      }
    }
    if (count > 0) {
      this.refR = rSum / count;
      this.refG = gSum / count;
      this.refB = bSum / count;
      this.calibrated = true;
      return true;
    }
    return false;
  }

  /**
   * Analyzes a video or canvas element. Returns { sectors, hasHazard, litterCandidate, detections, nearFreePct, cliffRisk }.
   */
  analyze(sourceEl, simExtraDetections = null, allowAi = true) {
    if (!sourceEl) {
      return { sectors: this.sectors, hasHazard: false, litterCandidate: null, detections: [], nearFreePct: 100, cliffRisk: false };
    }
    this.ctx.drawImage(sourceEl, 0, 0, ANALYZE_W, ANALYZE_H);
    const img = this.ctx.getImageData(0, 0, ANALYZE_W, ANALYZE_H).data;

    if (!this.calibrated) {
      this.calibrateRoad(sourceEl);
    }

    const roiTop = Math.floor(ANALYZE_H * 0.45);
    const roiBottom = ANALYZE_H - 2;
    const sectorW = ANALYZE_W / NUM_SECTORS;

    const freeCnt = this._freeCnt;
    const totCnt = this._totCnt;
    const anomalyMask = this._anomalyMask;
    freeCnt.fill(0);
    totCnt.fill(0);
    anomalyMask.fill(0);

    // Near-field bumper strip (y = 78%..98%, x = 24%..76%) for ariq / curb drop-off
    const nearY0 = Math.floor(ANALYZE_H * 0.78);
    const nearX0 = Math.floor(ANALYZE_W * 0.24);
    const nearX1 = Math.floor(ANALYZE_W * 0.76);
    let nearFreeCnt = 0;
    let nearTotCnt = 0;
    let darkVoidCnt = 0;

    // Shadow-tolerant color distance (blend absolute RGB diff + chromaticity diff)
    const refSum = Math.max(1, this.refR + this.refG + this.refB);
    const refCr = this.refR / refSum;
    const refCg = this.refG / refSum;

    for (let y = roiTop; y < roiBottom; y++) {
      for (let x = 1; x < ANALYZE_W - 1; x++) {
        const idx = (y * ANALYZE_W + x) * 4;
        const r = img[idx], g = img[idx + 1], b = img[idx + 2];
        const rgbDist = Math.abs(r - this.refR) + Math.abs(g - this.refG) + Math.abs(b - this.refB);
        const sum = Math.max(1, r + g + b);
        const chromaDist = (Math.abs(r / sum - refCr) + Math.abs(g / sum - refCg)) * 280;

        // 2D edge magnitude (catches BOTH vertical obstacles & horizontal ariq/curb lips!)
        const idxL = (y * ANALYZE_W + (x - 1)) * 4;
        const idxR = (y * ANALYZE_W + (x + 1)) * 4;
        const idxU = ((y - 1) * ANALYZE_W + x) * 4;
        const idxD = ((y + 1) * ANALYZE_W + x) * 4;
        const lumaL = (img[idxL] + img[idxL + 1] + img[idxL + 2]) / 3;
        const lumaR = (img[idxR] + img[idxR + 1] + img[idxR + 2]) / 3;
        const lumaU = (img[idxU] + img[idxU + 1] + img[idxU + 2]) / 3;
        const lumaD = (img[idxD] + img[idxD + 1] + img[idxD + 2]) / 3;
        const edgeX = Math.abs(lumaR - lumaL);
        const edgeY = Math.abs(lumaD - lumaU);
        const edge = Math.max(edgeX, edgeY * 1.15);

        // Dark-void guard: never treat very dark holes/ditches (sum < 120 when road is bright) as harmless shadow
        const isDarkVoid = sum < 120 && refSum > 190;
        const isShadowSameSurface = !isDarkVoid && chromaDist < 36 && edge < 34 && sum >= 120 && sum < refSum * 1.15;
        const isObstacle = isDarkVoid || (!isShadowSameSurface && (rgbDist > this.colorThresh || edge > this.edgeThresh));

        const sec = Math.min(NUM_SECTORS - 1, Math.floor(x / sectorW));
        totCnt[sec]++;
        if (!isObstacle) {
          freeCnt[sec]++;
        } else {
          anomalyMask[y * ANALYZE_W + x] = 1;
        }

        if (y >= nearY0 && x >= nearX0 && x <= nearX1) {
          nearTotCnt++;
          if (!isObstacle) nearFreeCnt++;
          if (isDarkVoid) darkVoidCnt++;
        }
      }
    }

    const nearFreePct = nearTotCnt > 0 ? Math.round((nearFreeCnt * 100) / nearTotCnt) : 100;
    const darkVoidPct = nearTotCnt > 0 ? Math.round((darkVoidCnt * 100) / nearTotCnt) : 0;
    const cliffRisk = nearFreePct < 58 || darkVoidPct > 28;

    const nextSectors = [];
    for (let s = 0; s < NUM_SECTORS; s++) {
      const pct = totCnt[s] > 0 ? Math.round((freeCnt[s] * 100) / totCnt[s]) : 100;
      nextSectors.push(pct);
    }
    this.sectors = nextSectors;

    // Ground Litter Blob Detector on grid cells (8x8 px cells inside central sidewalk ROI)
    const blobDet = this._detectGroundBlob(anomalyMask, roiTop, roiBottom);
    if (blobDet) {
      this.blobStreak = Math.min(10, this.blobStreak + 1);
      this.lastBlobCandidate = blobDet;
    } else {
      this.blobStreak = Math.max(0, this.blobStreak - 1);
      if (this.blobStreak === 0) this.lastBlobCandidate = null;
    }

    // Trigger async COCO-SSD inference on 320x240 canvas (~every 850 ms) only when FPS allows
    const nowMs = performance.now();
    if (allowAi && this.cocoModel && !this.cocoBusy && (nowMs - this.lastCocoMs) > 850) {
      this.cocoBusy = true;
      this.lastCocoMs = nowMs;
      this.aiCtx.drawImage(sourceEl, 0, 0, AI_W, AI_H);
      this.cocoModel.detect(this.aiCanvas, 10, this.minConf)
        .then((preds) => {
          const mapped = [];
          for (const p of preds) {
            const [bx, by, bw, bh] = p.bbox;
            const norm = [bx / AI_W, by / AI_H, bw / AI_W, bh / AI_H];
            const bottomY = norm[1] + norm[3];
            if (HAZARD_CLASSES.has(p.class) && bottomY > 0.35) {
              mapped.push({
                label: p.class,
                confidence: p.score,
                bbox: norm,
                kind: "hazard",
                source: "coco",
              });
            } else if (LITTER_CLASSES.has(p.class) && bottomY > 0.28) {
              mapped.push({
                label: p.class,
                confidence: p.score,
                bbox: norm,
                kind: "litter",
                source: "coco",
              });
            }
          }
          this.detections = mapped;
        })
        .catch(() => {})
        .finally(() => {
          this.cocoBusy = false;
        });
    }

    const allDets = [...(simExtraDetections || this.detections)];
    if (!simExtraDetections && this.blobStreak >= 3 && this.lastBlobCandidate && this.lastBlobCandidate.confidence >= this.minConf) {
      allDets.push(this.lastBlobCandidate);
    }

    let hasHazard = false;
    let litterCandidate = null;

    for (const d of allDets) {
      const [bx, by, bw, bh] = d.bbox;
      const cx = bx + bw / 2;
      const bottomY = by + bh;
      if (d.kind === "hazard" && cx > 0.22 && cx < 0.78 && bottomY > 0.56) {
        hasHazard = true;
      }
      if (d.kind === "litter" && bottomY > 0.28) {
        if (!litterCandidate || d.confidence > litterCandidate.confidence) {
          litterCandidate = d;
        }
      }
    }

    return {
      sectors: this.sectors,
      hasHazard,
      litterCandidate,
      detections: allDets,
      nearFreePct,
      cliffRisk,
      cocoStatus: this.cocoStatus,
      cocoReady: Boolean(this.cocoModel),
    };
  }

  _detectGroundBlob(mask, roiTop, roiBottom) {
    // Coarse 8x8 px grid inside central ground corridor (avoid edges/curbs)
    const cell = 8;
    const xStart = Math.floor(ANALYZE_W * 0.18);
    const xEnd = Math.floor(ANALYZE_W * 0.82);
    const yStart = Math.max(roiTop + 8, Math.floor(ANALYZE_H * 0.52));
    const yEnd = roiBottom - 4;
    const cols = Math.floor((xEnd - xStart) / cell);
    const rows = Math.floor((yEnd - yStart) / cell);
    if (cols <= 2 || rows <= 2) return null;

    const gridSize = cols * rows;
    if (this._blobGrid.length < gridSize) {
      this._blobGrid = new Uint8Array(gridSize);
      this._blobVisited = new Uint8Array(gridSize);
    }
    const grid = this._blobGrid;
    const visited = this._blobVisited;
    grid.fill(0, 0, gridSize);
    visited.fill(0, 0, gridSize);
    for (let gy = 0; gy < rows; gy++) {
      for (let gx = 0; gx < cols; gx++) {
        let hits = 0;
        for (let dy = 0; dy < cell; dy++) {
          for (let dx = 0; dx < cell; dx++) {
            const px = xStart + gx * cell + dx;
            const py = yStart + gy * cell + dy;
            if (mask[py * ANALYZE_W + px]) hits++;
          }
        }
        if (hits >= cell * cell * 0.32) {
          grid[gy * cols + gx] = 1;
        }
      }
    }

    // BFS connected components for isolated compact anomalies
    let best = null;
    for (let gy = 0; gy < rows; gy++) {
      for (let gx = 0; gx < cols; gx++) {
        const idx = gy * cols + gx;
        if (!grid[idx] || visited[idx]) continue;
        const queue = [[gx, gy]];
        visited[idx] = 1;
        let minX = gx, maxX = gx, minY = gy, maxY = gy, count = 0;
        while (queue.length > 0) {
          const [cx, cy] = queue.pop();
          count++;
          if (cx < minX) minX = cx;
          if (cx > maxX) maxX = cx;
          if (cy < minY) minY = cy;
          if (cy > maxY) maxY = cy;
          for (const [nx, ny] of [[cx + 1, cy], [cx - 1, cy], [cx, cy + 1], [cx, cy - 1]]) {
            if (nx < 0 || ny < 0 || nx >= cols || ny >= rows) continue;
            const ni = ny * cols + nx;
            if (grid[ni] && !visited[ni]) {
              visited[ni] = 1;
              queue.push([nx, ny]);
            }
          }
        }
        // Isolated small/medium trash object: 1..14 cells and not touching outer frame border
        const touchesBorder = minX === 0 || maxX === cols - 1 || minY === 0;
        const areaFrac = count / (cols * rows);
        if (!touchesBorder && count >= 1 && areaFrac >= 0.008 && areaFrac <= 0.14) {
          const bx = (xStart + minX * cell) / ANALYZE_W;
          const by = (yStart + minY * cell) / ANALYZE_H;
          const bw = ((maxX - minX + 1) * cell) / ANALYZE_W;
          const bh = ((maxY - minY + 1) * cell) / ANALYZE_H;
          const conf = Math.min(0.88, 0.48 + count * 0.04);
          if (!best || conf > best.confidence) {
            best = {
              label: "chiqindi_obyekt",
              confidence: Number(conf.toFixed(2)),
              bbox: [bx, by, bw, bh],
              kind: "litter",
              source: "blob",
            };
          }
        }
      }
    }
    return best;
  }

  /**
   * Draws 5-sector free-space overlay, bounding boxes, and optional GPS/heading stamp.
   */
  drawOverlay(ctx, w, h, analysis, stampText = "") {
    if (!ctx || !analysis) return;
    const sectors = analysis.sectors || [100, 100, 100, 100, 100];
    const sw = w / NUM_SECTORS;

    // 5-sector vertical bars along bottom
    for (let i = 0; i < NUM_SECTORS; i++) {
      const pct = sectors[i];
      const barH = Math.round((pct / 100) * h * 0.14);
      const color = pct >= 65 ? "rgba(63,185,80,0.45)" : pct >= 45 ? "rgba(210,153,34,0.55)" : "rgba(248,81,73,0.60)";
      ctx.fillStyle = color;
      ctx.fillRect(i * sw + 2, h - barH - 2, sw - 4, barH);
      ctx.strokeStyle = "rgba(255,255,255,0.22)";
      ctx.strokeRect(i * sw + 2, h * 0.86, sw - 4, h * 0.14 - 2);
      ctx.fillStyle = "#fff";
      ctx.font = `bold ${Math.max(11, Math.round(h * 0.042))}px sans-serif`;
      ctx.textAlign = "center";
      ctx.fillText(`${pct}%`, i * sw + sw / 2, h - 6);
    }

    // Detection bounding boxes
    for (const d of analysis.detections || []) {
      const [bx, by, bw, bh] = d.bbox;
      const x = bx * w, y = by * h, rw = bw * w, rh = bh * h;
      const isHazard = d.kind === "hazard";
      ctx.strokeStyle = isHazard ? "#ff4d4f" : "#fadb14";
      ctx.lineWidth = Math.max(2, Math.round(w * 0.005));
      ctx.strokeRect(x, y, rw, rh);
      const tag = `${d.label} ${Math.round((d.confidence || 0) * 100)}%`;
      ctx.font = `bold ${Math.max(11, Math.round(h * 0.04))}px sans-serif`;
      const tw = ctx.measureText(tag).width + 8;
      ctx.fillStyle = isHazard ? "rgba(218,54,51,0.88)" : "rgba(210,153,34,0.92)";
      ctx.fillRect(x, Math.max(0, y - 18), tw, 18);
      ctx.fillStyle = isHazard ? "#fff" : "#111";
      ctx.textAlign = "left";
      ctx.fillText(tag, x + 4, Math.max(13, y - 5));
    }

    if (analysis.cliffRisk) {
      ctx.fillStyle = "rgba(218,54,51,0.88)";
      ctx.fillRect(0, 26, w, 24);
      ctx.fillStyle = "#fff";
      ctx.font = "bold 13px sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("ARIQ / CHET XAVFI! — TO'XTATILDI", w / 2, 43);
    }

    if (stampText) {
      ctx.fillStyle = "rgba(0,0,0,0.58)";
      ctx.fillRect(0, 0, w, 24);
      ctx.fillStyle = "#e6edf3";
      ctx.font = "12px monospace";
      ctx.textAlign = "left";
      ctx.fillText(stampText, 8, 16);
    }
  }
}
