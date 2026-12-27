/**
 * vision_engine.js — 100% offline smartphone camera vision engine.
 *
 * Layer 1: Fast 5-sector sidewalk/road free-space & ariq/curb cliff analyzer (160x120).
 * Layer 2:
 *   - Lazy-loaded TensorFlow.js COCO-SSD (320x240 WebGL GPU, graceful offline fallback)
 *   - Local-contrast Ground Litter Blob Detector (catches wrappers on asphalt & bright paper on concrete,
 *     rejects empty concrete noise & car-wheel/hazard overlaps)
 *   - Ariq Litter Detector (finds bright/colored bottles & trash inside dark drainage trenches/ariqs)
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

function overlapsHazard(bbox, hazards) {
  if (!hazards || hazards.length === 0) return false;
  const [bx, by, bw, bh] = bbox;
  const cx = bx + bw / 2;
  const cy = by + bh / 2;
  const area = Math.max(1e-6, bw * bh);
  for (const h of hazards) {
    const [hx, hy, hw, hh] = h.bbox;
    // Expanded 1.15x hazard center check
    const padX = hw * 0.075;
    const padY = hh * 0.075;
    if (cx >= hx - padX && cx <= hx + hw + padX && cy >= hy - padY && cy <= hy + hh + padY) {
      return true;
    }
    const ix0 = Math.max(bx, hx);
    const iy0 = Math.max(by, hy);
    const ix1 = Math.min(bx + bw, hx + hw);
    const iy1 = Math.min(by + bh, hy + hh);
    if (ix1 > ix0 && iy1 > iy0) {
      const inter = (ix1 - ix0) * (iy1 - iy0);
      const union = area + hw * hh - inter;
      if (inter / area > 0.35 || inter / Math.max(1e-6, union) > 0.15) {
        return true;
      }
    }
  }
  return false;
}

/**
 * Pure pixel analyzer (DOM-free — runs identically in Browser & Node.js unit tests).
 */
export function analyzeFramePixels(rgba, w, h, ref, params = {}, existingDets = [], bufs = null) {
  const colorThresh = params.colorThresh ?? 105;
  const edgeThresh = params.edgeThresh ?? 58;
  const minConf = params.minConf ?? 0.35;

  const refR = ref?.r ?? 120;
  const refG = ref?.g ?? 120;
  const refB = ref?.b ?? 120;
  const refSum = Math.max(1, refR + refG + refB);
  const refCr = refR / refSum;
  const refCg = refG / refSum;

  const roiTop = Math.floor(h * 0.40);
  const roiBottom = h - 2;
  const sectorW = w / NUM_SECTORS;

  const pxCount = w * h;
  const freeCnt = bufs?.freeCnt ?? new Int32Array(NUM_SECTORS);
  const totCnt = bufs?.totCnt ?? new Int32Array(NUM_SECTORS);
  const anomalyMask = bufs?.anomalyMask ?? new Uint8Array(pxCount);
  const darkVoidMask = bufs?.darkVoidMask ?? new Uint8Array(pxCount);
  const lumaArr = bufs?.lumaArr ?? new Uint8Array(pxCount);
  freeCnt.fill(0);
  totCnt.fill(0);
  anomalyMask.fill(0);
  darkVoidMask.fill(0);

  // Near-field bumper strip (y = 78%..98%, x = 24%..76%) for ariq / curb drop-off
  const nearY0 = Math.floor(h * 0.78);
  const nearX0 = Math.floor(w * 0.24);
  const nearX1 = Math.floor(w * 0.76);
  let nearFreeCnt = 0;
  let nearTotCnt = 0;
  let darkVoidCnt = 0;

  // Precompute luma for clean 2D edge + dark void checks
  for (let i = 0, p = 0; p < pxCount; i += 4, p++) {
    lumaArr[p] = (rgba[i] + rgba[i + 1] + rgba[i + 2]) / 3;
  }

  for (let y = roiTop; y < roiBottom; y++) {
    const rowOff = y * w;
    for (let x = 1; x < w - 1; x++) {
      const p = rowOff + x;
      const idx = p * 4;
      const r = rgba[idx], g = rgba[idx + 1], b = rgba[idx + 2];
      const rgbDist = Math.abs(r - refR) + Math.abs(g - refG) + Math.abs(b - refB);
      const sum = Math.max(1, r + g + b);
      const chromaDist = (Math.abs(r / sum - refCr) + Math.abs(g / sum - refCg)) * 280;

      const edgeX = Math.abs(lumaArr[p + 1] - lumaArr[p - 1]);
      const edgeY = Math.abs(lumaArr[p + w] - lumaArr[p - w]);
      const edge = Math.max(edgeX, edgeY * 1.15);

      const isDarkVoid = sum < 135 && refSum > 190;
      if (isDarkVoid || sum < 108) {
        darkVoidMask[p] = 1;
      }

      // Bright paper/silver wrapper peak OR colorful object on neutral concrete/asphalt
      const isBrightPeak = (sum - refSum) > 110 && edge > 18;
      const isColorPeak = chromaDist > 52 && sum > 80;

      const isShadowSameSurface = !isDarkVoid && chromaDist < 36 && edge < 34 && sum >= 120 && sum < refSum * 1.15;
      const isObstacle = isDarkVoid || (!isShadowSameSurface && (rgbDist > colorThresh || edge > edgeThresh || isBrightPeak || isColorPeak));

      const sec = Math.min(NUM_SECTORS - 1, Math.floor(x / sectorW));
      totCnt[sec]++;
      if (!isObstacle) {
        freeCnt[sec]++;
      } else {
        anomalyMask[p] = 1;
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

  const sectors = [];
  for (let s = 0; s < NUM_SECTORS; s++) {
    sectors.push(totCnt[s] > 0 ? Math.round((freeCnt[s] * 100) / totCnt[s]) : 100);
  }

  const hazards = (existingDets || []).filter((d) => d.kind === "hazard");

  // 1) Local-contrast Ground Litter Blob Detector (rejects empty concrete & hazard overlaps)
  const groundBlob = _detectGroundBlobLocal(rgba, lumaArr, anomalyMask, w, h, roiTop, roiBottom, hazards, minConf, bufs);

  // 2) Ariq / Drainage-Trench Litter Detector (bright/colored trash inside dark voids)
  const ariqBlob = _detectAriqLitter(rgba, lumaArr, darkVoidMask, w, h, hazards, minConf);

  return {
    sectors,
    nearFreePct,
    cliffRisk,
    groundBlob,
    ariqBlob,
  };
}

function _detectGroundBlobLocal(rgba, lumaArr, mask, w, h, roiTop, roiBottom, hazards, minConf, bufs) {
  const cell = 5;
  const xStart = Math.floor(w * 0.14);
  const xEnd = Math.floor(w * 0.86);
  const yStart = Math.max(roiTop + 2, Math.floor(h * 0.44));
  const yEnd = Math.min(roiBottom - 4, Math.floor(h * 0.84));
  const cols = Math.floor((xEnd - xStart) / cell);
  const rows = Math.floor((yEnd - yStart) / cell);
  if (cols <= 3 || rows <= 3) return null;

  const gridSize = cols * rows;
  const grid = (bufs?.blobGrid && bufs.blobGrid.length >= gridSize) ? bufs.blobGrid : new Uint8Array(gridSize);
  const visited = (bufs?.blobVisited && bufs.blobVisited.length >= gridSize) ? bufs.blobVisited : new Uint8Array(gridSize);
  grid.fill(0, 0, gridSize);
  visited.fill(0, 0, gridSize);

  for (let gy = 0; gy < rows; gy++) {
    for (let gx = 0; gx < cols; gx++) {
      let hits = 0;
      for (let dy = 0; dy < cell; dy++) {
        const py = yStart + gy * cell + dy;
        for (let dx = 0; dx < cell; dx++) {
          const px = xStart + gx * cell + dx;
          if (mask[py * w + px]) hits++;
        }
      }
      if (hits >= cell * cell * 0.24) {
        grid[gy * cols + gx] = 1;
      }
    }
  }

  let best = null;
  for (let gy = 0; gy < rows; gy++) {
    for (let gx = 0; gx < cols; gx++) {
      const idx = gy * cols + gx;
      if (!grid[idx] || visited[idx]) continue;
      const queue = [[gx, gy]];
      visited[idx] = 1;
      let minX = gx, maxX = gx, minY = gy, maxY = gy, count = 0;
      let bR = 0, bG = 0, bB = 0, bN = 0, bMinL = 255, bMaxL = 0;

      while (queue.length > 0) {
        const [cx, cy] = queue.pop();
        count++;
        if (cx < minX) minX = cx;
        if (cx > maxX) maxX = cx;
        if (cy < minY) minY = cy;
        if (cy > maxY) maxY = cy;

        for (let dy = 0; dy < cell; dy++) {
          const py = yStart + cy * cell + dy;
          for (let dx = 0; dx < cell; dx++) {
            const px = xStart + cx * cell + dx;
            const p = py * w + px;
            const i4 = p * 4;
            bR += rgba[i4]; bG += rgba[i4 + 1]; bB += rgba[i4 + 2]; bN++;
            const lv = lumaArr[p];
            if (lv < bMinL) bMinL = lv;
            if (lv > bMaxL) bMaxL = lv;
          }
        }

        for (const [nx, ny] of [[cx + 1, cy], [cx - 1, cy], [cx, cy + 1], [cx, cy - 1]]) {
          if (nx < 0 || ny < 0 || nx >= cols || ny >= rows) continue;
          const ni = ny * cols + nx;
          if (grid[ni] && !visited[ni]) {
            visited[ni] = 1;
            queue.push([nx, ny]);
          }
        }
      }

      const touchesBorder = minX === 0 || maxX === cols - 1 || minY === 0;
      const areaFrac = count / gridSize;
      if (touchesBorder || areaFrac < 0.004 || areaFrac > 0.14 || bN === 0) continue;

      // Measure 1-cell clean road ring around the cluster (local contrast verification!)
      let ringR = 0, ringG = 0, ringB = 0, ringN = 0, ringClean = 0;
      const rx0 = Math.max(0, minX - 1), rx1 = Math.min(cols - 1, maxX + 1);
      const ry0 = Math.max(0, minY - 1), ry1 = Math.min(rows - 1, maxY + 1);
      for (let ry = ry0; ry <= ry1; ry++) {
        for (let rx = rx0; rx <= rx1; rx++) {
          if (rx >= minX && rx <= maxX && ry >= minY && ry <= maxY) continue;
          const isCleanCell = grid[ry * cols + rx] === 0;
          if (isCleanCell) ringClean++;
          for (let dy = 0; dy < cell; dy += 2) {
            const py = yStart + ry * cell + dy;
            for (let dx = 0; dx < cell; dx += 2) {
              const px = xStart + rx * cell + dx;
              const i4 = (py * w + px) * 4;
              ringR += rgba[i4]; ringG += rgba[i4 + 1]; ringB += rgba[i4 + 2]; ringN++;
            }
          }
        }
      }

      const ringTotalCells = (rx1 - rx0 + 1) * (ry1 - ry0 + 1) - (maxX - minX + 1) * (maxY - minY + 1);
      const cleanRingFrac = ringTotalCells > 0 ? ringClean / ringTotalCells : 0;
      if (ringN === 0 || cleanRingFrac < 0.55) continue;

      const avgBR = bR / bN, avgBG = bG / bN, avgBB = bB / bN;
      const avgRR = ringR / ringN, avgRG = ringG / ringN, avgRB = ringB / ringN;
      const blobLuma = (avgBR + avgBG + avgBB) / 3;
      const ringLuma = (avgRR + avgRG + avgRB) / 3;
      const localLumaDiff = Math.abs(blobLuma - ringLuma);
      const localRgbDiff = Math.abs(avgBR - avgRR) + Math.abs(avgBG - avgRG) + Math.abs(avgBB - avgRB);

      const bSum = Math.max(1, avgBR + avgBG + avgBB);
      const rSum = Math.max(1, avgRR + avgRG + avgRB);
      const localChromaDiff = (Math.abs(avgBR / bSum - avgRR / rSum) + Math.abs(avgBG / bSum - avgRG / rSum)) * 280;
      const innerSpread = bMaxL - bMinL;

      // Reject flat empty concrete / weak noise patches; catch high-contrast printed/white packets!
      const strongContrast = (
        localLumaDiff >= 26 ||
        localChromaDiff >= 32 ||
        localRgbDiff >= 54 ||
        (innerSpread >= 78 && cleanRingFrac >= 0.70)
      );
      if (!strongContrast) continue;
      if (count === 1 && localLumaDiff < 36 && localChromaDiff < 38 && innerSpread < 105) continue;

      const bx = (xStart + minX * cell) / w;
      const by = (yStart + minY * cell) / h;
      const bw = ((maxX - minX + 1) * cell) / w;
      const bh = ((maxY - minY + 1) * cell) / h;
      const bbox = [bx, by, bw, bh];
      if (overlapsHazard(bbox, hazards)) continue;

      const scoreBoost = Math.min(0.28, (localLumaDiff / 140) + (localChromaDiff / 220) + (innerSpread / 320));
      const conf = Number(Math.min(0.92, 0.50 + Math.min(0.14, count * 0.025) + scoreBoost).toFixed(2));
      if (conf < minConf) continue;

      if (!best || conf > best.confidence) {
        best = {
          label: "chiqindi_obyekt",
          confidence: conf,
          bbox,
          kind: "litter",
          source: "blob",
        };
      }
    }
  }
  return best;
}

function _detectAriqLitter(rgba, lumaArr, darkVoidMask, w, h, hazards, minConf) {
  // Scan inside dark drainage trench / ariq areas for bright or color-saturated objects (e.g. plastic bottles)
  const cell = 4;
  const xStart = 4;
  const xEnd = w - 4;
  const yStart = Math.floor(h * 0.36);
  const yEnd = Math.floor(h * 0.88);
  const cols = Math.floor((xEnd - xStart) / cell);
  const rows = Math.floor((yEnd - yStart) / cell);
  if (cols <= 4 || rows <= 4) return null;

  const gridSize = cols * rows;
  const objGrid = new Uint8Array(gridSize);
  const voidGrid = new Uint8Array(gridSize);
  const visited = new Uint8Array(gridSize);

  let totalVoidCells = 0;
  for (let gy = 0; gy < rows; gy++) {
    for (let gx = 0; gx < cols; gx++) {
      let voidPx = 0;
      let brightSatPx = 0;
      let totalPx = 0;
      for (let dy = 0; dy < cell; dy++) {
        const py = yStart + gy * cell + dy;
        for (let dx = 0; dx < cell; dx++) {
          const px = xStart + gx * cell + dx;
          const p = py * w + px;
          totalPx++;
          if (darkVoidMask[p]) {
            voidPx++;
          } else {
            const i4 = p * 4;
            const r = rgba[i4], g = rgba[i4 + 1], b = rgba[i4 + 2];
            const mx = Math.max(r, g, b);
            const mn = Math.min(r, g, b);
            const sat = mx > 0 ? (mx - mn) / mx : 0;
            const lv = lumaArr[p];
            // Bright label/plastic OR saturated bottle color (blue/teal/green/orange/red)
            if ((sat >= 0.24 && lv >= 42) || lv >= 122) {
              brightSatPx++;
            }
          }
        }
      }
      const gi = gy * cols + gx;
      if (voidPx >= totalPx * 0.55) {
        voidGrid[gi] = 1;
        totalVoidCells++;
      } else if (brightSatPx >= totalPx * 0.28) {
        objGrid[gi] = 1;
      }
    }
  }

  // Only activate ariq litter scan when a real dark trench region is visible (>= 12 dark cells)
  if (totalVoidCells < 12) return null;

  let best = null;
  for (let gy = 1; gy < rows - 1; gy++) {
    for (let gx = 1; gx < cols - 1; gx++) {
      const idx = gy * cols + gx;
      if (!objGrid[idx] || visited[idx]) continue;
      const queue = [[gx, gy]];
      visited[idx] = 1;
      let minX = gx, maxX = gx, minY = gy, maxY = gy, count = 0;
      let satHits = 0;

      while (queue.length > 0) {
        const [cx, cy] = queue.pop();
        count++;
        if (cx < minX) minX = cx;
        if (cx > maxX) maxX = cx;
        if (cy < minY) minY = cy;
        if (cy > maxY) maxY = cy;

        // Check saturation richness inside cluster
        const px = xStart + cx * cell + 2;
        const py = yStart + cy * cell + 2;
        const i4 = (py * w + px) * 4;
        const mx = Math.max(rgba[i4], rgba[i4 + 1], rgba[i4 + 2]);
        const mn = Math.min(rgba[i4], rgba[i4 + 1], rgba[i4 + 2]);
        if (mx > 0 && (mx - mn) / mx >= 0.24) satHits++;

        for (const [nx, ny] of [[cx + 1, cy], [cx - 1, cy], [cx, cy + 1], [cx, cy - 1]]) {
          if (nx < 0 || ny < 0 || nx >= cols || ny >= rows) continue;
          const ni = ny * cols + nx;
          if (objGrid[ni] && !visited[ni]) {
            visited[ni] = 1;
            queue.push([nx, ny]);
          }
        }
      }

      if (count < 2 || count > 28) continue;

      // Must be surrounded substantially by DARK ARIQU/TRENCH cells (prevents flagging sidewalks outside ariq!)
      let ringVoid = 0, ringTot = 0;
      const rx0 = Math.max(0, minX - 2), rx1 = Math.min(cols - 1, maxX + 2);
      const ry0 = Math.max(0, minY - 2), ry1 = Math.min(rows - 1, maxY + 2);
      for (let ry = ry0; ry <= ry1; ry++) {
        for (let rx = rx0; rx <= rx1; rx++) {
          if (rx >= minX && rx <= maxX && ry >= minY && ry <= maxY) continue;
          ringTot++;
          if (voidGrid[ry * cols + rx]) ringVoid++;
        }
      }
      const voidRingFrac = ringTot > 0 ? ringVoid / ringTot : 0;
      if (voidRingFrac < 0.42) continue;

      const bx = (xStart + minX * cell) / w;
      const by = (yStart + minY * cell) / h;
      const bw = ((maxX - minX + 1) * cell) / w;
      const bh = ((maxY - minY + 1) * cell) / h;
      const bbox = [bx, by, bw, bh];
      if (overlapsHazard(bbox, hazards)) continue;

      const colorBonus = satHits > 0 ? 0.14 : 0.0;
      const conf = Number(Math.min(0.92, 0.58 + voidRingFrac * 0.22 + colorBonus).toFixed(2));
      if (conf < minConf) continue;

      if (!best || conf > best.confidence) {
        best = {
          label: "ariq_chiqindi",
          confidence: conf,
          bbox,
          kind: "litter",
          source: "ariq",
        };
      }
    }
  }
  return best;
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
    this.detections = [];
    this.blobStreak = 0;
    this.lastBlobCandidate = null;
    this.ariqStreak = 0;
    this.lastAriqCandidate = null;

    this.cocoModel = null;
    this.cocoStatus = "yuklanmagan";
    this.cocoBusy = false;
    this.lastCocoMs = 0;

      // Pre-allocated typed buffers reused every vision tick (zero GC stutter!)
    this._bufs = {
      freeCnt: new Int32Array(NUM_SECTORS),
      totCnt: new Int32Array(NUM_SECTORS),
      anomalyMask: new Uint8Array(ANALYZE_W * ANALYZE_H),
      darkVoidMask: new Uint8Array(ANALYZE_W * ANALYZE_H),
      lumaArr: new Uint8Array(ANALYZE_W * ANALYZE_H),
      blobGrid: new Uint8Array(32 * 24),
      blobVisited: new Uint8Array(32 * 24),
    };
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

  analyze(sourceEl, simExtraDetections = null, allowAi = true) {
    if (!sourceEl) {
      return { sectors: this.sectors, hasHazard: false, litterCandidate: null, detections: [], nearFreePct: 100, cliffRisk: false };
    }
    this.ctx.drawImage(sourceEl, 0, 0, ANALYZE_W, ANALYZE_H);
    const img = this.ctx.getImageData(0, 0, ANALYZE_W, ANALYZE_H).data;

    if (!this.calibrated) {
      this.calibrateRoad(sourceEl);
    }

    const res = analyzeFramePixels(
      img,
      ANALYZE_W,
      ANALYZE_H,
      { r: this.refR, g: this.refG, b: this.refB },
      { colorThresh: this.colorThresh, edgeThresh: this.edgeThresh, minConf: this.minConf },
      simExtraDetections || this.detections,
      this._bufs
    );
    this.sectors = res.sectors;

    if (res.groundBlob) {
      this.blobStreak = Math.min(10, this.blobStreak + 1);
      this.lastBlobCandidate = res.groundBlob;
    } else {
      this.blobStreak = Math.max(0, this.blobStreak - 1);
      if (this.blobStreak === 0) this.lastBlobCandidate = null;
    }

    if (res.ariqBlob) {
      this.ariqStreak = Math.min(10, this.ariqStreak + 1);
      this.lastAriqCandidate = res.ariqBlob;
    } else {
      this.ariqStreak = Math.max(0, this.ariqStreak - 1);
      if (this.ariqStreak === 0) this.lastAriqCandidate = null;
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
              mapped.push({ label: p.class, confidence: p.score, bbox: norm, kind: "hazard", source: "coco" });
            } else if (LITTER_CLASSES.has(p.class) && bottomY > 0.28) {
              mapped.push({ label: p.class, confidence: p.score, bbox: norm, kind: "litter", source: "coco" });
            }
          }
          this.detections = mapped.slice(0, 12);
        })
        .catch(() => {})
        .finally(() => {
          this.cocoBusy = false;
        });
    }

    const allDets = [...(simExtraDetections || this.detections)];
    if (!simExtraDetections && this.ariqStreak >= 2 && this.lastAriqCandidate && this.lastAriqCandidate.confidence >= this.minConf) {
      allDets.push(this.lastAriqCandidate);
    }
    if (!simExtraDetections && this.blobStreak >= 2 && this.lastBlobCandidate && this.lastBlobCandidate.confidence >= this.minConf) {
      // Skip wet concrete rim blobs sitting right beside a confirmed ariq litter item
      let nearAriq = false;
      if (this.ariqStreak >= 2 && this.lastAriqCandidate) {
        const [gx, gy, gw, gh] = this.lastBlobCandidate.bbox;
        const [ax, ay, aw, ah] = this.lastAriqCandidate.bbox;
        const dist = Math.hypot((gx + gw / 2) - (ax + aw / 2), (gy + gh / 2) - (ay + ah / 2));
        nearAriq = dist < 0.16;
      }
      if (!nearAriq) allDets.push(this.lastBlobCandidate);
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
      nearFreePct: res.nearFreePct,
      cliffRisk: res.cliffRisk,
      cocoStatus: this.cocoStatus,
      cocoReady: Boolean(this.cocoModel),
    };
  }

  drawOverlay(ctx, w, h, analysis, stampText = "") {
    if (!ctx || !analysis) return;
    const sectors = analysis.sectors || [100, 100, 100, 100, 100];
    const sw = w / NUM_SECTORS;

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

    for (const d of analysis.detections || []) {
      const [bx, by, bw, bh] = d.bbox;
      const x = bx * w, y = by * h, rw = bw * w, rh = bh * h;
      const isHazard = d.kind === "hazard";
      const isAriq = d.source === "ariq";
      ctx.strokeStyle = isHazard ? "#ff4d4f" : (isAriq ? "#38bdf8" : "#fadb14");
      ctx.lineWidth = Math.max(2, Math.round(w * 0.005));
      ctx.strokeRect(x, y, rw, rh);
      const tag = `${d.label} ${Math.round((d.confidence || 0) * 100)}%`;
      ctx.font = `bold ${Math.max(11, Math.round(h * 0.04))}px sans-serif`;
      const tw = ctx.measureText(tag).width + 8;
      ctx.fillStyle = isHazard ? "rgba(218,54,51,0.88)" : (isAriq ? "rgba(2,132,199,0.92)" : "rgba(210,153,34,0.92)");
      ctx.fillRect(x, Math.max(0, y - 18), tw, 18);
      ctx.fillStyle = (isHazard || isAriq) ? "#fff" : "#111";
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
