/**
 * offline_queue.js — Bounded, timeout-safe IndexedDB queue for offline litter photo + GPS reports.
 * Never loses a litter report when 4G drops; never hangs on zombie sockets; auto-prunes old items.
 */

const DB_NAME = "street_robot_queue_db";
const DB_VERSION = 1;
const STORE_NAME = "pending_reports";
const MAX_QUEUE_ITEMS = 120;
const DEFAULT_MAX_AGE_MS = 7 * 24 * 60 * 60 * 1000;
const UPLOAD_TIMEOUT_MS = 12000;

export class OfflineReportQueue {
  constructor(opts = {}) {
    this.uploadUrl = opts.uploadUrl || "/api/litter/report";
    this.getHeaders = opts.getHeaders || (() => ({ "Content-Type": "application/json" }));
    this.isNetworkAllowed = opts.isNetworkAllowed || (() => navigator.onLine);
    this.onChange = opts.onChange || (() => {});
    this.onUploaded = opts.onUploaded || (() => {});
    this.db = null;
    this.syncing = false;
    this.pendingCount = 0;
    this.lastUploadMs = 0;
    this._timer = null;
  }

  async init() {
    this.db = await new Promise((resolve, reject) => {
      const req = indexedDB.open(DB_NAME, DB_VERSION);
      req.onupgradeneeded = () => {
        const db = req.result;
        if (!db.objectStoreNames.contains(STORE_NAME)) {
          db.createObjectStore(STORE_NAME, { keyPath: "id" });
        }
      };
      req.onsuccess = () => resolve(req.result);
      req.onerror = () => reject(req.error);
    });
    await this.pruneExpired(DEFAULT_MAX_AGE_MS);
    await this.refreshCount();
    if (this._timer) clearInterval(this._timer);
    this._timer = setInterval(() => this.flush(), 3000);
    window.addEventListener("online", () => this.flush());
  }

  async enqueue(report) {
    if (!this.db) await this.init();
    // Bounded FIFO cap so long offline runs never exhaust phone storage
    const all = await this._getAll();
    if (all.length >= MAX_QUEUE_ITEMS) {
      all.sort((a, b) => (a.timestamp || 0) - (b.timestamp || 0));
      const toDrop = all.slice(0, all.length - MAX_QUEUE_ITEMS + 1);
      for (const old of toDrop) {
        await this._delete(old.id);
      }
    }
    await new Promise((resolve, reject) => {
      const tx = this.db.transaction(STORE_NAME, "readwrite");
      tx.objectStore(STORE_NAME).put(report);
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error);
    });
    await this.refreshCount();
    // Try immediate upload without blocking caller
    this.flush();
  }

  async pruneExpired(maxAgeMs = DEFAULT_MAX_AGE_MS) {
    if (!this.db) return 0;
    const cutoff = Date.now() - maxAgeMs;
    const items = await this._getAll();
    let dropped = 0;
    for (const item of items) {
      if ((item.timestamp || 0) > 0 && item.timestamp < cutoff) {
        await this._delete(item.id);
        dropped += 1;
      }
    }
    if (dropped > 0) await this.refreshCount();
    return dropped;
  }

  getStats() {
    return {
      pendingCount: this.pendingCount,
      syncing: this.syncing,
      lastUploadMs: this.lastUploadMs,
    };
  }

  async _getAll() {
    if (!this.db) return [];
    return await new Promise((resolve, reject) => {
      const tx = this.db.transaction(STORE_NAME, "readonly");
      const req = tx.objectStore(STORE_NAME).getAll();
      req.onsuccess = () => resolve(req.result || []);
      req.onerror = () => reject(req.error);
    });
  }

  async _delete(id) {
    if (!this.db) return;
    await new Promise((resolve, reject) => {
      const tx = this.db.transaction(STORE_NAME, "readwrite");
      tx.objectStore(STORE_NAME).delete(id);
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error);
    });
  }

  async refreshCount() {
    const items = await this._getAll();
    this.pendingCount = items.length;
    this.onChange(this.pendingCount);
    return this.pendingCount;
  }

  async flush() {
    if (this.syncing || !this.db || !this.isNetworkAllowed()) return;
    this.syncing = true;
    try {
      const items = (await this._getAll()).sort((a, b) => (a.timestamp || 0) - (b.timestamp || 0));
      for (const item of items) {
        if (!this.isNetworkAllowed()) break;
        const ctrl = new AbortController();
        const timer = setTimeout(() => ctrl.abort(), UPLOAD_TIMEOUT_MS);
        let resp;
        try {
          resp = await fetch(this.uploadUrl, {
            method: "POST",
            headers: this.getHeaders(),
            body: JSON.stringify(item),
            signal: ctrl.signal,
          });
        } finally {
          clearTimeout(timer);
        }
        if (resp.ok) {
          const data = await resp.json().catch(() => ({}));
          await this._delete(item.id);
          this.lastUploadMs = Date.now();
          await this.refreshCount();
          this.onUploaded(item, data);
        } else if (resp.status >= 400 && resp.status < 500 && resp.status !== 401 && resp.status !== 429) {
          // Drop permanently malformed payload so queue does not jam forever
          await this._delete(item.id);
          await this.refreshCount();
        } else {
          break;
        }
      }
    } catch (_err) {
      // Offline / timeout / tunnel glitch: keep items safely in IndexedDB and retry later
    } finally {
      this.syncing = false;
    }
  }
}
