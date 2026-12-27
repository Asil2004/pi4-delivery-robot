/**
 * offline_queue.js — IndexedDB persistent queue for offline litter photo + GPS reports.
 * Never loses a litter report when 4G drops on the street; retries automatically when online.
 */

const DB_NAME = "street_robot_queue_db";
const DB_VERSION = 1;
const STORE_NAME = "pending_reports";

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
    await this.refreshCount();
    this._timer = setInterval(() => this.flush(), 3000);
    window.addEventListener("online", () => this.flush());
  }

  async enqueue(report) {
    if (!this.db) await this.init();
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
        const resp = await fetch(this.uploadUrl, {
          method: "POST",
          headers: this.getHeaders(),
          body: JSON.stringify(item),
        });
        if (resp.ok) {
          const data = await resp.json().catch(() => ({}));
          await this._delete(item.id);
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
      // Offline / tunnel temporary glitch: keep items safely in IndexedDB
    } finally {
      this.syncing = false;
    }
  }
}
