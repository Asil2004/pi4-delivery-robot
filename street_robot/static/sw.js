const SHELL_CACHE = "street-robot-shell-v4";
const AI_CACHE = "street-robot-ai-v1";
const KEEP_CACHES = new Set([SHELL_CACHE, AI_CACHE]);
const MAX_AI_CACHE_ENTRIES = 40;

const APP_SHELL = [
  "/robot",
  "/manifest.json",
  "/static/icons/icon-192.png",
  "/static/icons/icon-512.png",
  "/static/js/nav_engine.js",
  "/static/js/mission_fsm.js",
  "/static/js/vision_engine.js",
  "/static/js/ble_bridge.js",
  "/static/js/offline_queue.js",
  "/static/js/sim_world.js",
];

async function pruneOldCaches() {
  const keys = await caches.keys();
  await Promise.all(keys.filter((k) => !KEEP_CACHES.has(k)).map((k) => caches.delete(k)));
  const aiCache = await caches.open(AI_CACHE);
  const aiKeys = await aiCache.keys();
  if (aiKeys.length > MAX_AI_CACHE_ENTRIES) {
    await Promise.all(aiKeys.slice(0, aiKeys.length - MAX_AI_CACHE_ENTRIES).map((req) => aiCache.delete(req)));
  }
}

self.addEventListener("install", (event) => {
  event.waitUntil(
    caches.open(SHELL_CACHE).then((cache) => cache.addAll(APP_SHELL)).catch(() => {})
  );
  self.skipWaiting();
});

self.addEventListener("activate", (event) => {
  event.waitUntil(pruneOldCaches());
  self.clients.claim();
});

self.addEventListener("message", (event) => {
  const msg = event.data || {};
  if (msg.type === "PRUNE_CACHE") {
    event.waitUntil(pruneOldCaches());
  } else if (msg.type === "CLEAR_SHELL_CACHE") {
    event.waitUntil(
      caches.delete(SHELL_CACHE)
        .then(() => caches.open(SHELL_CACHE).then((c) => c.addAll(APP_SHELL)))
        .then(() => pruneOldCaches())
        .catch(() => {})
    );
  }
});

self.addEventListener("fetch", (event) => {
  const url = new URL(event.request.url);
  // Never cache API calls, MJPEG streams, SSE, or litter photos
  if (url.pathname.startsWith("/api/")) return;

  // Cache TF.js / COCO-SSD CDN bundles in AI_CACHE for 100% offline reuse
  const isTfCdn = url.hostname.includes("cdn.jsdelivr.net") ||
                  url.hostname.includes("storage.googleapis.com") ||
                  url.hostname.includes("tfhub.dev");

  if (isTfCdn) {
    event.respondWith(
      caches.open(AI_CACHE).then(async (cache) => {
        const cached = await cache.match(event.request);
        if (cached) return cached;
        try {
          const resp = await fetch(event.request);
          if (resp.ok) cache.put(event.request, resp.clone());
          return resp;
        } catch (_err) {
          return cached || Response.error();
        }
      })
    );
    return;
  }

  if (event.request.method === "GET" && url.origin === self.location.origin) {
    event.respondWith(
      fetch(event.request)
        .then((resp) => {
          if (resp.ok) {
            const copy = resp.clone();
            caches.open(SHELL_CACHE).then((c) => c.put(event.request, copy)).catch(() => {});
          }
          return resp;
        })
        .catch(() => caches.match(event.request))
    );
  }
});
