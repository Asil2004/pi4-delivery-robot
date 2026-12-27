const CACHE_NAME = "street-robot-v2";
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

self.addEventListener("install", (event) => {
  event.waitUntil(
    caches.open(CACHE_NAME).then((cache) => cache.addAll(APP_SHELL)).catch(() => {})
  );
  self.skipWaiting();
});

self.addEventListener("activate", (event) => {
  event.waitUntil(
    caches.keys().then((keys) =>
      Promise.all(keys.filter((k) => k !== CACHE_NAME).map((k) => caches.delete(k)))
    )
  );
  self.clients.claim();
});

self.addEventListener("fetch", (event) => {
  const url = new URL(event.request.url);
  // Never cache API calls or SSE streams
  if (url.pathname.startsWith("/api/")) return;

  // Cache TF.js / COCO-SSD CDN bundles opportunistically for offline reuse
  const isTfCdn = url.hostname.includes("cdn.jsdelivr.net") ||
                  url.hostname.includes("storage.googleapis.com") ||
                  url.hostname.includes("tfhub.dev");

  if (isTfCdn) {
    event.respondWith(
      caches.open(CACHE_NAME).then(async (cache) => {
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
            caches.open(CACHE_NAME).then((c) => c.put(event.request, copy)).catch(() => {});
          }
          return resp;
        })
        .catch(() => caches.match(event.request))
    );
  }
});
