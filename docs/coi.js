// AeroLab cross-origin-isolation service worker.
//
// The v1.3 live CFD view runs the LBM solver on a core-owned thread
// (aero_lbm_live_* in the pthread WASM build, aerocore-mt.*). Emscripten
// pthreads need SharedArrayBuffer, which browsers only expose on
// cross-origin-isolated pages (COOP + COEP response headers). GitHub
// Pages cannot set those headers, so this service worker adds them to
// same-origin responses client-side. It does not cache anything; every
// request still goes to the network. If registration or isolation fails,
// the page detects it and falls back to the single-threaded build with
// the blocking solver run, labelled as such.
self.addEventListener("install", () => self.skipWaiting());
self.addEventListener("activate", (event) =>
  event.waitUntil(self.clients.claim()));

self.addEventListener("fetch", (event) => {
  const req = event.request;
  if (req.method !== "GET") return;
  const url = new URL(req.url);
  if (url.origin !== self.location.origin) return; // same-origin only
  event.respondWith(
    fetch(req).then((res) => {
      if (res.status === 0) return res; // opaque: leave untouched
      const headers = new Headers(res.headers);
      headers.set("Cross-Origin-Opener-Policy", "same-origin");
      headers.set("Cross-Origin-Embedder-Policy", "require-corp");
      headers.set("Cross-Origin-Resource-Policy", "same-origin");
      return new Response(res.body, {
        status: res.status,
        statusText: res.statusText,
        headers,
      });
    })
  );
});
