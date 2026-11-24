// The old Flutter app cached itself in the browser with this service worker, so browsers kept
// showing it after index.html was replaced by the new control page. This version clears that
// cache and removes itself; the browser then loads the pages fresh from the rover.
self.addEventListener('install', function () { self.skipWaiting(); });
self.addEventListener('activate', function (event) {
  event.waitUntil(
    caches.keys()
      .then(function (keys) { return Promise.all(keys.map(function (k) { return caches.delete(k); })); })
      .then(function () { return self.registration.unregister(); })
      .then(function () { return self.clients.matchAll({type: 'window'}); })
      .then(function (clients) { clients.forEach(function (c) { c.navigate(c.url); }); })
  );
});
