// Injected automatically by airsim_studio/web_server.py when running locally.
// Connects the Web Workbench UI to all 22 real Python backend REST APIs.
(function () {
  async function api(method, url, body) {
    const opts = { method, headers: { "Content-Type": "application/json" } };
    if (body !== undefined) opts.body = JSON.stringify(body);
    const resp = await fetch(url, opts);
    if (!resp.ok) {
      let msg = resp.statusText;
      try { const j = await resp.json(); msg = j.error || j.message || msg; } catch (_) {}
      throw new Error(msg);
    }
    const ct = resp.headers.get("Content-Type") || "";
    if (ct.includes("application/zip")) return resp.blob();
    return resp.json();
  }

  window.StudioBackend = {
    connected: false,
    health: () => api("GET", "/api/health"),
    scanMaps: (root) => api("GET", "/api/sim/scan" + (root ? "?root=" + encodeURIComponent(root) : "")),
    importMap: (path) => api("POST", "/api/sim/maps/import", { path }),
    getReleases: () => api("GET", "/api/sim/releases"),
    simStatus: () => api("GET", "/api/sim/status"),
    simStart: (executable, args) => api("POST", "/api/sim/start", { executable, args: args || [] }),
    simStop: () => api("POST", "/api/sim/stop", {}),
    simRestart: (executable) => api("POST", "/api/sim/restart", { executable }),
    generateSettings: (scenario) => api("POST", "/api/settings/generate", scenario),
    deploySettings: (scenario, targetPath) => api("POST", "/api/settings/deploy", { scenario, target_path: targetPath || "" }),
    exportBundleZip: (scenario, hosts) => api("POST", "/api/package/export", { scenario, hosts }),
    distributedConfig: (scenario, hosts) => api("POST", "/api/distributed/config", { scenario, hosts }),
    validateScenario: (scenario) => api("POST", "/api/validate", scenario),
    listScenarios: () => api("GET", "/api/scenarios"),
    saveScenario: (scenario) => api("POST", "/api/scenarios/save", scenario),
    getAutosave: () => api("GET", "/api/scenarios/autosave"),
    putAutosave: (scenario) => api("POST", "/api/scenarios/autosave", scenario),
    listPlugins: () => api("GET", "/api/plugins"),
    savePlugin: (plugin) => api("POST", "/api/plugins/save", plugin),
    deletePlugin: (id) => api("DELETE", "/api/plugins/" + encodeURIComponent(id)),
    rpcConnect: (engine, host, port) => api("POST", "/api/airsim/connect", { engine, host, port }),
    rpcDisconnect: () => api("POST", "/api/airsim/disconnect", {}),
    rpcTeleop: (vehicle_id, vehicle_type, cmd) => api("POST", "/api/airsim/teleop", { vehicle_id, vehicle_type, cmd }),
    rpcCommand: (vehicle_id, command, params) => api("POST", "/api/airsim/command", { vehicle_id, command, params: params || {} }),
    rpcWeather: (w) => api("POST", "/api/airsim/weather", w),
    getCameraFrame: (vid, mount, imageType) => api("GET", `/api/airsim/camera_frame?vehicle_id=${encodeURIComponent(vid)}&mount=${encodeURIComponent(mount)}&image_type=${encodeURIComponent(imageType)}`),
    getSensors: (vid, kind) => api("GET", `/api/airsim/sensors?vehicle_id=${encodeURIComponent(vid)}&kind=${encodeURIComponent(kind || "drone")}`),
    protocolLog: (proto) => api("GET", "/api/protocols/log" + (proto ? "?protocol=" + encodeURIComponent(proto) : "")),
    protocolEncode: (payload) => api("POST", "/api/protocols/encode", payload),
    protocolDecode: (hex) => api("POST", "/api/protocols/decode", { hex }),
    listAlgorithms: () => api("GET", "/api/algorithms"),
    sandboxStart: (scenario) => api("POST", "/api/sandbox/start", { scenario }),
    sandboxStep: (steps, dt) => api("POST", "/api/sandbox/step", { steps: steps || 1, dt: dt || 0.05 }),
    controlObstacle: (payload) => api("POST", "/api/obstacles/control", payload),
    commStats: () => api("GET", "/api/comm/stats"),
    commConfig: (cfg) => api("POST", "/api/comm/config", cfg),
    commSend: (src_id, dst_id, topic, payload) => api("POST", "/api/comm/send", { src_id, dst_id, topic, payload }),
    rpcTelemetry: () => api("GET", "/api/airsim/telemetry"),
    runBatch: (scenario, runs, duration, max_wind) => api("POST", "/api/batch/run", { scenario, runs, duration, max_wind }),
    listReplays: () => api("GET", "/api/replays"),
    saveReplay: (payload) => api("POST", "/api/replays/save", payload),
    loadReplay: (id) => api("GET", "/api/replays/" + encodeURIComponent(id)),
    deleteReplay: (id) => api("DELETE", "/api/replays/" + encodeURIComponent(id)),
    searchDocs: (q) => api("GET", "/api/docs?q=" + encodeURIComponent(q || ""))
  };

  window.StudioBackend.health().then((info) => {
    window.StudioBackend.connected = true;
    window.dispatchEvent(new CustomEvent("studio-backend-ready", { detail: info }));
  }).catch(() => {});
})();
