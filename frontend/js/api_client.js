// REST and WebSocket client for FastAPI Digital Twin backend with automatic GitHub Pages static fallback

const TwinAPI = {
    _modePromise: null,

    async isStaticMode() {
        if (this._modePromise) return this._modePromise;
        this._modePromise = (async () => {
            const host = window.location.hostname;
            if (window.location.protocol === "file:" || host.endsWith("github.io")) {
                return true;
            }
            try {
                const ctrl = new AbortController();
                const tid = setTimeout(() => ctrl.abort(), 700);
                const res = await fetch("/api/v1/health", { signal: ctrl.signal });
                clearTimeout(tid);
                return !res.ok;
            } catch (_) {
                return true;
            }
        })();
        return this._modePromise;
    },

    async postJson(path, body) {
        const res = await fetch(path, {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(body),
        });
        if (!res.ok) throw new Error(`HTTP ${res.status}: ${await res.text()}`);
        return res.json();
    },

    async getJson(path) {
        const res = await fetch(path);
        if (!res.ok) throw new Error(`HTTP ${res.status}: ${await res.text()}`);
        return res.json();
    },

    async evaluatePreflight(params) {
        if (await this.isStaticMode()) return TwinStaticEngine.evaluatePreflight(params);
        return this.postJson("/api/v1/preflight/evaluate", params);
    },

    async computePareto(params) {
        if (await this.isStaticMode()) return TwinStaticEngine.computePareto(params);
        return this.postJson("/api/v1/preflight/pareto", params);
    },

    async startTwinSession(params) {
        if (await this.isStaticMode()) return TwinStaticEngine.startTwinSession(params);
        return this.postJson("/api/v1/twin/session/start", params);
    },

    async injectFault(faultType, magnitude) {
        if (await this.isStaticMode()) return TwinStaticEngine.injectFault(faultType, magnitude);
        return this.postJson("/api/v1/twin/session/inject-fault", {
            fault_type: faultType,
            magnitude: magnitude,
        });
    },

    async listHistorianRuns(limit = 25) {
        if (await this.isStaticMode()) return TwinStaticEngine.listHistorianRuns(limit);
        return this.getJson(`/api/v1/historian/runs?limit=${limit}`);
    },

    async exportFigures(dpi = 300, nRuns = 1000) {
        if (await this.isStaticMode()) return TwinStaticEngine.exportFigures();
        return this.postJson("/api/v1/export/figures", { dpi: dpi, n_runs: nRuns });
    },

    async openTelemetrySocket(onMessage, onClose) {
        if (await this.isStaticMode()) {
            let open = true;
            const first = TwinStaticEngine.stepTwinSession();
            if (first) onMessage(first);
            const timer = setInterval(() => {
                if (!open) return;
                const payload = TwinStaticEngine.stepTwinSession();
                if (payload) {
                    onMessage(payload);
                } else {
                    clearInterval(timer);
                    open = false;
                    if (onClose) onClose();
                }
            }, 400);
            return {
                readyState: 1,
                close() {
                    if (!open) return;
                    open = false;
                    clearInterval(timer);
                    if (onClose) onClose();
                },
            };
        }
        const proto = window.location.protocol === "https:" ? "wss" : "ws";
        const ws = new WebSocket(`${proto}://${window.location.host}/ws/twin/telemetry`);
        ws.onmessage = (evt) => onMessage(JSON.parse(evt.data));
        ws.onclose = () => { if (onClose) onClose(); };
        return ws;
    },
};
