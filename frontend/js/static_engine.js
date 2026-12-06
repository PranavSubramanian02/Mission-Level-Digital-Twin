// Client-side C++20-matched 1-RC ECM, wind kinematics, Monte Carlo, Pareto & 6-state UKF engine
// Used automatically when the console is hosted statically (e.g. GitHub Pages) without FastAPI.

const TwinStaticEngine = (() => {
    const VEH = {
        mass_kg: 10.0,
        wing_area_m2: 0.8,
        cd0: 0.030,
        k_induced: 0.045,
        eta_prop: 0.70,
        p_hotel_w: 25.0,
        loiter_bank_rad: 0.35,
    };

    const BATT_DEFAULT = {
        n_cells_series: 6,
        capacity_ah: 15.5,
        r0_ohm: 0.085,
        r1_ohm: 0.030,
        c1_farad: 600.0,
        v_cutoff_v: 18.8,
        peukert_k: 1.08,
        soc_reserve: 0.25,
    };

    const ROUTES = [
        {
            name: "Route A (Short ISR)",
            waypoints: [[0, 0, 50], [10000, 2000, 150], [22000, 0, 150]],
            loiter_s: 300.0,
            tot_limit_s: 2400.0,
        },
        {
            name: "Route B (Mid Corridor)",
            waypoints: [[0, 0, 50], [14000, 3500, 220], [29000, 1000, 220]],
            loiter_s: 360.0,
            tot_limit_s: 3000.0,
        },
        {
            name: "Route C (Extended Range)",
            waypoints: [[0, 0, 50], [18000, 4000, 300], [35000, 1500, 300]],
            loiter_s: 420.0,
            tot_limit_s: 3600.0,
        },
    ];

    let staticBundlePromise = null;
    let cachedBundle = null;
    let historianRuns = [];
    let nextRunId = 100;

    function clamp(x, lo, hi) {
        return Math.min(Math.max(x, lo), hi);
    }

    function makeRng(seed) {
        let s = (seed >>> 0) || 1;
        let spare = null;
        return {
            uniform() {
                s = (s + 0x6d2b79f5) | 0;
                let t = Math.imul(s ^ (s >>> 15), 1 | s);
                t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
                return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
            },
            normal() {
                if (spare !== null) {
                    const out = spare;
                    spare = null;
                    return out;
                }
                const u1 = Math.max(this.uniform(), 1e-12);
                const u2 = this.uniform();
                const r = Math.sqrt(-2.0 * Math.log(u1));
                const theta = 2.0 * Math.PI * u2;
                spare = r * Math.sin(theta);
                return r * Math.cos(theta);
            },
        };
    }

    function batteryOcv(soc, nCells) {
        const s = clamp(soc, 0.0, 1.0);
        const oms = 1.0 - s;
        return (3.15 + 0.85 * s + 0.20 * s * s * s - 0.12 * oms * oms * oms * oms) * nCells;
    }

    function batteryTerminalVoltage(soc, vp, r0Ohm, pElecW, nCells) {
        const vEff = batteryOcv(soc, nCells) - vp;
        const r0 = Math.max(r0Ohm, 1e-4);
        const p = Math.max(pElecW, 0.0);
        const disc = vEff * vEff - 4.0 * r0 * p;
        if (disc < 0.0 || vEff <= 0.0) {
            return { vTerm: 0.0, current: Math.max(vEff, 0.0) / (2.0 * r0) };
        }
        const current = (vEff - Math.sqrt(disc)) / (2.0 * r0);
        return { vTerm: vEff - current * r0, current };
    }

    function batteryStep(soc, vp, r0Ohm, pElecW, dtS, batt) {
        const { vTerm, current } = batteryTerminalVoltage(soc, vp, r0Ohm, pElecW, batt.n_cells_series);
        const iRef = Math.max(batt.capacity_ah, 0.1);
        const iEff = current > iRef ? current * Math.pow(current / iRef, batt.peukert_k - 1.0) : current;
        const socNext = clamp(soc - (iEff * dtS) / (3600.0 * batt.capacity_ah), 0.0, 1.0);
        const tau = Math.max(batt.r1_ohm * batt.c1_farad, 1e-3);
        const alpha = Math.exp(-dtS / tau);
        const vpNext = alpha * vp + batt.r1_ohm * (1.0 - alpha) * current;
        const brownout = vTerm <= batt.v_cutoff_v || socNext <= 0.0;
        return { soc: socNext, vp: vpNext, current, vTerm, brownout };
    }

    function airDensity(altM) {
        return 1.225 * Math.exp(-Math.max(altM, 0.0) / 8500.0);
    }

    function electricPowerRequired(veh, airspeedMs, altM, climbRateMs, bankRad, dcd0) {
        const v = Math.max(airspeedMs, 5.0);
        const rho = airDensity(altM);
        const q = 0.5 * rho * v * v;
        const weight = veh.mass_kg * 9.81;
        const cosPhi = Math.max(Math.cos(bankRad), 0.5);
        const cl = (weight / cosPhi) / (q * veh.wing_area_m2);
        const cd = Math.max(veh.cd0 + dcd0, 0.005) + veh.k_induced * cl * cl;
        const pAero = Math.max(q * veh.wing_area_m2 * cd * v + weight * climbRateMs, 0.0);
        return pAero / Math.max(veh.eta_prop, 0.1) + veh.p_hotel_w;
    }

    function groundspeedAlongTrack(airspeedMs, un, ue, wn, we) {
        const wPar = wn * un + we * ue;
        const wPerpN = wn - wPar * un;
        const wPerpE = we - wPar * ue;
        const wPerpSq = wPerpN * wPerpN + wPerpE * wPerpE;
        const vCrab = Math.sqrt(Math.max(airspeedMs * airspeedMs - wPerpSq, 1.0));
        return Math.max(vCrab + wPar, 2.0);
    }

    function simulate3dMission(veh, batt, waypoints, vCruise, vLoiter, loiterS, dsM, soc0, vp0, r0, dcd0, wind, includeRtb, rng, recordTrace) {
        let soc = soc0;
        let vp = vp0;
        let tElapsed = 0.0;
        let distElapsed = 0.0;
        let minV = batteryOcv(soc, batt.n_cells_series);
        let brownout = false;
        let gustN = 0.0;
        let gustE = 0.0;

        const trace = recordTrace ? { dist: [], time: [], soc: [], vterm: [], power: [] } : null;
        const pushTrace = (d, t, s, v, p) => {
            if (!trace) return;
            trace.dist.push(d);
            trace.time.push(t);
            trace.soc.push(s);
            trace.vterm.push(v);
            trace.power.push(p);
        };

        const stepGust = (dt) => {
            if (!rng || wind.gust_sigma_ms <= 0.0) return;
            const tau = Math.max(wind.ou_tau_s, 1.0);
            const phi = Math.exp(-dt / tau);
            const sc = wind.gust_sigma_ms * Math.sqrt(Math.max(1.0 - phi * phi, 0.0));
            gustN = phi * gustN + sc * rng.normal();
            gustE = phi * gustE + sc * rng.normal();
        };

        const flyLeg = (a, b) => {
            const dn = b[0] - a[0];
            const de = b[1] - a[1];
            const dh = b[2] - a[2];
            const horiz = Math.hypot(dn, de);
            if (horiz < 1e-3) return;
            const un = dn / horiz;
            const ue = de / horiz;
            const nSteps = Math.max(1, Math.ceil(horiz / Math.max(dsM, 10.0)));
            const stepDs = horiz / nSteps;
            const stepDh = dh / nSteps;

            for (let i = 0; i < nSteps; i++) {
                const alt = a[2] + (i + 0.5) * stepDh;
                const vg = groundspeedAlongTrack(vCruise, un, ue, wind.wind_north_ms + gustN, wind.wind_east_ms + gustE);
                const dt = stepDs / vg;
                const vz = stepDh / dt;
                const pElec = electricPowerRequired(veh, vCruise, alt, vz, 0.0, dcd0);
                const bo = batteryStep(soc, vp, r0, pElec, dt, batt);
                soc = bo.soc;
                vp = bo.vp;
                tElapsed += dt;
                distElapsed += stepDs;
                if (bo.vTerm < minV) minV = bo.vTerm;
                if (bo.brownout) brownout = true;
                pushTrace(distElapsed, tElapsed, soc, bo.vTerm, pElec);
                stepGust(dt);
            }
        };

        if (waypoints.length > 0) {
            const p0 = electricPowerRequired(veh, vCruise, waypoints[0][2], 0.0, 0.0, dcd0);
            const v0 = batteryTerminalVoltage(soc, vp, r0, p0, batt.n_cells_series).vTerm;
            pushTrace(0.0, 0.0, soc, v0, p0);
        }
        for (let w = 0; w < waypoints.length - 1; w++) flyLeg(waypoints[w], waypoints[w + 1]);

        if (loiterS > 0 && waypoints.length > 0) {
            const loitAlt = waypoints[waypoints.length - 1][2];
            const nLoit = Math.max(1, Math.ceil(loiterS / 5.0));
            const dtLoit = loiterS / nLoit;
            for (let i = 0; i < nLoit; i++) {
                const pLoit = electricPowerRequired(veh, vLoiter, loitAlt, 0.0, veh.loiter_bank_rad, dcd0);
                const bo = batteryStep(soc, vp, r0, pLoit, dtLoit, batt);
                soc = bo.soc;
                vp = bo.vp;
                tElapsed += dtLoit;
                if (bo.vTerm < minV) minV = bo.vTerm;
                if (bo.brownout) brownout = true;
                pushTrace(distElapsed, tElapsed, soc, bo.vTerm, pLoit);
                stepGust(dtLoit);
            }
        }

        if (includeRtb && waypoints.length > 1) {
            for (let w = waypoints.length - 1; w > 0; w--) flyLeg(waypoints[w], waypoints[w - 1]);
        }

        const rtbOk = !brownout && soc >= batt.soc_reserve;
        return { finalSoc: soc, minVTerm: minV, totalTimeS: tElapsed, totalDistM: distElapsed, brownout, rtbOk, trace };
    }

    function runMonteCarlo(veh, batt, waypoints, wind, opts) {
        const nRuns = opts.nRuns || 1000;
        const vCruise = opts.vCruise || 18.0;
        const vLoiter = opts.vLoiter || 14.0;
        const loiterS = opts.loiterS || 300.0;
        const dsM = opts.dsM || 250.0;
        const socInit = opts.socInit ?? 1.0;
        const socStd = opts.socStd ?? 0.015;
        const vpInit = opts.vpInit ?? 0.0;
        const r0Mean = opts.r0Mean ?? batt.r0_ohm;
        const dcd0Mean = opts.dcd0Mean ?? 0.0;
        const includeRtb = opts.includeRtb !== false;
        const seed = opts.seed || 42;

        const finalSoc = new Float64Array(nRuns);
        const minVTerm = new Float64Array(nRuns);
        const totalTimeS = new Float64Array(nRuns);
        const brownFlags = new Uint8Array(nRuns);
        const succFlags = new Uint8Array(nRuns);

        for (let i = 0; i < nRuns; i++) {
            const rng = makeRng(seed + i * 7919 + 17);
            const soc0 = clamp(socInit + socStd * rng.normal(), 0.05, 1.0);
            const r0 = Math.max(r0Mean * (1.0 + wind.r0_sigma_frac * rng.normal()), 0.01);
            const dcd0 = Math.max(dcd0Mean + wind.dcd0_sigma * rng.normal(), -0.01);
            const runWind = {
                ...wind,
                wind_north_ms: wind.wind_north_ms + 0.65 * wind.gust_sigma_ms * rng.normal(),
                wind_east_ms: wind.wind_east_ms + 0.65 * wind.gust_sigma_ms * rng.normal(),
            };
            const res = simulate3dMission(veh, batt, waypoints, vCruise, vLoiter, loiterS, dsM, soc0, vpInit, r0, dcd0, runWind, includeRtb, rng, false);
            finalSoc[i] = res.finalSoc;
            minVTerm[i] = res.minVTerm;
            totalTimeS[i] = res.totalTimeS;
            brownFlags[i] = res.brownout ? 1 : 0;
            succFlags[i] = res.rtbOk ? 1 : 0;
        }
        return { nRuns, finalSoc, minVTerm, totalTimeS, brownFlags, succFlags };
    }

    function quantileSorted(sorted, q) {
        if (sorted.length === 0) return 0;
        const pos = (sorted.length - 1) * q;
        const lo = Math.floor(pos);
        const hi = Math.ceil(pos);
        if (lo === hi) return sorted[lo];
        return sorted[lo] + (sorted[hi] - sorted[lo]) * (pos - lo);
    }

    function summarizeRisk(mc, socReserve, totLimitS) {
        const n = mc.nRuns;
        let succSum = 0, brownSum = 0, totOkSum = 0, socSum = 0, timeSum = 0;
        const losses = new Array(n);
        const minVs = Array.from(mc.minVTerm).sort((a, b) => a - b);
        const times = Array.from(mc.totalTimeS).sort((a, b) => a - b);
        let minSoc = 1.0, maxSoc = 0.0;

        for (let i = 0; i < n; i++) {
            const fs = mc.finalSoc[i];
            if (fs < minSoc) minSoc = fs;
            if (fs > maxSoc) maxSoc = fs;
            succSum += mc.succFlags[i];
            brownSum += mc.brownFlags[i];
            if (totLimitS == null || mc.totalTimeS[i] <= totLimitS) totOkSum += 1;
            socSum += fs;
            timeSum += mc.totalTimeS[i];
            losses[i] = socReserve - fs;
        }
        const socMean = socSum / n;
        let varSq = 0;
        for (let i = 0; i < n; i++) {
            const d = mc.finalSoc[i] - socMean;
            varSq += d * d;
        }
        const socStd = Math.sqrt(varSq / n);
        losses.sort((a, b) => a - b);
        const varLoss = quantileSorted(losses, 0.95);
        const tail = losses.filter((v) => v >= varLoss);
        const cvarLoss = tail.length ? tail.reduce((a, b) => a + b, 0) / tail.length : varLoss;
        const cvarSoc = socReserve - cvarLoss;

        const loX = Math.max(0.0, minSoc - 0.03);
        const hiX = Math.min(1.0, maxSoc + 0.03);
        const kdeX = [];
        const kdePdf = [];
        const nGrid = 100;
        const bw = Math.max(1.06 * socStd * Math.pow(n, -0.2), 0.004);
        const invNorm = 1.0 / (n * bw * Math.sqrt(2 * Math.PI));
        for (let g = 0; g < nGrid; g++) {
            const x = loX + ((hiX - loX) * g) / (nGrid - 1);
            kdeX.push(x);
            if (socStd <= 1e-5) {
                kdePdf.push(0.0);
            } else {
                let s = 0;
                for (let i = 0; i < n; i++) {
                    const z = (x - mc.finalSoc[i]) / bw;
                    s += Math.exp(-0.5 * z * z);
                }
                kdePdf.push(s * invNorm);
            }
        }

        return {
            p_success: succSum / n,
            risk: 1.0 - succSum / n,
            p_brownout: brownSum / n,
            p_tot_ok: totOkSum / n,
            soc_mean: socMean,
            soc_std: socStd,
            energy_margin_mean: socMean - socReserve,
            var_95_deficit: varLoss,
            cvar_95_deficit: cvarLoss,
            cvar_95_soc: cvarSoc,
            min_vterm_p05: quantileSorted(minVs, 0.05),
            time_mean_s: timeSum / n,
            time_p95_s: quantileSorted(times, 0.95),
            kde_x: kdeX,
            kde_pdf: kdePdf,
        };
    }

    function evaluateAdvisory(pSuccess, cvarSoc, socReserve, minVtermP05, vCutoff) {
        if (pSuccess < 0.70 || cvarSoc < socReserve - 0.08 || minVtermP05 <= vCutoff + 0.3) {
            return {
                code: "ABORT_RTB",
                severity: "CRITICAL",
                message: "Tail risk exceeds safe return envelope; initiate immediate Return-to-Base.",
            };
        }
        if (pSuccess < 0.90 || cvarSoc < socReserve) {
            return {
                code: "SPEED_OPTIMIZE",
                severity: "CAUTION",
                message: "Elevated EoD risk detected; reduce airspeed toward best-range speed and shorten loiter.",
            };
        }
        return {
            code: "GO_NOMINAL",
            severity: "NOMINAL",
            message: "Mission remains within probabilistic energy and voltage safety envelope.",
        };
    }

    async function loadBundle() {
        if (cachedBundle) return cachedBundle;
        if (!staticBundlePromise) {
            staticBundlePromise = fetch("static_data.json")
                .then((r) => {
                    if (!r.ok) throw new Error(`HTTP ${r.status}`);
                    return r.json();
                })
                .then((data) => {
                    cachedBundle = data;
                    historianRuns = (data.historian_runs || []).slice();
                    nextRunId = historianRuns.reduce((m, r) => Math.max(m, r.run_id || 0), 0) + 1;
                    return data;
                });
        }
        return staticBundlePromise;
    }

    function matchesDefaultParams(p) {
        return (
            Math.abs(p.v_cruise_ms - 18.0) < 1e-6 &&
            Math.abs(p.wind_north_ms - -4.0) < 1e-6 &&
            Math.abs(p.wind_east_ms - 1.5) < 1e-6 &&
            Math.abs(p.gust_sigma_ms - 1.8) < 1e-6 &&
            Math.abs(p.r0_ohm - 0.085) < 1e-6 &&
            p.n_runs === 1000
        );
    }

    async function evaluatePreflight(params) {
        const bundle = await loadBundle();
        if (matchesDefaultParams(params) && bundle.default_preflight) {
            return bundle.default_preflight;
        }
        const batt = { ...BATT_DEFAULT, r0_ohm: params.r0_ohm };
        const wind = {
            wind_north_ms: params.wind_north_ms,
            wind_east_ms: params.wind_east_ms,
            gust_sigma_ms: params.gust_sigma_ms,
            ou_tau_s: 30.0,
            r0_sigma_frac: 0.12,
            dcd0_sigma: 0.003,
        };
        const airspeeds = [];
        const powers = [];
        for (let i = 0; i < 35; i++) {
            const va = 11.0 + (17.0 * i) / 34.0;
            airspeeds.push(va);
            powers.push(electricPowerRequired(VEH, va, 150.0, 0.0, 0.0, 0.0));
        }

        const routesOut = ROUTES.map((route, idx) => {
            const nom = simulate3dMission(
                VEH, batt, route.waypoints, params.v_cruise_ms, params.v_loiter_ms || 14.0,
                route.loiter_s, 150.0, 1.0, 0.0, batt.r0_ohm, 0.0, wind, true, null, true
            );
            const mc = runMonteCarlo(VEH, batt, route.waypoints, wind, {
                nRuns: Math.min(params.n_runs || 1000, 1200),
                vCruise: params.v_cruise_ms,
                vLoiter: params.v_loiter_ms || 14.0,
                loiterS: route.loiter_s,
                dsM: 350.0,
                seed: 42 + idx * 101,
            });
            const stats = summarizeRisk(mc, batt.soc_reserve, route.tot_limit_s);
            const adv = evaluateAdvisory(stats.p_success, stats.cvar_95_soc, batt.soc_reserve, stats.min_vterm_p05, batt.v_cutoff_v);
            const stride = Math.max(1, Math.floor(nom.trace.dist.length / 160));
            const pick = (arr, s) => arr.filter((_, k) => k % s === 0);

            historianRuns.unshift({
                run_id: nextRunId++,
                timestamp_utc: new Date().toISOString(),
                route_name: route.name,
                airspeed_ms: params.v_cruise_ms,
                wind_n_ms: params.wind_north_ms,
                p_success: stats.p_success,
                cvar_95_soc: stats.cvar_95_soc,
                soc_mean: stats.soc_mean,
                min_vterm_p05: stats.min_vterm_p05,
                advisory_code: adv.code,
            });
            if (historianRuns.length > 50) historianRuns.length = 50;

            return {
                name: route.name,
                waypoints: route.waypoints,
                nominal: {
                    final_soc: nom.finalSoc,
                    min_v_term_v: nom.minVTerm,
                    total_time_s: nom.totalTimeS,
                    total_dist_m: nom.totalDistM,
                    brownout: nom.brownout,
                    rtb_ok: nom.rtbOk,
                    dist_km: pick(nom.trace.dist, stride).map((d) => d / 1000.0),
                    time_min: pick(nom.trace.time, stride).map((t) => t / 60.0),
                    soc: pick(nom.trace.soc, stride),
                    v_term_v: pick(nom.trace.vterm, stride),
                    power_w: pick(nom.trace.power, stride),
                },
                risk: stats,
                advisory: adv,
            };
        });

        return { power_curve: { airspeed_ms: airspeeds, power_w: powers }, routes: routesOut };
    }

    async function computePareto(params) {
        const bundle = await loadBundle();
        if (
            Math.abs(params.wind_north_ms - -4.0) < 1e-6 &&
            Math.abs(params.wind_east_ms - 1.5) < 1e-6 &&
            Math.abs(params.gust_sigma_ms - 1.8) < 1e-6 &&
            Math.abs(params.r0_ohm - 0.085) < 1e-6 &&
            bundle.default_pareto
        ) {
            return bundle.default_pareto;
        }
        const batt = { ...BATT_DEFAULT, r0_ohm: params.r0_ohm };
        const wind = {
            wind_north_ms: params.wind_north_ms,
            wind_east_ms: params.wind_east_ms,
            gust_sigma_ms: params.gust_sigma_ms,
            ou_tau_s: 30.0,
            r0_sigma_frac: 0.12,
            dcd0_sigma: 0.003,
        };
        const candidates = [];
        for (let rIdx = 0; rIdx < ROUTES.length; rIdx++) {
            const route = ROUTES[rIdx];
            for (let vIdx = 0; vIdx < 12; vIdx++) {
                const va = 14.5 + (10.5 * vIdx) / 11.0;
                const mc = runMonteCarlo(VEH, batt, route.waypoints, wind, {
                    nRuns: 180,
                    vCruise: va,
                    vLoiter: 14.0,
                    loiterS: route.loiter_s,
                    dsM: 450.0,
                    seed: 42 + rIdx * 1000 + vIdx * 31,
                });
                const stats = summarizeRisk(mc, batt.soc_reserve, route.tot_limit_s);
                candidates.push({
                    route_name: route.name,
                    airspeed_ms: va,
                    energy_cost: -stats.energy_margin_mean,
                    time_min: stats.time_mean_s / 60.0,
                    cvar_risk: Math.max(stats.cvar_95_deficit, 0.0),
                    p_success: stats.p_success,
                    cvar_95_soc: stats.cvar_95_soc,
                    soc_mean: stats.soc_mean,
                });
            }
        }
        const paretoPoints = candidates.filter((c, i) =>
            !candidates.some((o, j) =>
                j !== i &&
                o.energy_cost <= c.energy_cost &&
                o.time_min <= c.time_min &&
                o.cvar_risk <= c.cvar_risk &&
                (o.energy_cost < c.energy_cost || o.time_min < c.time_min || o.cvar_risk < c.cvar_risk)
            )
        );
        let kneePoint = null;
        if (paretoPoints.length > 0) {
            const mins = [0, 1, 2].map((ax) => Math.min(...paretoPoints.map((p) => [p.energy_cost, p.time_min, p.cvar_risk][ax])));
            const maxs = [0, 1, 2].map((ax) => Math.max(...paretoPoints.map((p) => [p.energy_cost, p.time_min, p.cvar_risk][ax])));
            let bestDist = Infinity;
            for (const p of paretoPoints) {
                const vals = [p.energy_cost, p.time_min, p.cvar_risk];
                const d = Math.hypot(
                    (vals[0] - mins[0]) / Math.max(maxs[0] - mins[0], 1e-9),
                    (vals[1] - mins[1]) / Math.max(maxs[1] - mins[1], 1e-9),
                    (vals[2] - mins[2]) / Math.max(maxs[2] - mins[2], 1e-9)
                );
                if (d < bestDist) {
                    bestDist = d;
                    kneePoint = p;
                }
            }
        }
        return { all_candidates: candidates, pareto_points: paretoPoints, knee_point: kneePoint };
    }

    // 6-state Unscented Kalman Filter (matches ukf_estimator.cpp)
    function cholesky6(A) {
        const L = new Float64Array(36);
        for (let i = 0; i < 6; i++) {
            for (let j = 0; j <= i; j++) {
                let sum = A[i * 6 + j];
                for (let k = 0; k < j; k++) sum -= L[i * 6 + k] * L[j * 6 + k];
                if (i === j) {
                    if (sum <= 1e-12) return null;
                    L[i * 6 + j] = Math.sqrt(sum);
                } else {
                    L[i * 6 + j] = sum / L[j * 6 + j];
                }
            }
        }
        return L;
    }

    function invert4x4(A) {
        const aug = Array.from({ length: 4 }, (_, i) => [A[i * 4], A[i * 4 + 1], A[i * 4 + 2], A[i * 4 + 3], i === 0 ? 1 : 0, i === 1 ? 1 : 0, i === 2 ? 1 : 0, i === 3 ? 1 : 0]);
        for (let col = 0; col < 4; col++) {
            let piv = col;
            let maxV = Math.abs(aug[col][col]);
            for (let r = col + 1; r < 4; r++) {
                if (Math.abs(aug[r][col]) > maxV) {
                    maxV = Math.abs(aug[r][col]);
                    piv = r;
                }
            }
            if (maxV < 1e-12) return null;
            if (piv !== col) [aug[col], aug[piv]] = [aug[piv], aug[col]];
            const diag = aug[col][col];
            for (let j = 0; j < 8; j++) aug[col][j] /= diag;
            for (let r = 0; r < 4; r++) {
                if (r === col) continue;
                const f = aug[r][col];
                for (let j = 0; j < 8; j++) aug[r][j] -= f * aug[col][j];
            }
        }
        const inv = new Float64Array(16);
        for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) inv[i * 4 + j] = aug[i][j + 4];
        return inv;
    }

    function clampUkfState(x) {
        x[0] = clamp(x[0], 0.0, 1.0);
        x[1] = clamp(x[1], 0.0, 4.0);
        x[2] = clamp(x[2], 0.01, 0.50);
        x[3] = clamp(x[3], -0.015, 0.05);
        x[4] = clamp(x[4], -25.0, 25.0);
        x[5] = clamp(x[5], -25.0, 25.0);
    }

    function ukfInit(batt, wind) {
        const P = new Float64Array(36);
        P[0] = 0.02 * 0.02;
        P[7] = 0.05 * 0.05;
        P[14] = 0.03 * 0.03;
        P[21] = 0.008 * 0.008;
        P[28] = 4.0;
        P[35] = 4.0;
        return {
            x: [1.0, 0.0, batt.r0_ohm, 0.0, wind.wind_north_ms, wind.wind_east_ms],
            P,
        };
    }

    function ukfStep(state, pkt, veh, batt) {
        const NX = 6, NZ = 4, NSIG = 13;
        const alpha = 0.25, beta = 2.0, kappa = 0.0;
        const lambda = alpha * alpha * (NX + kappa) - NX;
        const scale = Math.sqrt(NX + lambda);
        const wm = new Float64Array(NSIG);
        const wc = new Float64Array(NSIG);
        wm[0] = lambda / (NX + lambda);
        wc[0] = wm[0] + (1.0 - alpha * alpha + beta);
        for (let i = 1; i < NSIG; i++) {
            wm[i] = 0.5 / (NX + lambda);
            wc[i] = wm[i];
        }

        const pSym = new Float64Array(36);
        for (let i = 0; i < NX; i++) for (let j = 0; j < NX; j++) pSym[i * 6 + j] = 0.5 * (state.P[i * 6 + j] + state.P[j * 6 + i]);
        let L = null;
        let jitter = 1e-9;
        while (!(L = cholesky6(pSym)) && jitter < 1e-1) {
            for (let i = 0; i < NX; i++) pSym[i * 6 + i] += jitter;
            jitter *= 10.0;
        }
        if (!L) return;

        const sig = Array.from({ length: NSIG }, () => new Float64Array(NX));
        for (let i = 0; i < NX; i++) sig[0][i] = state.x[i];
        for (let j = 0; j < NX; j++) {
            for (let i = 0; i < NX; i++) {
                const delta = scale * L[i * 6 + j];
                sig[1 + j][i] = state.x[i] + delta;
                sig[1 + NX + j][i] = state.x[i] - delta;
            }
            clampUkfState(sig[1 + j]);
            clampUkfState(sig[1 + NX + j]);
        }

        const sigPred = sig.map((s) => {
            const bo = batteryStep(s[0], s[1], s[2], pkt.meas_p_elec_w, pkt.dt_s, batt);
            const out = new Float64Array(s);
            out[0] = bo.soc;
            out[1] = bo.vp;
            clampUkfState(out);
            return out;
        });

        const xPred = new Float64Array(NX);
        for (let k = 0; k < NSIG; k++) for (let i = 0; i < NX; i++) xPred[i] += wm[k] * sigPred[k][i];
        clampUkfState(xPred);

        const dt = Math.max(pkt.dt_s, 0.1);
        const qDiag = [1e-7 * dt, 1e-5 * dt, 4e-6 * dt, 2e-6 * dt, 0.15 * dt, 0.15 * dt];
        const pPred = new Float64Array(36);
        for (let k = 0; k < NSIG; k++) {
            for (let i = 0; i < NX; i++) {
                const di = sigPred[k][i] - xPred[i];
                for (let j = 0; j < NX; j++) pPred[i * 6 + j] += wc[k] * di * (sigPred[k][j] - xPred[j]);
            }
        }
        for (let i = 0; i < NX; i++) pPred[i * 6 + i] += qDiag[i];

        const zSig = Array.from({ length: NSIG }, () => new Float64Array(NZ));
        const zPred = new Float64Array(NZ);
        const cosH = Math.cos(pkt.heading_rad);
        const sinH = Math.sin(pkt.heading_rad);
        for (let k = 0; k < NSIG; k++) {
            zSig[k][0] = batteryTerminalVoltage(sigPred[k][0], sigPred[k][1], sigPred[k][2], pkt.meas_p_elec_w, batt.n_cells_series).vTerm;
            zSig[k][1] = pkt.airspeed_ms * cosH + sigPred[k][4];
            zSig[k][2] = pkt.airspeed_ms * sinH + sigPred[k][5];
            zSig[k][3] = electricPowerRequired(veh, pkt.airspeed_ms, pkt.alt_m, pkt.climb_rate_ms, pkt.bank_rad, sigPred[k][3]);
            for (let m = 0; m < NZ; m++) zPred[m] += wm[k] * zSig[k][m];
        }

        const rDiag = [0.04 * 0.04, 0.35 * 0.35, 0.35 * 0.35, 36.0];
        const S = new Float64Array(16);
        const Pxz = new Float64Array(NX * NZ);
        for (let k = 0; k < NSIG; k++) {
            for (let m = 0; m < NZ; m++) {
                const dzm = zSig[k][m] - zPred[m];
                for (let n = 0; n < NZ; n++) S[m * 4 + n] += wc[k] * dzm * (zSig[k][n] - zPred[n]);
                for (let i = 0; i < NX; i++) Pxz[i * 4 + m] += wc[k] * (sigPred[k][i] - xPred[i]) * dzm;
            }
        }
        for (let m = 0; m < NZ; m++) S[m * 4 + m] += rDiag[m];
        const sInv = invert4x4(S);
        if (!sInv) {
            state.x = Array.from(xPred);
            state.P = pPred;
            return;
        }

        const K = new Float64Array(NX * NZ);
        for (let i = 0; i < NX; i++) for (let m = 0; m < NZ; m++) for (let n = 0; n < NZ; n++) K[i * 4 + m] += Pxz[i * 4 + n] * sInv[n * 4 + m];
        const zMeas = [pkt.meas_v_term_v, pkt.meas_vg_north_ms, pkt.meas_vg_east_ms, pkt.meas_p_elec_w];
        const xUpd = Float64Array.from(xPred);
        for (let i = 0; i < NX; i++) for (let m = 0; m < NZ; m++) xUpd[i] += K[i * 4 + m] * (zMeas[m] - zPred[m]);
        clampUkfState(xUpd);

        const KS = new Float64Array(NX * NZ);
        for (let i = 0; i < NX; i++) for (let m = 0; m < NZ; m++) for (let n = 0; n < NZ; n++) KS[i * 4 + m] += K[i * 4 + n] * S[n * 4 + m];
        for (let i = 0; i < NX; i++) {
            state.x[i] = xUpd[i];
            for (let j = 0; j < NX; j++) {
                let sub = 0;
                for (let m = 0; m < NZ; m++) sub += KS[i * 4 + m] * K[j * 4 + m];
                state.P[i * 6 + j] = pPred[i * 6 + j] - sub;
            }
        }
        for (let i = 0; i < NX; i++) {
            state.P[i * 6 + i] = Math.max(state.P[i * 6 + i], 1e-10);
            for (let j = i + 1; j < NX; j++) {
                const avg = 0.5 * (state.P[i * 6 + j] + state.P[j * 6 + i]);
                state.P[i * 6 + j] = avg;
                state.P[j * 6 + i] = avg;
            }
        }
    }

    let liveSession = null;

    function startTwinSession(params) {
        const route = ROUTES[params.route_index] || ROUTES[1];
        const batt = { ...BATT_DEFAULT };
        const wind = {
            wind_north_ms: params.wind_north_ms,
            wind_east_ms: params.wind_east_ms,
            gust_sigma_ms: params.gust_sigma_ms,
            ou_tau_s: 30.0,
            r0_sigma_frac: 0.10,
            dcd0_sigma: 0.002,
        };
        const wps = route.waypoints;
        liveSession = {
            route,
            batt,
            wind,
            vCruise: params.v_cruise_ms,
            rng: makeRng(7),
            simTimeS: 0,
            distM: 0,
            legIdx: 0,
            northM: wps[0][0],
            eastM: wps[0][1],
            altM: wps[0][2],
            soc: 1.0,
            vp: 0.0,
            trueR0: batt.r0_ohm,
            trueDcd0: 0.0,
            trueWindN: wind.wind_north_ms,
            trueWindE: wind.wind_east_ms,
            gustN: 0.0,
            gustE: 0.0,
            finished: false,
            brownout: false,
            ukf: ukfInit(batt, wind),
        };
        return { status: "started", route: route.name };
    }

    function injectFault(faultType, magnitude) {
        if (!liveSession) return { status: "no_session" };
        if (faultType === "icing_drag") liveSession.trueDcd0 += magnitude;
        else if (faultType === "battery_aging") liveSession.trueR0 += magnitude;
        else if (faultType === "wind_shift") liveSession.trueWindN += magnitude;
        return { status: "fault_injected", fault_type: faultType, magnitude };
    }

    function stepTwinSession() {
        const s = liveSession;
        if (!s || s.finished || s.brownout) return null;
        const dtS = 5.0;
        const wps = s.route.waypoints;
        const target = s.legIdx >= wps.length - 1 ? wps[wps.length - 1] : wps[s.legIdx + 1];
        if (s.legIdx >= wps.length - 1) s.finished = true;

        const dn = target[0] - s.northM;
        const de = target[1] - s.eastM;
        const dh = target[2] - s.altM;
        const horiz = Math.hypot(dn, de);

        const phi = Math.exp(-dtS / s.wind.ou_tau_s);
        const sc = s.wind.gust_sigma_ms * Math.sqrt(Math.max(1.0 - phi * phi, 0.0));
        s.gustN = phi * s.gustN + sc * s.rng.normal();
        s.gustE = phi * s.gustE + sc * s.rng.normal();
        const wn = s.trueWindN + s.gustN;
        const we = s.trueWindE + s.gustE;

        let vz = 0.0, heading = 0.0, vgN = s.vCruise + wn, vgE = we;
        if (horiz > 1.0 && !s.finished) {
            const un = dn / horiz;
            const ue = de / horiz;
            const vg = groundspeedAlongTrack(s.vCruise, un, ue, wn, we);
            const stepD = Math.min(vg * dtS, horiz);
            const frac = stepD / horiz;
            vz = (dh * frac) / dtS;
            s.northM += dn * frac;
            s.eastM += de * frac;
            s.altM += dh * frac;
            s.distM += stepD;
            heading = Math.atan2(vg * ue - we, vg * un - wn);
            vgN = vg * un;
            vgE = vg * ue;
            if (stepD >= horiz - 1e-3) {
                s.legIdx += 1;
                if (s.legIdx >= wps.length - 1) s.finished = true;
            }
        }

        const pTrue = electricPowerRequired(VEH, s.vCruise, s.altM, vz, 0.0, s.trueDcd0);
        const bo = batteryStep(s.soc, s.vp, s.trueR0, pTrue, dtS, s.batt);
        s.soc = bo.soc;
        s.vp = bo.vp;
        if (bo.brownout) s.brownout = true;
        s.simTimeS += dtS;

        const pkt = {
            dt_s: dtS,
            airspeed_ms: s.vCruise,
            heading_rad: heading,
            climb_rate_ms: vz,
            alt_m: s.altM,
            bank_rad: 0.0,
            meas_v_term_v: bo.vTerm + s.rng.normal() * 0.03,
            meas_vg_north_ms: vgN + s.rng.normal() * 0.25,
            meas_vg_east_ms: vgE + s.rng.normal() * 0.25,
            meas_p_elec_w: pTrue + s.rng.normal() * 4.0,
        };
        ukfStep(s.ukf, pkt, VEH, s.batt);

        const remWps = s.finished
            ? [[s.northM, s.eastM, s.altM]]
            : [[s.northM, s.eastM, s.altM], ...wps.slice(s.legIdx + 1)];
        const liveWind = {
            wind_north_ms: s.ukf.x[4],
            wind_east_ms: s.ukf.x[5],
            gust_sigma_ms: s.wind.gust_sigma_ms,
            ou_tau_s: s.wind.ou_tau_s,
            r0_sigma_frac: 0.10,
            dcd0_sigma: 0.002,
        };
        const mc = runMonteCarlo(VEH, s.batt, remWps, liveWind, {
            nRuns: 120,
            vCruise: s.vCruise,
            vLoiter: 14.0,
            loiterS: s.finished ? 0.0 : s.route.loiter_s,
            dsM: 400.0,
            socInit: s.ukf.x[0],
            socStd: Math.max(Math.sqrt(s.ukf.P[0]), 0.008),
            vpInit: s.ukf.x[1],
            r0Mean: s.ukf.x[2],
            dcd0Mean: s.ukf.x[3],
            includeRtb: true,
            seed: Math.floor(s.simTimeS) + 42,
        });
        const risk = summarizeRisk(mc, s.batt.soc_reserve, s.route.tot_limit_s);
        const advisory = evaluateAdvisory(risk.p_success, risk.cvar_95_soc, s.batt.soc_reserve, risk.min_vterm_p05, s.batt.v_cutoff_v);

        return {
            truth: {
                sim_time_s: s.simTimeS,
                dist_m: s.distM,
                north_m: s.northM,
                east_m: s.eastM,
                alt_m: s.altM,
                true_soc: s.soc,
                true_vterm: bo.vTerm,
                true_r0_ohm: s.trueR0,
                true_dcd0: s.trueDcd0,
                brownout: s.brownout,
                finished: s.finished,
            },
            ukf: {
                soc: s.ukf.x[0],
                vp: s.ukf.x[1],
                r0_ohm: s.ukf.x[2],
                dcd0: s.ukf.x[3],
                wind_n: s.ukf.x[4],
                wind_e: s.ukf.x[5],
                std: [0, 1, 2, 3, 4, 5].map((i) => Math.sqrt(Math.max(s.ukf.P[i * 6 + i], 0))),
            },
            live_risk: risk,
            advisory,
        };
    }

    async function listHistorianRuns(limit = 25) {
        await loadBundle();
        return { runs: historianRuns.slice(0, limit) };
    }

    async function exportFigures() {
        const bundle = await loadBundle();
        const files = bundle.figure_files || [];
        return {
            status: "exported",
            output_dir: "figures/ (300 DPI static archive)",
            count: files.length,
            files,
        };
    }

    return {
        evaluatePreflight,
        computePareto,
        startTwinSession,
        injectFault,
        stepTwinSession,
        listHistorianRuns,
        exportFigures,
    };
})();
