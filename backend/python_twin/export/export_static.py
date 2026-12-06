# Exports static JSON data from the compiled C++20 Digital Twin for GitHub Pages

import json
import os
import sys
import numpy as np

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
if ROOT_DIR not in sys.path:
    sys.path.insert(0, ROOT_DIR)

from backend.python_twin.bridge.cpp_loader import (
    CppTwinBridge,
    benchmark_routes,
    default_battery,
    default_vehicle,
    default_wind,
)
from backend.python_twin.risk_planning.cvar_metrics import (
    compute_pnr_fraction,
    summarize_monte_carlo_risk,
)
from backend.python_twin.risk_planning.pareto_planner import (
    evaluate_supervisory_advisory,
    generate_pareto_frontier,
)


def export_static_bundle(output_path: str = None) -> str:
    if output_path is None:
        output_path = os.path.join(ROOT_DIR, "frontend", "static_data.json")

    bridge = CppTwinBridge()
    veh = default_vehicle()
    batt = default_battery()
    wind = default_wind()
    routes = benchmark_routes()

    v_grid = np.linspace(11.0, 28.0, 35)
    p_curve = bridge.compute_power_curve(veh, v_grid, alt_m=150.0, dcd0=0.0)

    routes_out = []
    historian_runs = []
    run_id = 1
    for idx, route in enumerate(routes):
        nom = bridge.run_single_mission(
            veh, batt, route["waypoints"], wind,
            v_cruise_ms=18.0, v_loiter_ms=14.0,
            loiter_time_s=route["loiter_s"], include_rtb=True,
        )
        mc = bridge.run_monte_carlo(
            veh, batt, route["waypoints"], wind,
            n_runs=1000, v_cruise_ms=18.0, v_loiter_ms=14.0,
            loiter_time_s=route["loiter_s"], include_rtb=True,
            seed=42 + idx * 101,
        )
        stats = summarize_monte_carlo_risk(
            mc, soc_reserve=batt.soc_reserve, tot_limit_s=route["tot_limit_s"]
        )
        adv = evaluate_supervisory_advisory(
            stats["p_success"], stats["cvar_95_soc"], batt.soc_reserve,
            stats["min_vterm_p05"], batt.v_cutoff_v,
        )
        pnr = compute_pnr_fraction(nom["soc"], batt.soc_reserve)
        stride = max(1, len(nom["dist_m"]) // 160)
        routes_out.append({
            "name": route["name"],
            "waypoints": route["waypoints"],
            "nominal": {
                "final_soc": round(float(nom["final_soc"]), 5),
                "min_v_term_v": round(float(nom["min_v_term_v"]), 4),
                "total_time_s": round(float(nom["total_time_s"]), 2),
                "total_dist_m": round(float(nom["total_dist_m"]), 2),
                "brownout": bool(nom["brownout"]),
                "rtb_ok": bool(nom["rtb_ok"]),
                "pnr_fraction": round(float(pnr), 4),
                "dist_km": [round(float(x), 3) for x in (nom["dist_m"][::stride] / 1000.0)],
                "time_min": [round(float(x), 3) for x in (nom["time_s"][::stride] / 60.0)],
                "soc": [round(float(x), 5) for x in nom["soc"][::stride]],
                "v_term_v": [round(float(x), 4) for x in nom["v_term_v"][::stride]],
                "power_w": [round(float(x), 2) for x in nom["power_w"][::stride]],
            },
            "risk": stats,
            "advisory": adv,
        })
        historian_runs.append({
            "run_id": run_id,
            "timestamp_utc": "2026-12-06T12:00:00+00:00",
            "route_name": route["name"],
            "airspeed_ms": 18.0,
            "wind_n_ms": float(wind.wind_north_ms),
            "p_success": round(float(stats["p_success"]), 4),
            "cvar_95_soc": round(float(stats["cvar_95_soc"]), 4),
            "soc_mean": round(float(stats["soc_mean"]), 4),
            "min_vterm_p05": round(float(stats["min_vterm_p05"]), 3),
            "advisory_code": adv["code"],
        })
        run_id += 1

    pareto = generate_pareto_frontier(bridge, veh, batt, routes, wind, n_runs=350)
    figs_dir = os.path.join(ROOT_DIR, "output_figures")
    figure_files = sorted(f for f in os.listdir(figs_dir) if f.endswith(".png")) if os.path.isdir(figs_dir) else []

    payload = {
        "default_params": {
            "v_cruise_ms": 18.0,
            "v_loiter_ms": 14.0,
            "wind_north_ms": -4.0,
            "wind_east_ms": 1.5,
            "gust_sigma_ms": 1.8,
            "r0_ohm": 0.085,
            "n_runs": 1000,
        },
        "routes_config": routes,
        "default_preflight": {
            "power_curve": {
                "airspeed_ms": [round(float(x), 3) for x in v_grid],
                "power_w": [round(float(x), 2) for x in p_curve],
            },
            "routes": routes_out,
        },
        "default_pareto": pareto,
        "historian_runs": list(reversed(historian_runs)),
        "figure_files": figure_files,
    }

    os.makedirs(os.path.dirname(output_path), exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as f:
        json.dump(payload, f, separators=(",", ":"))
    return output_path


if __name__ == "__main__":
    out = export_static_bundle()
    print(f"Exported {out} ({os.path.getsize(out) / 1024:.1f} KB)")
