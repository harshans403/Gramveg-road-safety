"""GramVeg Flask Web Server & Interactive Rural Road Safety PoC API."""

from __future__ import annotations

import base64
from collections import deque
from dataclasses import asdict
from typing import Any, Deque, Dict, Optional

import cv2
from flask import Flask, jsonify, render_template, request

from gramveg.benchmark import run_benchmark
from gramveg.physics_engine import (
    CONDITION_PROFILES,
    SCENARIO_GEOMETRIES,
    RoadScenario,
    SensorObservation,
    VehicleClass,
    WeatherCondition,
    fuse_and_assess,
)
from gramveg.vision_speed import HomographySpeedTracker, generate_synthetic_highway_sequence


app = Flask(__name__)
EVENT_LOG: Deque[Dict[str, Any]] = deque(maxlen=40)
_CACHED_BENCHMARK: Optional[Dict[str, Any]] = None

DEPLOYMENT_BOM = [
    {"component": "Edge Compute (Orange Pi Zero 3 / RPi Zero 2W)", "unit_cost_inr": 2100, "purpose": "Local fusion, SSD physics & store-and-forward queue"},
    {"component": "Dual-Beam IR / Piezo Roadside Gates (2x @ 5m)", "unit_cost_inr": 1450, "purpose": "All-weather baseline velocity & wheelbase timing"},
    {"component": "Weatherproof Wide-Dynamic CMOS Camera (IP66)", "unit_cost_inr": 1350, "purpose": "Homography verification & crossing occupancy"},
    {"component": "High-Brightness Solar LED Matrix + Strobe Beacon", "unit_cost_inr": 1950, "purpose": "150m upstream dynamic speed/SSD & crossing warning"},
    {"component": "20W Solar Panel + 12V 12Ah LiFePO4 + MPPT", "unit_cost_inr": 1250, "purpose": "3.5-day off-grid monsoon autonomy"},
    {"component": "LoRaWAN / 4G LTE-M Telemetry + IP65 Enclosure", "unit_cost_inr": 950, "purpose": "Tamper-evident blackspot & e-Challan sync"},
]


def _parse_enum(enum_cls: Any, value: Any, default: Any) -> Any:
    if value is None:
        return default
    try:
        return enum_cls(value)
    except ValueError:
        return default


@app.route("/")
def index() -> str:
    return render_template("index.html")


@app.route("/api/config", methods=["GET"])
def api_config() -> Any:
    return jsonify(
        {
            "scenarios": {k.value: asdict(v) for k, v in SCENARIO_GEOMETRIES.items()},
            "conditions": {k.value: asdict(v) for k, v in CONDITION_PROFILES.items()},
            "vehicle_classes": [v.value for v in VehicleClass],
            "bom": DEPLOYMENT_BOM,
            "total_bom_inr": sum(item["unit_cost_inr"] for item in DEPLOYMENT_BOM),
        }
    )


@app.route("/api/assess", methods=["POST"])
def api_assess() -> Any:
    payload = request.get_json(silent=True) or {}
    scenario = _parse_enum(RoadScenario, payload.get("scenario"), RoadScenario.VILLAGE_CROSSING)
    weather = _parse_enum(WeatherCondition, payload.get("weather"), WeatherCondition.DRY_DAY)
    vehicle_class = _parse_enum(VehicleClass, payload.get("vehicle_class"), VehicleClass.CAR_SUV)

    dg_dt = payload.get("dual_gate_delta_t_s")
    if dg_dt is None and payload.get("dual_gate_speed_kmh") is not None:
        spd = float(payload["dual_gate_speed_kmh"])
        dg_dt = 5.0 / max(1.0, spd / 3.6)

    obs = SensorObservation(
        scenario=scenario,
        weather=weather,
        vehicle_class=vehicle_class,
        dual_gate_delta_t_s=float(dg_dt) if dg_dt is not None else None,
        vision_speed_kmh=(
            float(payload["vision_speed_kmh"]) if payload.get("vision_speed_kmh") is not None else None
        ),
        vision_quality=(
            float(payload["vision_quality"]) if payload.get("vision_quality") is not None else None
        ),
        crossing_occupied=bool(payload.get("crossing_occupied", False)),
        oncoming_heavy_vehicle=bool(payload.get("oncoming_heavy_vehicle", False)),
        node_id=str(payload.get("node_id", "OD-NH16-KHORDA-04")),
    )
    assessment = fuse_and_assess(obs).to_dict()
    if assessment["alert_level"] != "CLEAR":
        EVENT_LOG.appendleft(assessment)
    return jsonify(assessment)


@app.route("/api/vision-probe", methods=["POST"])
def api_vision_probe() -> Any:
    payload = request.get_json(silent=True) or {}
    scenario = _parse_enum(RoadScenario, payload.get("scenario"), RoadScenario.VILLAGE_CROSSING)
    weather = _parse_enum(WeatherCondition, payload.get("weather"), WeatherCondition.DRY_DAY)
    vehicle_class = _parse_enum(VehicleClass, payload.get("vehicle_class"), VehicleClass.CAR_SUV)
    true_speed = float(payload.get("true_speed_kmh", 78.0))
    crossing = bool(payload.get("crossing_occupied", True))
    oncoming = bool(payload.get("oncoming_heavy_vehicle", False))
    dual_gate_fault = bool(payload.get("dual_gate_fault", False))
    seed = int(payload.get("seed", 42))

    frames = generate_synthetic_highway_sequence(
        true_speed_kmh=true_speed,
        weather=weather,
        vehicle_class=vehicle_class,
        crossing_occupied=crossing,
        seed=seed,
    )
    tracker = HomographySpeedTracker(fps=20.0)
    vis = tracker.process_sequence(frames)

    dg_dt = None if dual_gate_fault else (5.0 / max(1.0, true_speed / 3.6))
    obs = SensorObservation(
        scenario=scenario,
        weather=weather,
        vehicle_class=vehicle_class,
        dual_gate_delta_t_s=dg_dt,
        vision_speed_kmh=vis.estimated_speed_kmh,
        vision_quality=vis.vision_quality,
        crossing_occupied=crossing,
        oncoming_heavy_vehicle=oncoming,
    )
    assessment = fuse_and_assess(obs).to_dict()
    if assessment["alert_level"] != "CLEAR":
        EVENT_LOG.appendleft(assessment)

    jpeg_b64 = ""
    if vis.annotated_frame_bgr is not None:
        ok, buf = cv2.imencode(".jpg", vis.annotated_frame_bgr, [cv2.IMWRITE_JPEG_QUALITY, 86])
        if ok:
            jpeg_b64 = base64.b64encode(buf.tobytes()).decode("ascii")

    return jsonify(
        {
            "true_speed_kmh": true_speed,
            "vision": {
                "estimated_speed_kmh": vis.estimated_speed_kmh,
                "vision_quality": vis.vision_quality,
                "glare_fraction": vis.glare_fraction,
                "contrast_score": vis.contrast_score,
                "tracked_frames": vis.tracked_frames,
                "total_frames": vis.total_frames,
                "failure_reason": vis.failure_reason,
                "annotated_jpeg_b64": jpeg_b64,
            },
            "assessment": assessment,
        }
    )


@app.route("/api/benchmark", methods=["GET"])
def api_benchmark() -> Any:
    global _CACHED_BENCHMARK
    if _CACHED_BENCHMARK is None or request.args.get("refresh") == "1":
        _CACHED_BENCHMARK = run_benchmark()
    return jsonify(_CACHED_BENCHMARK)


@app.route("/api/events", methods=["GET"])
def api_events() -> Any:
    return jsonify({"events": list(EVENT_LOG)})


if __name__ == "__main__":
    app.run(host="127.0.0.1", port=5050, debug=False)
