"""Automated verification suite for GramVeg physics, OpenCV tracking, benchmark, and Flask API."""

from __future__ import annotations

import unittest

from app import app
from gramveg.benchmark import run_benchmark
from gramveg.physics_engine import (
    AlertLevel,
    RoadScenario,
    SensorObservation,
    VehicleClass,
    WeatherCondition,
    compute_dynamic_safe_speed_kmh,
    compute_stopping_distance_m,
    fuse_and_assess,
)
from gramveg.vision_speed import HomographySpeedTracker, generate_synthetic_highway_sequence


class TestPhysicsAndFusion(unittest.TestCase):
    def test_wet_monsoon_increases_stopping_distance(self) -> None:
        dry = compute_stopping_distance_m(80.0, reaction_time_s=1.5, friction_coeff=0.38)
        wet = compute_stopping_distance_m(80.0, reaction_time_s=2.3, friction_coeff=0.20)
        self.assertGreater(wet, dry * 1.5)

    def test_heavy_truck_needs_longer_distance_than_car(self) -> None:
        car = compute_stopping_distance_m(70.0, 1.8, 0.27, vehicle_class=VehicleClass.CAR_SUV)
        truck = compute_stopping_distance_m(70.0, 1.8, 0.27, vehicle_class=VehicleClass.BUS_TRUCK)
        self.assertGreater(truck, car)

    def test_dynamic_safe_speed_drops_in_monsoon(self) -> None:
        dry_safe = compute_dynamic_safe_speed_kmh(140.0, 1.5, 0.38, nominal_limit_kmh=50.0)
        fog_safe = compute_dynamic_safe_speed_kmh(45.0, 2.2, 0.30, nominal_limit_kmh=35.0)
        self.assertLessEqual(fog_safe, 35.0)
        self.assertGreaterEqual(dry_safe, fog_safe)

    def test_night_glare_shifts_weight_to_dual_gate(self) -> None:
        obs = SensorObservation(
            scenario=RoadScenario.VILLAGE_CROSSING,
            weather=WeatherCondition.NIGHT_GLARE,
            vehicle_class=VehicleClass.CAR_SUV,
            dual_gate_delta_t_s=5.0 / (82.0 / 3.6),
            vision_speed_kmh=64.0,
            vision_quality=0.25,
            crossing_occupied=True,
        )
        res = fuse_and_assess(obs)
        self.assertGreater(res.dual_gate_weight, 0.80)
        self.assertIn(res.alert_level, (AlertLevel.CRITICAL_ALERT, AlertLevel.ENFORCEMENT_LOGGED))
        self.assertTrue(res.crossing_beacon_active)

    def test_uncertainty_guard_blocks_unreliable_echallan(self) -> None:
        # Vision-only in heavy monsoon has wide CI (>8 km/h) -> must refuse automated e-Challan
        obs = SensorObservation(
            scenario=RoadScenario.VILLAGE_CROSSING,
            weather=WeatherCondition.HEAVY_MONSOON,
            vehicle_class=VehicleClass.BUS_TRUCK,
            dual_gate_delta_t_s=None,
            vision_speed_kmh=84.0,
            vision_quality=0.22,
            crossing_occupied=False,
        )
        res = fuse_and_assess(obs)
        self.assertEqual(res.alert_level, AlertLevel.ENFORCEMENT_LOGGED)
        self.assertFalse(res.enforcement_eligible)
        self.assertIsNone(res.evidence_hash)
        self.assertIsNotNone(res.enforcement_skip_reason)

    def test_tamper_evident_hash_generated_when_confident(self) -> None:
        obs = SensorObservation(
            scenario=RoadScenario.VILLAGE_CROSSING,
            weather=WeatherCondition.DRY_DAY,
            vehicle_class=VehicleClass.CAR_SUV,
            dual_gate_delta_t_s=5.0 / (88.0 / 3.6),
            vision_speed_kmh=86.5,
            vision_quality=0.92,
            crossing_occupied=True,
        )
        res = fuse_and_assess(obs)
        self.assertTrue(res.enforcement_eligible)
        self.assertIsNotNone(res.evidence_hash)
        self.assertEqual(len(res.evidence_hash or ""), 64)


class TestVisionTracker(unittest.TestCase):
    def test_dry_day_homography_tracks_speed_accurately(self) -> None:
        frames = generate_synthetic_highway_sequence(
            true_speed_kmh=72.0,
            weather=WeatherCondition.DRY_DAY,
            vehicle_class=VehicleClass.CAR_SUV,
            seed=101,
        )
        tracker = HomographySpeedTracker(fps=20.0)
        meas = tracker.process_sequence(frames)
        self.assertIsNotNone(meas.estimated_speed_kmh)
        self.assertLess(abs((meas.estimated_speed_kmh or 0.0) - 72.0), 10.0)
        self.assertGreater(meas.vision_quality, 0.5)

    def test_adverse_weather_lowers_vision_quality(self) -> None:
        dry_frames = generate_synthetic_highway_sequence(65.0, WeatherCondition.DRY_DAY, seed=7)
        fog_frames = generate_synthetic_highway_sequence(65.0, WeatherCondition.DENSE_FOG, seed=7)
        glare_frames = generate_synthetic_highway_sequence(65.0, WeatherCondition.NIGHT_GLARE, seed=7)
        tracker = HomographySpeedTracker(fps=20.0)

        q_dry = tracker.process_sequence(dry_frames).vision_quality
        q_fog = tracker.process_sequence(fog_frames).vision_quality
        q_glare = tracker.process_sequence(glare_frames).vision_quality

        self.assertLess(q_fog, q_dry)
        self.assertLess(q_glare, q_dry)


class TestBenchmarkAndFlaskAPI(unittest.TestCase):
    def test_benchmark_runs_all_conditions(self) -> None:
        report = run_benchmark(seed=2027)
        self.assertEqual(report["total_trials"], 30)
        self.assertEqual(len(report["conditions"]), 5)

    def test_flask_endpoints(self) -> None:
        client = app.test_client()
        self.assertEqual(client.get("/").status_code, 200)
        self.assertEqual(client.get("/static/styles.css").status_code, 200)
        self.assertEqual(client.get("/static/app.js").status_code, 200)

        cfg = client.get("/api/config")
        self.assertEqual(cfg.status_code, 200)
        self.assertGreater(cfg.get_json()["total_bom_inr"], 0)

        assess = client.post(
            "/api/assess",
            json={
                "scenario": "village_crossing",
                "weather": "night_glare",
                "vehicle_class": "car_suv",
                "dual_gate_speed_kmh": 84.0,
                "crossing_occupied": True,
            },
        )
        self.assertEqual(assess.status_code, 200)
        self.assertTrue(assess.get_json()["crossing_beacon_active"])

        probe = client.post(
            "/api/vision-probe",
            json={
                "scenario": "blind_curve",
                "weather": "light_rain",
                "vehicle_class": "bus_truck",
                "true_speed_kmh": 78.0,
                "crossing_occupied": False,
                "oncoming_heavy_vehicle": True,
            },
        )
        self.assertEqual(probe.status_code, 200)
        data = probe.get_json()
        self.assertIn("annotated_jpeg_b64", data["vision"])
        self.assertTrue(len(data["vision"]["annotated_jpeg_b64"]) > 100)
        self.assertEqual(data["assessment"]["alert_level"], "ENFORCEMENT_LOGGED")

        bench = client.get("/api/benchmark")
        self.assertEqual(bench.status_code, 200)
        events = client.get("/api/events")
        self.assertEqual(events.status_code, 200)
        self.assertGreaterEqual(len(events.get_json()["events"]), 1)


if __name__ == "__main__":
    unittest.main()
