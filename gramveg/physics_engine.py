"""IRC-based Stopping Sight Distance (SSD), dynamic safe speed, and sensor fusion engine.

Implements Indian Roads Congress (IRC:73 / IRC:SP:84) longitudinal stopping physics,
multi-sensor fusion (Dual-Gate roadside timing + Monocular Vision), crossing-occupancy
risk scoring, and tamper-evident enforcement packet generation with uncertainty guards.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from enum import Enum
import hashlib
import json
import math
import time
from typing import Dict, List, Optional


GRAVITY_MPS2 = 9.81


class RoadScenario(str, Enum):
    VILLAGE_CROSSING = "village_crossing"
    BLIND_CURVE = "blind_curve"
    SCHOOL_ZONE = "school_zone"


class WeatherCondition(str, Enum):
    DRY_DAY = "dry_day"
    NIGHT_GLARE = "night_glare"
    LIGHT_RAIN = "light_rain"
    HEAVY_MONSOON = "heavy_monsoon"
    DENSE_FOG = "dense_fog"


class VehicleClass(str, Enum):
    TWO_WHEELER = "two_wheeler"
    CAR_SUV = "car_suv"
    BUS_TRUCK = "bus_truck"
    TRACTOR_SLOW = "tractor_slow"


class AlertLevel(str, Enum):
    CLEAR = "CLEAR"
    ADVISORY = "ADVISORY"
    CRITICAL_ALERT = "CRITICAL_ALERT"
    ENFORCEMENT_LOGGED = "ENFORCEMENT_LOGGED"


@dataclass(frozen=True)
class ConditionProfile:
    """Physical friction, driver reaction time, and sensor reliability per condition."""

    condition: WeatherCondition
    label: str
    friction_coeff: float
    reaction_time_s: float
    visibility_m: float
    vision_confidence: float  # 0.0 - 1.0 expected camera reliability
    dual_gate_confidence: float  # 0.0 - 1.0 expected IR/piezo reliability
    base_speed_limit_kmh: float


CONDITION_PROFILES: Dict[WeatherCondition, ConditionProfile] = {
    WeatherCondition.DRY_DAY: ConditionProfile(
        condition=WeatherCondition.DRY_DAY,
        label="Dry Daylight",
        friction_coeff=0.38,
        reaction_time_s=1.5,
        visibility_m=220.0,
        vision_confidence=0.92,
        dual_gate_confidence=0.96,
        base_speed_limit_kmh=50.0,
    ),
    WeatherCondition.NIGHT_GLARE: ConditionProfile(
        condition=WeatherCondition.NIGHT_GLARE,
        label="Night (High-Beam Glare)",
        friction_coeff=0.36,
        reaction_time_s=2.1,
        visibility_m=95.0,
        vision_confidence=0.45,
        dual_gate_confidence=0.95,
        base_speed_limit_kmh=45.0,
    ),
    WeatherCondition.LIGHT_RAIN: ConditionProfile(
        condition=WeatherCondition.LIGHT_RAIN,
        label="Light Rain (Wet Asphalt)",
        friction_coeff=0.27,
        reaction_time_s=1.8,
        visibility_m=120.0,
        vision_confidence=0.68,
        dual_gate_confidence=0.93,
        base_speed_limit_kmh=45.0,
    ),
    WeatherCondition.HEAVY_MONSOON: ConditionProfile(
        condition=WeatherCondition.HEAVY_MONSOON,
        label="Heavy Monsoon (Standing Water)",
        friction_coeff=0.20,
        reaction_time_s=2.3,
        visibility_m=60.0,
        vision_confidence=0.28,
        dual_gate_confidence=0.84,
        base_speed_limit_kmh=35.0,
    ),
    WeatherCondition.DENSE_FOG: ConditionProfile(
        condition=WeatherCondition.DENSE_FOG,
        label="Dense Winter Fog",
        friction_coeff=0.30,
        reaction_time_s=2.2,
        visibility_m=45.0,
        vision_confidence=0.22,
        dual_gate_confidence=0.94,
        base_speed_limit_kmh=35.0,
    ),
}


@dataclass(frozen=True)
class ScenarioGeometry:
    """Site geometry for a rural highway risk zone."""

    scenario: RoadScenario
    label: str
    sensor_to_hazard_m: float
    grade_percent: float  # negative = downhill (increases stopping distance)
    sight_distance_m: float
    gate_spacing_m: float = 5.0
    protected_users: str = "Pedestrians, two-wheeler riders, school children, cyclists"


SCENARIO_GEOMETRIES: Dict[RoadScenario, ScenarioGeometry] = {
    RoadScenario.VILLAGE_CROSSING: ScenarioGeometry(
        scenario=RoadScenario.VILLAGE_CROSSING,
        label="Village Median Opening (NH Corridor)",
        sensor_to_hazard_m=140.0,
        grade_percent=-1.0,
        sight_distance_m=150.0,
        protected_users="Crossing pedestrians, two-wheelers, cyclists, livestock",
    ),
    RoadScenario.BLIND_CURVE: ScenarioGeometry(
        scenario=RoadScenario.BLIND_CURVE,
        label="Rural Blind Curve & Embankment",
        sensor_to_hazard_m=110.0,
        grade_percent=-3.5,
        sight_distance_m=85.0,
        protected_users="Oncoming two-wheelers, rural autos, cyclists",
    ),
    RoadScenario.SCHOOL_ZONE: ScenarioGeometry(
        scenario=RoadScenario.SCHOOL_ZONE,
        label="Rural Highway School Crossing",
        sensor_to_hazard_m=125.0,
        grade_percent=0.0,
        sight_distance_m=130.0,
        protected_users="School children, parents on two-wheelers, pedestrians",
    ),
}


# Heavy vehicles have longer brake lag and lower effective deceleration on rural roads
VEHICLE_BRAKE_FACTOR: Dict[VehicleClass, float] = {
    VehicleClass.TWO_WHEELER: 0.92,
    VehicleClass.CAR_SUV: 1.00,
    VehicleClass.BUS_TRUCK: 0.78,
    VehicleClass.TRACTOR_SLOW: 0.72,
}


def compute_stopping_distance_m(
    speed_kmh: float,
    reaction_time_s: float,
    friction_coeff: float,
    grade_percent: float = 0.0,
    vehicle_class: VehicleClass = VehicleClass.CAR_SUV,
) -> float:
    """Compute physical Stopping Sight Distance (SSD) in meters per IRC:73.

    d_stop = v * t_r + v^2 / (2 * g * (f_eff + G))
    where G = grade_percent / 100.0 (negative for downhill).
    """
    if speed_kmh <= 0.0:
        return 0.0

    v_mps = speed_kmh / 3.6
    brake_factor = VEHICLE_BRAKE_FACTOR.get(vehicle_class, 1.0)
    f_eff = max(0.10, friction_coeff * brake_factor + (grade_percent / 100.0))

    reaction_dist = v_mps * reaction_time_s
    braking_dist = (v_mps * v_mps) / (2.0 * GRAVITY_MPS2 * f_eff)
    return round(reaction_dist + braking_dist, 2)


def compute_dynamic_safe_speed_kmh(
    available_distance_m: float,
    reaction_time_s: float,
    friction_coeff: float,
    grade_percent: float = 0.0,
    vehicle_class: VehicleClass = VehicleClass.CAR_SUV,
    nominal_limit_kmh: float = 50.0,
) -> float:
    """Invert SSD equation to find max speed that stops within available_distance_m.

    Solves: (1 / (2*g*f_eff)) * v^2 + t_r * v - d_avail = 0
    Capped at nominal_limit_kmh so wet/low-visibility never raises speed limit.
    """
    if available_distance_m <= 1.0:
        return 15.0

    brake_factor = VEHICLE_BRAKE_FACTOR.get(vehicle_class, 1.0)
    f_eff = max(0.10, friction_coeff * brake_factor + (grade_percent / 100.0))
    a = 1.0 / (2.0 * GRAVITY_MPS2 * f_eff)
    b = reaction_time_s
    c = -available_distance_m

    discriminant = b * b - 4.0 * a * c
    if discriminant <= 0.0:
        return 15.0
    v_mps = (-b + math.sqrt(discriminant)) / (2.0 * a)
    v_kmh = v_mps * 3.6
    # Round down to nearest 5 km/h for clear LED signage, minimum 20 km/h
    snapped = max(20.0, math.floor(min(v_kmh, nominal_limit_kmh) / 5.0) * 5.0)
    return float(snapped)


@dataclass
class SensorObservation:
    """Raw measurements from roadside dual-gate sensors and optional monocular camera."""

    scenario: RoadScenario
    weather: WeatherCondition
    vehicle_class: VehicleClass = VehicleClass.CAR_SUV
    dual_gate_delta_t_s: Optional[float] = None
    gate_spacing_m: float = 5.0
    vision_speed_kmh: Optional[float] = None
    vision_quality: Optional[float] = None  # 0.0 - 1.0 runtime quality (glare/rain)
    crossing_occupied: bool = False
    oncoming_heavy_vehicle: bool = False
    node_id: str = "OD-NH16-KHORDA-04"
    timestamp_s: float = field(default_factory=time.time)


@dataclass
class FusedAssessment:
    """Fused speed estimate, stopping risk, deterrence commands, and evidence packet."""

    node_id: str
    timestamp_s: float
    scenario: str
    weather: str
    vehicle_class: str
    fused_speed_kmh: float
    speed_uncertainty_kmh: float
    dual_gate_speed_kmh: Optional[float]
    vision_speed_kmh: Optional[float]
    dual_gate_weight: float
    vision_weight: float
    dynamic_safe_speed_kmh: float
    stopping_distance_m: float
    available_distance_m: float
    safety_margin_m: float
    time_to_hazard_s: float
    crossing_occupied: bool
    oncoming_heavy_vehicle: bool
    alert_level: AlertLevel
    led_sign_line1: str
    led_sign_line2: str
    crossing_beacon_active: bool
    crossing_audio_chime: bool
    enforcement_eligible: bool
    enforcement_skip_reason: Optional[str]
    evidence_hash: Optional[str]
    failure_warnings: List[str]

    def to_dict(self) -> Dict[str, object]:
        data = asdict(self)
        data["alert_level"] = self.alert_level.value
        return data


def _build_evidence_hash(payload: Dict[str, object]) -> str:
    canonical = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(canonical).hexdigest()


def fuse_and_assess(obs: SensorObservation) -> FusedAssessment:
    """Fuse dual-gate + vision measurements and compute safety + deterrence actions."""
    profile = CONDITION_PROFILES[obs.weather]
    geom = SCENARIO_GEOMETRIES[obs.scenario]

    failure_warnings: List[str] = []

    # 1. Dual-gate speed estimation (v = d / dt)
    dg_speed: Optional[float] = None
    dg_var = 1e6
    if obs.dual_gate_delta_t_s is not None:
        if obs.dual_gate_delta_t_s <= 0.04 or obs.dual_gate_delta_t_s > 10.0:
            failure_warnings.append(
                f"Dual-gate delta_t={obs.dual_gate_delta_t_s:.3f}s out of plausible bounds (possible double-trigger or stall)."
            )
        else:
            dg_speed = (obs.gate_spacing_m / obs.dual_gate_delta_t_s) * 3.6
            # Timing jitter ~ +/- 3 ms + rain splash uncertainty
            base_sigma = 1.5 + (1.0 - profile.dual_gate_confidence) * 14.0
            dg_var = base_sigma ** 2

    # 2. Monocular vision speed estimation
    vis_speed: Optional[float] = None
    vis_var = 1e6
    vis_conf = profile.vision_confidence
    if obs.vision_quality is not None:
        vis_conf = max(0.05, min(1.0, obs.vision_quality))

    if obs.vision_speed_kmh is not None:
        if vis_conf < 0.35:
            failure_warnings.append(
                f"Vision confidence degraded ({vis_conf:.2f}) under {profile.label}; shifting trust to roadside dual-gate."
            )
        vis_speed = max(0.0, obs.vision_speed_kmh)
        vis_sigma = 2.5 + (1.0 - vis_conf) * 28.0
        vis_var = vis_sigma ** 2

    # 3. Inverse-variance Bayesian fusion
    if dg_speed is not None and vis_speed is not None:
        inv_dg = 1.0 / dg_var
        inv_vis = 1.0 / vis_var
        total_inv = inv_dg + inv_vis
        w_dg = inv_dg / total_inv
        w_vis = inv_vis / total_inv
        fused_speed = w_dg * dg_speed + w_vis * vis_speed
        fused_sigma = math.sqrt(1.0 / total_inv)
        # Disagreement check (e.g., dual-gate tailgating vs vision occlusion)
        if abs(dg_speed - vis_speed) > 15.0:
            failure_warnings.append(
                f"Sensor disagreement ({abs(dg_speed - vis_speed):.1f} km/h): dual-gate={dg_speed:.1f}, vision={vis_speed:.1f}."
            )
            fused_sigma = max(fused_sigma, abs(dg_speed - vis_speed) * 0.45)
    elif dg_speed is not None:
        w_dg, w_vis = 1.0, 0.0
        fused_speed = dg_speed
        fused_sigma = math.sqrt(dg_var)
        failure_warnings.append("Vision feed unavailable; operating on dual-gate fallback.")
    elif vis_speed is not None:
        w_dg, w_vis = 0.0, 1.0
        fused_speed = vis_speed
        fused_sigma = math.sqrt(vis_var)
        failure_warnings.append("Dual-gate unavailable; operating on monocular vision only.")
    else:
        w_dg, w_vis = 0.0, 0.0
        fused_speed = 0.0
        fused_sigma = 99.0
        failure_warnings.append("CRITICAL: Both sensing modalities failed to produce a valid reading.")

    fused_speed = round(fused_speed, 1)
    uncertainty_kmh = round(1.96 * fused_sigma, 1)  # 95% confidence half-width

    # 4. Effective sight/available distance under current weather & blind-curve traffic
    effective_sight = min(geom.sensor_to_hazard_m, profile.visibility_m, geom.sight_distance_m)
    if obs.oncoming_heavy_vehicle and obs.scenario == RoadScenario.BLIND_CURVE:
        # Oncoming vehicle cuts available stopping distance roughly in half
        effective_sight = max(35.0, effective_sight * 0.55)

    dynamic_safe_speed = compute_dynamic_safe_speed_kmh(
        available_distance_m=effective_sight,
        reaction_time_s=profile.reaction_time_s,
        friction_coeff=profile.friction_coeff,
        grade_percent=geom.grade_percent,
        vehicle_class=obs.vehicle_class,
        nominal_limit_kmh=profile.base_speed_limit_kmh,
    )

    if obs.crossing_occupied:
        # Active vulnerable road user at crossing reduces safe target speed further
        dynamic_safe_speed = max(20.0, min(dynamic_safe_speed, 30.0))

    stopping_dist = compute_stopping_distance_m(
        speed_kmh=fused_speed,
        reaction_time_s=profile.reaction_time_s,
        friction_coeff=profile.friction_coeff,
        grade_percent=geom.grade_percent,
        vehicle_class=obs.vehicle_class,
    )
    safety_margin = round(geom.sensor_to_hazard_m - stopping_dist, 2)
    v_mps = max(0.5, fused_speed / 3.6)
    time_to_hazard = round(geom.sensor_to_hazard_m / v_mps, 2)

    # 5. Deterrence & Alert State Machine
    excess_speed = fused_speed - dynamic_safe_speed
    imminent_hazard = (
        safety_margin < 10.0
        or (obs.crossing_occupied and fused_speed > 35.0)
        or (obs.oncoming_heavy_vehicle and obs.scenario == RoadScenario.BLIND_CURVE and fused_speed > 40.0)
    )

    if fused_speed <= 0.1:
        alert_level = AlertLevel.CLEAR
        line1 = f"LIMIT {int(dynamic_safe_speed)} KM/H"
        line2 = f"{profile.label.upper()}"
    elif imminent_hazard or excess_speed >= 15.0:
        alert_level = AlertLevel.ENFORCEMENT_LOGGED if excess_speed >= 15.0 else AlertLevel.CRITICAL_ALERT
        if obs.crossing_occupied:
            line1 = f"SLOW! {int(round(fused_speed))} KM/H"
            line2 = "CROSSING OCCUPIED"
        elif obs.oncoming_heavy_vehicle and obs.scenario == RoadScenario.BLIND_CURVE:
            line1 = f"SLOW! {int(round(fused_speed))} KM/H"
            line2 = "ONCOMING BLIND CURVE"
        else:
            line1 = f"OVERSPEED {int(round(fused_speed))} KM/H"
            line2 = f"STOP DIST {int(round(stopping_dist))}M!"
    elif excess_speed > 3.0 or obs.crossing_occupied:
        alert_level = AlertLevel.ADVISORY
        line1 = f"YOUR SPEED {int(round(fused_speed))}"
        line2 = f"SAFE LIMIT {int(dynamic_safe_speed)} KM/H"
    else:
        alert_level = AlertLevel.CLEAR
        line1 = f"THANK YOU {int(round(fused_speed))} KM/H"
        line2 = f"SAFE STOP {int(round(stopping_dist))}M"

    crossing_beacon = alert_level in (AlertLevel.CRITICAL_ALERT, AlertLevel.ENFORCEMENT_LOGGED) or (
        obs.crossing_occupied and fused_speed > 30.0
    )
    crossing_audio = alert_level in (AlertLevel.CRITICAL_ALERT, AlertLevel.ENFORCEMENT_LOGGED) and (
        obs.crossing_occupied or safety_margin < 15.0
    )

    # 6. Honest Enforcement Guard: refuse automated e-Challan if uncertainty > 8 km/h
    #    or speed minus 95% CI doesn't clearly exceed nominal limit + 5 km/h buffer.
    enforcement_eligible = False
    skip_reason: Optional[str] = None
    evidence_hash: Optional[str] = None

    if alert_level == AlertLevel.ENFORCEMENT_LOGGED:
        if uncertainty_kmh > 8.0:
            skip_reason = (
                f"Uncertainty +/-{uncertainty_kmh:.1f} km/h exceeds 8.0 km/h legal threshold; logged for audit only."
            )
            failure_warnings.append(skip_reason)
        elif (fused_speed - uncertainty_kmh) <= (profile.base_speed_limit_kmh + 5.0):
            skip_reason = "Lower 95% CI bound does not clear 5 km/h enforcement buffer; advisory warning only."
        else:
            enforcement_eligible = True
            evidence_payload = {
                "node_id": obs.node_id,
                "timestamp_s": round(obs.timestamp_s, 3),
                "scenario": obs.scenario.value,
                "weather": obs.weather.value,
                "vehicle_class": obs.vehicle_class.value,
                "fused_speed_kmh": fused_speed,
                "uncertainty_kmh": uncertainty_kmh,
                "dynamic_safe_speed_kmh": dynamic_safe_speed,
                "stopping_distance_m": stopping_dist,
            }
            evidence_hash = _build_evidence_hash(evidence_payload)

    return FusedAssessment(
        node_id=obs.node_id,
        timestamp_s=round(obs.timestamp_s, 3),
        scenario=obs.scenario.value,
        weather=obs.weather.value,
        vehicle_class=obs.vehicle_class.value,
        fused_speed_kmh=fused_speed,
        speed_uncertainty_kmh=uncertainty_kmh,
        dual_gate_speed_kmh=round(dg_speed, 1) if dg_speed is not None else None,
        vision_speed_kmh=round(vis_speed, 1) if vis_speed is not None else None,
        dual_gate_weight=round(w_dg, 3),
        vision_weight=round(w_vis, 3),
        dynamic_safe_speed_kmh=dynamic_safe_speed,
        stopping_distance_m=stopping_dist,
        available_distance_m=round(effective_sight, 1),
        safety_margin_m=safety_margin,
        time_to_hazard_s=time_to_hazard,
        crossing_occupied=obs.crossing_occupied,
        oncoming_heavy_vehicle=obs.oncoming_heavy_vehicle,
        alert_level=alert_level,
        led_sign_line1=line1,
        led_sign_line2=line2,
        crossing_beacon_active=crossing_beacon,
        crossing_audio_chime=crossing_audio,
        enforcement_eligible=enforcement_eligible,
        enforcement_skip_reason=skip_reason,
        evidence_hash=evidence_hash,
        failure_warnings=failure_warnings,
    )
