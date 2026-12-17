# Idea Submission — GramVeg: Adaptive Physics-Coupled Speed & Crossing Safety Node

**Event:** Road Safety Innovation Challenge and Hackathon 2027 (PanIIT Odisha Summit 2027)  
**Theme:** Safer Speeds on Rural Roads and Highways  

---

## 1. Theme & Exact Problem Definition

- **Selected Theme:** *Safer Speeds on Rural Roads and Highways*
- **Core Problem:** High-speed rural highways (especially two-lane and four-lane National/State Highways passing through rural settlements) experience severe collisions at **uncontrolled village median openings, school zones, and blind curves**. In 2024, **70.8%** of India's road fatalities occurred in rural areas, **~70%** of crashes were linked to over-speeding, and National Highways carried **36.6%** of deaths on ~31% of accidents.
- **Why Current Measures Fail:**
  1. Static speed-limit signs ("40 km/h") are routinely ignored and do not reflect wet monsoon friction or night glare, where a truck at 75 km/h needs more than **double** its dry stopping distance.
  2. Standard ANPR/Doppler radar gantries cost ₹15–25 Lakh per site and depend on grid power and fiber, making rural deployment infeasible.
  3. Camera-only AI speed systems fail precisely when risk is highest—night oncoming high-beam glare, dense fog, and heavy monsoon rain.

## 2. Road Users & Place

- **Target Locations:** Rural National Highway village median openings (e.g., NH-16 Khordha–Balasore corridor, NH-55 Odisha), rural school crossings, and hill/embankment blind curves on State Highways.
- **Protected Road Users:** Crossing pedestrians, school children, two-wheeler riders turning across median cuts, cyclists, and oncoming rural commuters exposed to high-speed through-traffic (buses, trucks, cars).

## 3. Proposed Solution: GramVeg

**GramVeg** is an off-grid, solar-powered roadside edge node (~₹9,050 hardware BOM per site) with a companion district audit dashboard:

1. **Dual-Modality Roadside Sensing (All-Weather Fallback):**
   - **Primary All-Weather Baseline:** Two low-cost IR/piezo gates spaced $5.0\text{ m}$ apart measure exact transit time ($\Delta t$) and vehicle class/wheelbase.
   - **Secondary Vision Verification:** A weatherproof camera runs OpenCV MOG2 foreground tracking + 4-point perspective homography (`gramveg/vision_speed.py`) while continuously scoring glare saturation, contrast, and rain-streak noise.
   - **Bayesian Inverse-Variance Fusion:** Automatically down-weights vision during night glare, fog, or heavy rain so speed estimation remains reliable without grid/cloud dependency.
2. **IRC:73 Dynamic Stopping-Sight-Distance (SSD) Engine (`gramveg/physics_engine.py`):**
   - Computes real-time stopping distance $d_{\text{stop}} = v t_r + \frac{v^2}{2 g (f_{\text{eff}} + G)}$ using road grade, vehicle class brake factor, weather friction ($\mu = 0.38$ dry, $0.27$ light rain, $0.20$ heavy monsoon), and reaction time.
   - Computes a **Dynamic Safe Speed** from effective sight distance and triggers **zero-app deterrence** before the hazard:
     - **150 m Upstream Solar LED Matrix:** Displays driver's live speed, stopping distance in meters, or `"SLOW! CROSSING OCCUPIED"` / `"ONCOMING BLIND CURVE"`.
     - **Crossing-Side Refuge Beacon & Directional Audio Chime:** Alerts pedestrians and two-wheelers waiting at the median opening when an approaching vehicle cannot stop in time.
3. **Tamper-Evident Enforcement & Blackspot Telemetry:**
   - Generates a SHA-256 signed violation packet **only** if fused 95% confidence uncertainty is $\le \pm 8.0\text{ km/h}$ and speed exceeds the limit plus a $5\text{ km/h}$ buffer. High-uncertainty detections are downgraded to advisory/engineering audit only.

## 4. Novelty

1. **Physics-Coupled Dynamic Safe Speed (Not Static Thresholds):** Replaces fixed speed limits with real-time IRC Stopping Sight Distance envelopes tailored to monsoon friction, vehicle weight class, and blind-curve geometry.
2. **Dual-Gate + Homography Fusion with Legal Uncertainty Guard:** Unlike camera-only AI speed traps that hallucinate under high-beam glare or fail in fog, GramVeg fuses low-cost physical gate timing with vision and explicitly **refuses** automated e-Challan generation when sensor confidence degrades.
3. **Two-Sided Protection (Driver + Vulnerable Crossing User):** Warns both the approaching high-speed driver (150 m upstream LED matrix) and the vulnerable pedestrian/two-wheeler at the village crossing (refuge strobe + audio chime), operating completely offline at $<40\text{ ms}$ local latency.

## 5. Road Safety Impact

- **Direct Crash & Severity Reduction:** Targeting the 150 m approach zone before rural median cuts and blind curves directly addresses over-speeding (~70% crash factor) and excessive impact velocity at rural blackspots.
- **Cost Advantage (~150x Cheaper than Gantries):** At ~₹9,050/node BOM (vs ₹15–25 Lakh conventional gantries), a District Road Safety Committee can instrument **50 high-risk village crossings for under ₹5 Lakh** in pilot hardware cost.
- **Engineering Feedback Loop:** Even non-prosecuted events build an empirical speed-vs-weather risk log to justify physical traffic calming (rumble strips, raised crossings, solar lighting) to NHAI / State PWD.

## 6. Evidence, PoC Results & Honest Limitations

A complete, locally runnable software PoC (`app.py`, `gramveg/`, `tests/test_gramveg.py`) demonstrates the IRC physics engine, OpenCV homography tracker, interactive corridor simulator, and reproducible 30-trial benchmark (`python -m gramveg.benchmark`):

- **Observed Benchmark Results (30 calibrated synthetic trials across 5 weather profiles, 32–96 km/h):**
  - **Mean Fused MAE:** **1.89 km/h** across all 5 conditions (`0.90 km/h` dry day, `0.78 km/h` night glare, `0.88 km/h` light rain, `1.03 km/h` dense fog, `5.88 km/h` heavy monsoon).
  - **Vision-Only Failure Demonstrated Honestly:** Under *Night High-Beam Glare*, camera-only MAE degrades to **15.03 km/h** (`avg_vision_quality = 0.45`) due to headlight bloom expanding the contour bounding box. Under *Dense Fog*, vision quality drops to **0.11** with **16.7% dropout**. Under *Heavy Monsoon*, rain streaks + blur push vision-only MAE to **15.97 km/h** and fool spatial contrast scoring (`0.94`), dragging fused MAE up to **5.88 km/h**—demonstrating why monsoon-hardened dual-gate dominance is essential in field firmware.
  - **False e-Challan Rate:** **0.0%** across all 30 trials thanks to the $\pm 8.0\text{ km/h}$ CI uncertainty guard.
- **Known Real-World Failure Modes (Field Deployment):**
  1. Two-abreast overtaking in a single lane can cause overlapping IR gate triggers.
  2. Mud/splash occlusion of optical sensors during Odisha cyclones requires elevated IP66 mounting and quarterly cleaning.
  3. Extended >4-day overcast monsoon stretches require low-power hazard-only LED duty cycling.

## 7. Real-World Deployment & Post-Pilot Plan

- **Who Deploys:** NHAI Regional Office (Bhubaneswar), Odisha Works Department, State Traffic Police, and District Road Safety Committees (DRSC) under MoRTH/iRAD blackspot remediation programs.
- **Deployment Footprint:** Clamp-on pole installation at 140 m upstream + solar refuge bollard at median cut; no trenching across the carriageway when using side-fire IR/radar gates.
- **Post-Pilot Operations (~₹1,800/node/year):**
  - Periodic 4G/LoRaWAN health heartbeats + battery voltage alerts to the district dashboard.
  - Quarterly lens/solar cleaning via Gram Panchayat road-safety volunteers or highway O&M concessionaires.
  - Semi-annual speed-gate calibration check against a handheld reference radar gun.

## 8. Credits & References

- Challenge brief statistics (2024 MoRTH rural deaths 70.8%, over-speeding ~70%, NH 36.6% deaths / ~31% crashes).
- Indian Roads Congress **IRC:73** & **IRC:SP:84** stopping sight distance formulations.
- Open-source stack: Python, Flask, OpenCV (`opencv-python`), NumPy.
