# GramVeg — Rural Highway & Village-Crossing Adaptive Speed Safety Node

**Hackathon:** Road Safety Innovation Challenge & Hackathon 2027 (PanIIT Odisha Summit 2027)  
**Theme:** Safer Speeds on Rural Roads and Highways  
**Protected Road Users:** Pedestrians, two-wheeler riders, school children, cyclists, and oncoming rural commuters at highway village median openings and blind curves.

---

## 1. Problem & Why Existing Solutions Fail

In 2024, **70.8%** of road deaths in India occurred in rural areas, **~70%** of crashes involved over-speeding, and National Highways accounted for **36.6%** of fatalities across ~31% of accidents. Along rural stretches of corridors such as NH-16 and NH-55 in Odisha, crashes concentrate at **uncontrolled village median openings, school crossings, and blind curves**:

- **Static speed-limit signs ("40 km/h") fail:** Drivers ignore fixed boards, and static limits ignore wet monsoon asphalt or night glare where safe stopping distance more than doubles.
- **Conventional radar/ANPR gantries don't scale:** Highway enforcement gantries cost ₹15–25 Lakh per site and require grid power and fiber backhaul.
- **Camera-only AI fails in hard Indian conditions:** Oncoming high-beam glare, winter fog, and monsoon rain blur or saturate low-cost cameras, causing speed errors or false e-Challans.

---

## 2. The GramVeg Solution

**GramVeg** is a solar-powered, local-first roadside safety node (~₹9,050 BOM per site) combining:

1. **Dual-Gate + Monocular Homography Sensor Fusion (`gramveg/physics_engine.py`, `gramveg/vision_speed.py`)**
   - Two low-cost roadside IR/piezo gates spaced $5.0\text{ m}$ apart measure all-weather baseline speed ($v = \Delta x / \Delta t$).
   - A companion camera runs OpenCV MOG2 background subtraction + 4-point perspective homography (`HomographySpeedTracker`) while scoring runtime glare, contrast, and high-frequency rain noise (`assess_frame_quality`).
   - Inverse-variance fusion automatically shifts trust to the roadside dual-gate whenever night glare, fog, or rain degrades camera quality.
2. **IRC:73 Physics-Based Dynamic Safe Speed & Stopping Sight Distance (SSD)**
   - Computes real-time vehicle stopping distance $d_{\text{stop}} = v t_r + \frac{v^2}{2 g (f_{\text{eff}} + G)}$ adjusted for **weather friction** ($\mu = 0.38$ dry down to $0.20$ heavy monsoon), **driver reaction time**, **downhill grade**, **vehicle class** (two-wheeler vs car vs heavy truck), and **crossing occupancy**.
   - Inverts SSD to display a **Dynamic Safe Speed** rather than a blind static limit.
3. **Zero-App Roadside Deterrence + Crossing Refuge Beacon**
   - **150 m upstream Solar LED Matrix** flashes actual speed, stopping distance, or `"SLOW! CROSSING OCCUPIED"` / `"ONCOMING BLIND CURVE"`.
   - **Crossing-side Refuge Strobe & Audio Chime** warns pedestrians and two-wheelers at the median opening before an over-speeding vehicle arrives.
4. **Honest Legal Uncertainty Guard & Tamper-Evident Audit Log**
   - Generates SHA-256 hashed violation packets for NHAI / State Police review **only** when the 95% confidence interval is within $\pm 8.0\text{ km/h}$ and speed exceeds the nominal limit + $5\text{ km/h}$ buffer. When adverse weather widens uncertainty, it suppresses automated e-Challan eligibility and logs for engineering audit only.

---

## 3. Repository Structure

```text
gramveg-road-safety/
├── app.py                      # Flask API & web dashboard server
├── requirements.txt            # Python dependencies (Flask, numpy, opencv-python)
├── gramveg/
│   ├── __init__.py
│   ├── physics_engine.py       # IRC SSD physics, dynamic safe speed, Bayesian fusion, SHA-256 guard
│   ├── vision_speed.py         # OpenCV homography tracker + calibrated synthetic road/weather renderer
│   └── benchmark.py            # Reproducible 30-trial multi-weather evaluation & failure audit
├── static/
│   ├── styles.css              # Command & field simulator UI styles
│   └── app.js                  # Interactive highway canvas, LED matrix, live OpenCV probe & tabs
├── templates/
│   └── index.html              # Full-stack web dashboard
├── tests/
│   └── test_gramveg.py         # Unit + Flask integration tests
└── docs/
    └── IDEA_SUBMISSION.md      # Complete hackathon Idea Submission document
```

---

## 4. Quick Start (Run Locally)

### Prerequisites
- Python 3.10+ (tested on Python 3.14.2)

### Setup & Run Dashboard
```bash
pip install -r requirements.txt
python app.py
```
Open `http://127.0.0.1:5050` in your browser.

### Run Automated Tests
```bash
python -m unittest discover -s tests -v
```

### Run Reproducible Multi-Weather Benchmark
```bash
python -m gramveg.benchmark
```

---

## 5. Honest Accuracy & Failure Modes (Observed Benchmark Output)

Running `python -m gramveg.benchmark` across 30 calibrated synthetic trials (6 approach speeds from `32` to `96 km/h` across 5 weather conditions):

| Condition | Fused MAE (km/h) | Vision-Only MAE (km/h) | Vision Dropout % | Avg Vision Quality | Hazard Recall % | False e-Challan % | Primary Failure Mode |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| Dry Daylight | 0.90 | 1.30 | 16.7% | 1.00 | 100.0% | 0.0% | Two-abreast overtaking can confuse single-lane IR dual-gate timing. |
| Night (High-Beam Glare) | 0.78 | 15.03 | 0.0% | 0.45 | 100.0% | 0.0% | Oncoming high-beam bloom saturates camera ROI; vision overestimates bounding box. |
| Light Rain (Wet Asphalt) | 0.88 | 1.68 | 16.7% | 1.00 | 100.0% | 0.0% | Wet asphalt reflections add ±4 km/h vision jitter; dual-gate remains stable. |
| Heavy Monsoon (Standing Water) | 5.88 | 15.97 | 0.0% | 0.94 | 100.0% | 0.0% | Rain streaks + Gaussian lens blur fool spatial contrast quality and corrupt vision; standing water adds dual-gate noise. |
| Dense Winter Fog | 1.03 | 1.30 | 16.7% | 0.11 | 100.0% | 0.0% | Contrast collapses; monocular camera loses vehicle silhouette while dual-gate sustains tracking. |

**Overall observed fused MAE:** **1.89 km/h** across all 30 trials (**5.88 km/h** worst-case in heavy monsoon).  
**Known hardware/field limits not simulated here:**
- Mud splatter on IR emitter lenses or >10 cm flooded road edge requires quarterly maintenance and elevated mounting (1.1 m pole height).
- >4 consecutive overcast monsoon days can deplete a 12 Ah LiFePO4 battery unless LED matrix duty cycle drops to hazard-only mode.
- Real-world Indian traffic includes mixed-width two-wheelers overtaking trucks simultaneously; multi-lane deployments require overhead radar or split-lane piezo strips.

---

## 6. Credits & Sources

- **Road Safety Statistics:** Road Safety Innovation Challenge & Hackathon 2027 problem brief (2024 rural fatalities 70.8%, over-speeding ~70%, National Highways 36.6% deaths / ~31% crashes).
- **Stopping Sight Distance Equations:** Indian Roads Congress **IRC:73** (*Geometric Design Standards for Rural (Non-Urban) Highways*) and **IRC:SP:84** (*Manual of Specifications and Standards for Four-Laning of Highways*).
- **Open-Source Libraries:** OpenCV (`opencv-python`), NumPy, Flask, and Python `hashlib`.
