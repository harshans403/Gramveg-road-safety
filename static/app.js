const els = {
  scenario: document.getElementById("scenario"),
  weather: document.getElementById("weather"),
  vehicleClass: document.getElementById("vehicle-class"),
  speedSlider: document.getElementById("speed-slider"),
  speedVal: document.getElementById("speed-val"),
  crossing: document.getElementById("crossing-occupied"),
  oncoming: document.getElementById("oncoming-heavy"),
  dgFault: document.getElementById("dual-gate-fault"),
  runBtn: document.getElementById("run-probe-btn"),
  warningsBox: document.getElementById("warnings-box"),
  alertChip: document.getElementById("alert-chip"),
  ledScreen: document.getElementById("led-screen"),
  ledLine1: document.getElementById("led-line1"),
  ledLine2: document.getElementById("led-line2"),
  beaconDot: document.getElementById("beacon-dot"),
  beaconState: document.getElementById("beacon-state"),
  mFused: document.getElementById("m-fused"),
  mCi: document.getElementById("m-ci"),
  mSafe: document.getElementById("m-safe"),
  mAvail: document.getElementById("m-avail"),
  mSsd: document.getElementById("m-ssd"),
  mMargin: document.getElementById("m-margin"),
  mWeights: document.getElementById("m-weights"),
  mEnforce: document.getElementById("m-enforce"),
  cvFrame: document.getElementById("cv-frame"),
  cvTelemetry: document.getElementById("cv-telemetry"),
  canvas: document.getElementById("corridor-canvas"),
  benchTbody: document.getElementById("bench-tbody"),
  benchSummary: document.getElementById("bench-summary"),
  eventsTbody: document.getElementById("events-tbody"),
  bomTbody: document.getElementById("bom-tbody"),
  bomPill: document.getElementById("bom-pill"),
};

let lastAssessment = null;
let animOffset = 0;

const PRESETS = {
  safe_day: { scenario: "village_crossing", weather: "dry_day", vehicleClass: "car_suv", speed: 42, crossing: false, oncoming: false, dgFault: false },
  monsoon_truck: { scenario: "village_crossing", weather: "heavy_monsoon", vehicleClass: "bus_truck", speed: 76, crossing: true, oncoming: false, dgFault: false },
  night_glare: { scenario: "village_crossing", weather: "night_glare", vehicleClass: "car_suv", speed: 85, crossing: true, oncoming: false, dgFault: false },
  blind_curve: { scenario: "blind_curve", weather: "dense_fog", vehicleClass: "bus_truck", speed: 68, crossing: false, oncoming: true, dgFault: false },
};

function drawCorridor() {
  const ctx = els.canvas.getContext("2d");
  const w = els.canvas.width;
  const h = els.canvas.height;
  ctx.clearRect(0, 0, w, h);

  const weather = els.weather.value;
  ctx.fillStyle = weather === "night_glare" ? "#080c12" : "#122117";
  ctx.fillRect(0, 0, w, h);

  // Road deck (150m corridor mapped horizontally: x=40 is -150m, x=660 is crossing 0m)
  ctx.fillStyle = weather === "heavy_monsoon" ? "#1e293b" : "#2b3440";
  ctx.fillRect(20, 65, w - 40, 110);

  // Center dashed line
  ctx.strokeStyle = "#cbd5e1";
  ctx.setLineDash([16, 14]);
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(20, 120);
  ctx.lineTo(w - 20, 120);
  ctx.stroke();
  ctx.setLineDash([]);

  // Dual-gate marker at x=120 (140m upstream)
  ctx.strokeStyle = "#38bdf8";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(115, 62); ctx.lineTo(115, 178);
  ctx.moveTo(132, 62); ctx.lineTo(132, 178);
  ctx.stroke();
  ctx.fillStyle = "#7dd3fc";
  ctx.font = "11px sans-serif";
  ctx.fillText("Dual-Gate + Cam", 78, 52);

  // Village crossing / Blind-curve hazard zone at x=640
  const hazardX = 640;
  ctx.fillStyle = "rgba(250, 204, 21, 0.25)";
  for (let y = 70; y < 170; y += 18) {
    ctx.fillRect(hazardX, y, 28, 10);
  }
  ctx.fillStyle = "#fde047";
  ctx.fillText(els.scenario.value === "blind_curve" ? "Blind Curve Apex" : "Village Crossing", hazardX - 24, 52);

  // Pedestrian / 2W in crossing
  if (els.crossing.checked) {
    ctx.fillStyle = "#fb923c";
    ctx.beginPath();
    ctx.arc(hazardX + 14, 152, 8, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = "#fed7aa";
    ctx.fillText("VRU", hazardX + 4, 194);
  }

  // Oncoming heavy vehicle on blind curve
  if (els.oncoming.checked && els.scenario.value === "blind_curve") {
    ctx.fillStyle = "#f43f5e";
    ctx.fillRect(hazardX + 35, 80, 44, 24);
    ctx.fillStyle = "#fda4af";
    ctx.fillText("Oncoming", hazardX + 30, 194);
  }

  // Stopping distance bar from dual-gate (x=125 represents 140m -> hazardX=640 => ~3.67 px/m)
  const pxPerMeter = (hazardX - 125) / 140.0;
  const ssd = lastAssessment ? lastAssessment.stopping_distance_m : 55;
  const ssdPx = Math.min(w - 150, ssd * pxPerMeter);
  const unsafe = lastAssessment && lastAssessment.safety_margin_m < 10;

  ctx.fillStyle = unsafe ? "rgba(239, 68, 68, 0.35)" : "rgba(34, 197, 94, 0.32)";
  ctx.fillRect(125, 132, ssdPx, 28);
  ctx.strokeStyle = unsafe ? "#ef4444" : "#22c55e";
  ctx.strokeRect(125, 132, ssdPx, 28);
  ctx.fillStyle = "#f8fafc";
  ctx.fillText(`SSD = ${ssd.toFixed(1)} m`, 132, 150);

  // Animated vehicle icon
  const speed = Number(els.speedSlider.value);
  animOffset = (animOffset + speed * 0.045) % (hazardX - 140);
  const vx = 70 + animOffset;
  ctx.fillStyle = unsafe ? "#ef4444" : "#38bdf8";
  const vw = els.vehicleClass.value === "bus_truck" ? 48 : els.vehicleClass.value === "two_wheeler" ? 22 : 34;
  ctx.fillRect(vx, 135, vw, 20);
  ctx.fillStyle = "#fff";
  ctx.fillText(`${speed} km/h`, vx, 129);

  if (weather === "dense_fog") {
    ctx.fillStyle = "rgba(203, 213, 225, 0.28)";
    ctx.fillRect(0, 0, w, h);
  }
}

function renderAssessment(a) {
  lastAssessment = a;
  els.alertChip.textContent = a.alert_level;
  els.alertChip.className = `status-chip ${a.alert_level}`;

  els.ledLine1.textContent = a.led_sign_line1;
  els.ledLine2.textContent = a.led_sign_line2;
  els.ledScreen.className = "led-screen " + (
    a.alert_level === "CLEAR" ? "ok" : (a.alert_level === "ADVISORY" ? "" : "danger")
  );

  els.beaconDot.className = "beacon-dot" + (a.crossing_beacon_active ? " active" : "");
  els.beaconState.textContent = a.crossing_beacon_active
    ? (a.crossing_audio_chime ? "STROBE + AUDIO CHIME ACTIVE" : "STROBE ACTIVE")
    : "Standby";

  els.mFused.textContent = `${a.fused_speed_kmh} km/h`;
  els.mCi.textContent = `95% CI: ±${a.speed_uncertainty_kmh} km/h`;
  els.mSafe.textContent = `${a.dynamic_safe_speed_kmh} km/h`;
  els.mAvail.textContent = `Eff. Sight: ${a.available_distance_m} m`;
  els.mSsd.textContent = `${a.stopping_distance_m} m`;
  els.mMargin.textContent = `Margin: ${a.safety_margin_m} m (${a.time_to_hazard_s}s)`;
  els.mWeights.textContent = `DG ${(a.dual_gate_weight * 100).toFixed(0)}% / CV ${(a.vision_weight * 100).toFixed(0)}%`;
  els.mEnforce.textContent = a.enforcement_eligible ? "e-Challan Eligible" : "Audit / Advisory Only";

  if (a.failure_warnings && a.failure_warnings.length > 0) {
    els.warningsBox.className = "warning-box warn";
    els.warningsBox.innerHTML = `<strong>Diagnostics / Failure Guard:</strong><br>${a.failure_warnings.join("<br>")}`;
  } else {
    els.warningsBox.className = "warning-box";
    els.warningsBox.innerHTML = "<strong>Diagnostics:</strong> All modalities nominal.";
  }
}

async function runQuickAssess() {
  const res = await fetch("/api/assess", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({
      scenario: els.scenario.value,
      weather: els.weather.value,
      vehicle_class: els.vehicleClass.value,
      dual_gate_speed_kmh: els.dgFault.checked ? null : Number(els.speedSlider.value),
      vision_speed_kmh: Number(els.speedSlider.value),
      crossing_occupied: els.crossing.checked,
      oncoming_heavy_vehicle: els.oncoming.checked,
    }),
  });
  const data = await res.json();
  renderAssessment(data);
  loadEvents();
}

async function runVisionProbe() {
  els.runBtn.disabled = true;
  els.runBtn.textContent = "Running OpenCV + Physics Probe...";
  try {
    const res = await fetch("/api/vision-probe", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        scenario: els.scenario.value,
        weather: els.weather.value,
        vehicle_class: els.vehicleClass.value,
        true_speed_kmh: Number(els.speedSlider.value),
        crossing_occupied: els.crossing.checked,
        oncoming_heavy_vehicle: els.oncoming.checked,
        dual_gate_fault: els.dgFault.checked,
      }),
    });
    const data = await res.json();
    renderAssessment(data.assessment);

    const v = data.vision;
    if (v.annotated_jpeg_b64) {
      els.cvFrame.src = `data:image/jpeg;base64,${v.annotated_jpeg_b64}`;
    }
    els.cvTelemetry.innerHTML = `
      <li><strong>Ground-Truth Sim Speed:</strong> ${data.true_speed_kmh} km/h</li>
      <li><strong>OpenCV Homography Estimate:</strong> ${v.estimated_speed_kmh !== null ? v.estimated_speed_kmh + " km/h" : "DROPPED (" + v.failure_reason + ")"}</li>
      <li><strong>Vision Quality Score:</strong> ${v.vision_quality} (Contrast: ${v.contrast_score}, Glare: ${(v.glare_fraction * 100).toFixed(1)}%)</li>
      <li><strong>Tracked Frames:</strong> ${v.tracked_frames} / ${v.total_frames}</li>
      <li><strong>Enforcement Guard:</strong> ${data.assessment.enforcement_eligible ? "Hash: " + data.assessment.evidence_hash.slice(0, 18) + "..." : (data.assessment.enforcement_skip_reason || "Not violated")}</li>
    `;
    loadEvents();
  } finally {
    els.runBtn.disabled = false;
    els.runBtn.textContent = "Run Live OpenCV + Physics Probe";
  }
}

async function loadBenchmark(refresh = false) {
  els.benchSummary.textContent = "Running multi-condition OpenCV + Dual-Gate benchmark...";
  const res = await fetch(`/api/benchmark${refresh ? "?refresh=1" : ""}`);
  const data = await res.json();
  els.benchSummary.textContent = `${data.honest_summary} (${data.total_trials} calibrated trials)`;
  els.benchTbody.innerHTML = data.conditions.map(r => `
    <tr>
      <td><strong>${r.label}</strong></td>
      <td>${r.fused_mae_kmh}</td>
      <td>${r.vision_mae_kmh < 0 ? "FAILED" : r.vision_mae_kmh}</td>
      <td>${r.vision_dropout_pct}%</td>
      <td>${r.avg_vision_quality}</td>
      <td>${r.hazard_recall_pct}%</td>
      <td>${r.false_enforcement_pct}%</td>
      <td>${r.primary_failure_mode}</td>
    </tr>
  `).join("");
}

async function loadEvents() {
  const res = await fetch("/api/events");
  const data = await res.json();
  els.eventsTbody.innerHTML = (data.events || []).map(e => `
    <tr>
      <td><strong>${e.alert_level}</strong></td>
      <td>${e.scenario} / ${e.weather}</td>
      <td>${e.fused_speed_kmh} ± ${e.speed_uncertainty_kmh} km/h</td>
      <td>${e.dynamic_safe_speed_kmh} km/h</td>
      <td>${e.stopping_distance_m}m / ${e.safety_margin_m}m</td>
      <td>${e.enforcement_eligible ? "YES" : "NO"}</td>
      <td style="font-family:monospace;font-size:0.74rem">${e.evidence_hash ? e.evidence_hash.slice(0, 24) + "..." : (e.enforcement_skip_reason || "Advisory")}</td>
    </tr>
  `).join("");
}

async function loadConfig() {
  const res = await fetch("/api/config");
  const data = await res.json();
  els.bomPill.textContent = `Est. BOM: ₹${data.total_bom_inr.toLocaleString("en-IN")} / site`;
  els.bomTbody.innerHTML = data.bom.map(b => `
    <tr><td>${b.component}</td><td>₹${b.unit_cost_inr.toLocaleString("en-IN")}</td><td>${b.purpose}</td></tr>
  `).join("") + `<tr><th>Total Node BOM</th><th>₹${data.total_bom_inr.toLocaleString("en-IN")}</th><th>Ready for NHAI / Odisha DRSC pilot</th></tr>`;
}

// Event bindings
els.speedSlider.addEventListener("input", () => {
  els.speedVal.textContent = els.speedSlider.value;
});
[els.scenario, els.weather, els.vehicleClass, els.speedSlider, els.crossing, els.oncoming, els.dgFault].forEach(el => {
  el.addEventListener("change", runQuickAssess);
});
els.runBtn.addEventListener("click", runVisionProbe);
document.getElementById("refresh-bench-btn").addEventListener("click", () => loadBenchmark(true));

document.querySelectorAll("[data-preset]").forEach(btn => {
  btn.addEventListener("click", () => {
    const p = PRESETS[btn.dataset.preset];
    els.scenario.value = p.scenario;
    els.weather.value = p.weather;
    els.vehicleClass.value = p.vehicleClass;
    els.speedSlider.value = p.speed;
    els.speedVal.textContent = p.speed;
    els.crossing.checked = p.crossing;
    els.oncoming.checked = p.oncoming;
    els.dgFault.checked = p.dgFault;
    runVisionProbe();
  });
});

document.querySelectorAll(".tab").forEach(tab => {
  tab.addEventListener("click", () => {
    document.querySelectorAll(".tab").forEach(t => t.classList.remove("active"));
    document.querySelectorAll(".tab-pane").forEach(p => p.classList.remove("active"));
    tab.classList.add("active");
    document.getElementById(`tab-${tab.dataset.tab}`).classList.add("active");
  });
});

setInterval(drawCorridor, 45);
loadConfig();
runVisionProbe();
loadBenchmark(false);
