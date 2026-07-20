"use strict";

const PARAMS = {
  speed_kp: { label: "速度环 Kp", unit: "", step: 0.1, value: 8, group: "speed" },
  speed_ki: { label: "速度环 Ki", unit: "", step: 0.01, value: 0.1, group: "speed" },
  speed_kd: { label: "速度环 Kd", unit: "", step: 0.01, value: 0, group: "speed" },
  line_kp: { label: "巡线 Kp", unit: "pulse/bias", step: 0.1, value: 11, group: "line" },
  line_kd: { label: "巡线 Kd", unit: "pulse/dBias", step: 0.1, value: 6, group: "line" },
  straight_speed: { label: "直线速度", unit: "cm/s", step: 0.5, value: 30, group: "line" },
  corner_speed_min: { label: "最低过弯速度", unit: "cm/s", step: 0.5, value: 18, group: "line" },
  turn_limit: { label: "巡线转向限幅", unit: "pulse", step: 0.5, value: 14, group: "line" },
  bias_reduction: { label: "偏差降速", unit: "cm/s", step: 0.5, value: 8, group: "line" },
  hit_reduction: { label: "宽线降速", unit: "cm/s/hit", step: 0.25, value: 2, group: "line" },
  corner_speed: { label: "角点速度", unit: "cm/s", step: 0.5, value: 16, group: "corner" },
  corner_turn: { label: "角点转向量", unit: "pulse", step: 0.5, value: 8, group: "corner" },
  corner_exit_bias: { label: "角点退出偏差", unit: "bias", step: 0.01, value: 0.3, group: "corner" },
  corner_min_hold_ms: { label: "角点最短保持", unit: "ms", step: 10, value: 250, group: "corner" },
  corner_exit_stable_ms: { label: "居中稳定时间", unit: "ms", step: 10, value: 60, group: "corner" },
  corner_max_hold_ms: { label: "角点最长保持", unit: "ms", step: 20, value: 1200, group: "corner" },
  search_speed: { label: "丢线搜索速度", unit: "cm/s", step: 0.5, value: 16, group: "recovery" },
  search_turn: { label: "丢线搜索转向", unit: "pulse", step: 0.5, value: 7, group: "recovery" },
  line_lost_stop_ms: { label: "丢线停车时间", unit: "ms", step: 50, value: 900, group: "recovery" },
  max_target_pulses: { label: "轮速目标上限", unit: "pulse/10ms", step: 0.5, value: 25, group: "recovery" },
};

const GROUPS = {
  speed: "轮速 PID",
  line: "直线与巡线",
  corner: "角点控制",
  recovery: "搜索与安全",
};

const STOP_REASONS = ["无", "完成", "超时", "丢线", "角点超时", "IMU 异常", "手动停车"];
const RUN_STATES = ["待机", "运行", "故障"];

const state = {
  status: null,
  device: {},
  draft: {},
  dirty: new Set(),
  samples: [],
  lastSampleId: 0,
  parametersBuilt: false,
  logsClearedAt: 0,
  applying: false,
};

const $ = (selector) => document.querySelector(selector);
const $$ = (selector) => [...document.querySelectorAll(selector)];

function number(value, digits = 2) {
  return Number.isFinite(value) ? value.toFixed(digits) : "--";
}

async function api(path, options = {}) {
  const response = await fetch(path, {
    ...options,
    headers: { "Content-Type": "application/json", ...(options.headers || {}) },
  });
  const payload = await response.json();
  if (!response.ok) throw new Error(payload.error || "请求失败");
  return payload;
}

let toastTimer;
function toast(message, error = false) {
  const node = $("#toast");
  node.textContent = message;
  node.className = `toast show${error ? " error" : ""}`;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { node.className = "toast"; }, 2600);
}

function setConnection(connected, endpoint, lastError) {
  $("#linkDot").className = `status-dot ${connected ? "online" : "offline"}`;
  $("#linkText").textContent = connected ? "小车已连接" : "小车离线";
  $("#endpointText").textContent = endpoint || "car-tune.local:3333";
  $("#startButton").disabled = !connected;
  $("#stopButton").disabled = !connected;
  if (!connected && lastError) $("#linkText").title = lastError;
}

function updateMetrics(sample) {
  if (!sample || !Object.keys(sample).length) return;
  $("#runState").textContent = RUN_STATES[sample.state] || `状态 ${sample.state}`;
  $("#biasValue").textContent = number(sample.bias, 3);
  $("#turnValue").textContent = number(sample.turn, 2);
  $("#yawValue").textContent = `${number(sample.yaw_progress, 1)}°`;
  $("#distanceValue").textContent = `${number(sample.distance, 1)} cm`;
  $("#lapValue").textContent = `${sample.completed_laps}/${sample.target_laps || "-"}`;
  $("#leftMeasure").textContent = number(sample.measured_l, 2);
  $("#leftTarget").textContent = `目标 ${number(sample.target_l, 2)}`;
  $("#rightMeasure").textContent = number(sample.measured_r, 2);
  $("#rightTarget").textContent = `目标 ${number(sample.target_r, 2)}`;
  $("#leftOutput").textContent = number(sample.output_l, 1);
  $("#rightOutput").textContent = number(sample.output_r, 1);
  const lineBadge = $("#lineBadge");
  lineBadge.textContent = sample.on_line ? "在线" : "丢线";
  lineBadge.className = `signal${sample.on_line ? "" : " warn"}`;
  const cornerBadge = $("#cornerBadge");
  cornerBadge.textContent = sample.corner ? "角点" : "直线";
  cornerBadge.className = `signal${sample.corner ? " corner" : ""}`;
  $("#stopReason").textContent = `停止原因 ${STOP_REASONS[sample.stop_reason] || sample.stop_reason}`;
}

function parameterBounds(name) {
  const remote = state.status?.params?.[name];
  if (remote) return remote;
  const spec = PARAMS[name];
  return { value: spec.value, min: 0, max: Math.max(spec.value * 2, 1) };
}

function buildParameters() {
  const root = $("#parameterGroups");
  root.textContent = "";
  Object.entries(GROUPS).forEach(([groupKey, title]) => {
    const section = document.createElement("section");
    section.className = "parameter-group";
    const heading = document.createElement("h3");
    heading.textContent = title;
    const list = document.createElement("div");
    list.className = "parameter-list";
    Object.entries(PARAMS).filter(([, spec]) => spec.group === groupKey).forEach(([name, spec]) => {
      const bounds = parameterBounds(name);
      const row = document.createElement("div");
      row.className = "parameter-row";
      row.dataset.name = name;
      row.innerHTML = `
        <div class="parameter-name"><strong>${spec.label}</strong><small>${spec.unit || name}</small></div>
        <input class="range-input" type="range" min="${bounds.min}" max="${bounds.max}" step="${spec.step}" value="${bounds.value}" aria-label="${spec.label}滑块">
        <input class="number-input" type="number" min="${bounds.min}" max="${bounds.max}" step="${spec.step}" value="${bounds.value}" aria-label="${spec.label}">
      `;
      list.appendChild(row);
    });
    section.append(heading, list);
    root.appendChild(section);
  });
  root.addEventListener("input", handleParameterInput);
  state.parametersBuilt = true;
}

function handleParameterInput(event) {
  const row = event.target.closest(".parameter-row");
  if (!row) return;
  const name = row.dataset.name;
  const numberInput = row.querySelector(".number-input");
  const rangeInput = row.querySelector(".range-input");
  if (event.target === rangeInput) numberInput.value = rangeInput.value;
  if (event.target === numberInput && numberInput.value !== "") rangeInput.value = numberInput.value;
  const value = Number(numberInput.value);
  const minimum = Number(numberInput.min);
  const maximum = Number(numberInput.max);
  const valid = Number.isFinite(value) && value >= minimum && value <= maximum;
  row.classList.toggle("invalid", !valid);
  if (valid) {
    state.draft[name] = value;
    const deviceValue = state.device[name];
    if (!Number.isFinite(deviceValue) || Math.abs(value - deviceValue) > 1e-6) state.dirty.add(name);
    else state.dirty.delete(name);
  }
  row.classList.toggle("dirty", state.dirty.has(name));
  updateDirtyState();
}

function syncParameters(remoteParams) {
  if (!remoteParams || !Object.keys(remoteParams).length) return;
  state.status.params = remoteParams;
  if (!state.parametersBuilt) buildParameters();
  Object.entries(remoteParams).forEach(([name, item]) => {
    if (!PARAMS[name]) return;
    state.device[name] = item.value;
    const row = document.querySelector(`.parameter-row[data-name="${name}"]`);
    if (!row) return;
    const range = row.querySelector(".range-input");
    const input = row.querySelector(".number-input");
    range.min = input.min = item.min;
    range.max = input.max = item.max;
    if (!state.dirty.has(name)) {
      state.draft[name] = item.value;
      range.value = input.value = item.value;
    }
  });
}

function updateDirtyState() {
  const count = state.dirty.size;
  $("#dirtyText").textContent = count ? `${count} 项修改尚未应用` : "没有未应用修改";
  $("#applyButton").disabled = !count || state.applying || !state.status?.connected || !!$(".parameter-row.invalid");
}

function renderLogs(logs) {
  const visible = (logs || []).filter((item) => item.at >= state.logsClearedAt);
  $("#console").textContent = visible.map((item) => {
    const timeText = new Date(item.at * 1000).toLocaleTimeString();
    return `${timeText}  ${item.kind.toUpperCase().padEnd(7)} ${item.message}`;
  }).join("\n");
  $("#console").scrollTop = $("#console").scrollHeight;
}

async function pollStatus() {
  try {
    const status = await api("/api/status");
    state.status = status;
    setConnection(status.connected, status.endpoint, status.last_error);
    $("#ackCount").textContent = status.ack_count;
    $("#rejectCount").textContent = status.reject_count;
    syncParameters(status.params);
    updateMetrics(status.telemetry);
    renderLogs(status.logs);
    updateDirtyState();
  } catch (error) {
    setConnection(false, "本地服务离线", error.message);
  }
}

async function pollSamples() {
  try {
    const payload = await api(`/api/samples?after=${state.lastSampleId}`);
    if (payload.samples.length) {
      state.lastSampleId = payload.samples[payload.samples.length - 1].id;
      state.samples.push(...payload.samples);
      if (state.samples.length > 360) state.samples.splice(0, state.samples.length - 360);
      drawCharts();
    }
  } catch (_) { /* status poll owns connection display */ }
}

function setupCanvas(canvas) {
  const ratio = window.devicePixelRatio || 1;
  const rect = canvas.getBoundingClientRect();
  const width = Math.max(320, Math.floor(rect.width));
  const height = Math.max(220, Math.floor(rect.height));
  if (canvas.width !== width * ratio || canvas.height !== height * ratio) {
    canvas.width = width * ratio;
    canvas.height = height * ratio;
  }
  const context = canvas.getContext("2d");
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  return { context, width, height };
}

function chartBase(canvas, min, max) {
  const { context: ctx, width, height } = setupCanvas(canvas);
  ctx.clearRect(0, 0, width, height);
  const pad = { left: 46, right: 14, top: 18, bottom: 26 };
  const plotWidth = width - pad.left - pad.right;
  const plotHeight = height - pad.top - pad.bottom;
  ctx.strokeStyle = "#e4e8e7";
  ctx.fillStyle = "#78827f";
  ctx.font = "10px sans-serif";
  ctx.lineWidth = 1;
  for (let i = 0; i <= 4; i += 1) {
    const y = pad.top + (plotHeight * i / 4);
    ctx.beginPath(); ctx.moveTo(pad.left, y); ctx.lineTo(width - pad.right, y); ctx.stroke();
    const value = max - ((max - min) * i / 4);
    ctx.fillText(value.toFixed(1), 5, y + 3);
  }
  return { ctx, width, height, pad, plotWidth, plotHeight, min, max };
}

function drawSeries(base, samples, getter, color, width = 2) {
  if (samples.length < 2) return;
  const { ctx, pad, plotWidth, plotHeight, min, max } = base;
  ctx.strokeStyle = color; ctx.lineWidth = width; ctx.beginPath();
  samples.forEach((sample, index) => {
    const x = pad.left + plotWidth * index / Math.max(samples.length - 1, 1);
    const raw = getter(sample);
    const y = pad.top + plotHeight * (max - Math.max(min, Math.min(max, raw))) / (max - min);
    if (index === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  });
  ctx.stroke();
}

function drawCharts() {
  const samples = state.samples.slice(-240);
  const wheelMax = Math.max(5, ...samples.flatMap((s) => [s.target_l, s.measured_l, s.target_r, s.measured_r])) * 1.12;
  const wheel = chartBase($("#wheelChart"), 0, wheelMax);
  drawSeries(wheel, samples, (s) => s.target_l, "#a7b1af", 1.5);
  drawSeries(wheel, samples, (s) => s.measured_l, "#16758c", 2);
  drawSeries(wheel, samples, (s) => s.measured_r, "#177a5b", 2);

  const turnMax = Math.max(4, ...samples.map((s) => Math.abs(s.turn))) * 1.15;
  const line = chartBase($("#lineChart"), -turnMax, turnMax);
  drawSeries(line, samples, (s) => s.turn, "#4169a8", 2);
  drawSeries(line, samples, (s) => s.bias * turnMax, "#a9630b", 2);
}

async function sendCommand(action) {
  try {
    await api("/api/command", { method: "POST", body: JSON.stringify({ action }) });
    toast(action === "stop" ? "停车命令已发送" : "启动命令已发送");
  } catch (error) { toast(error.message, true); }
}

async function applyChanges() {
  const changes = [...state.dirty].map((name) => ({ name, value: state.draft[name] }));
  if (!changes.length) return;
  state.applying = true; updateDirtyState();
  $("#applyButton").textContent = "等待 ACK";
  try {
    await api("/api/apply", { method: "POST", body: JSON.stringify({ changes }) });
    changes.forEach(({ name, value }) => { state.device[name] = value; state.dirty.delete(name); });
    toast(`${changes.length} 项参数已由 G3507 确认`);
  } catch (error) { toast(`应用失败：${error.message}`, true); }
  finally {
    state.applying = false;
    $("#applyButton").textContent = "应用修改";
    updateDirtyState();
    pollStatus();
  }
}

function exportConfig() {
  const payload = { format: "2025e-car-tune-v1", exported_at: new Date().toISOString(), params: state.draft };
  const blob = new Blob([JSON.stringify(payload, null, 2)], { type: "application/json" });
  const link = document.createElement("a");
  link.href = URL.createObjectURL(blob);
  link.download = `2025e-car-${new Date().toISOString().slice(0, 19).replaceAll(":", "-")}.json`;
  link.click();
  URL.revokeObjectURL(link.href);
}

async function importConfig(file) {
  try {
    const payload = JSON.parse(await file.text());
    if (payload.format !== "2025e-car-tune-v1" || !payload.params) throw new Error("配置文件格式不匹配");
    Object.entries(payload.params).forEach(([name, value]) => {
      const row = document.querySelector(`.parameter-row[data-name="${name}"]`);
      if (!row || !Number.isFinite(Number(value))) return;
      row.querySelector(".number-input").value = value;
      row.querySelector(".number-input").dispatchEvent(new Event("input", { bubbles: true }));
    });
    toast("配置已载入，尚未应用");
  } catch (error) { toast(error.message, true); }
}

function bindEvents() {
  $$(".tab").forEach((tab) => tab.addEventListener("click", () => {
    $$(".tab").forEach((item) => item.classList.toggle("active", item === tab));
    $$(".view").forEach((view) => view.classList.remove("active"));
    $(`#${tab.dataset.view}View`).classList.add("active");
    if (tab.dataset.view === "live") drawCharts();
  }));
  $("#startButton").addEventListener("click", () => sendCommand("start"));
  $("#stopButton").addEventListener("click", () => sendCommand("stop"));
  $("#refreshButton").addEventListener("click", async () => {
    if (state.dirty.size && !confirm("放弃尚未应用的修改？")) return;
    state.dirty.clear(); state.parametersBuilt = false; buildParameters();
    await sendCommand("refresh"); pollStatus(); updateDirtyState();
  });
  $("#applyButton").addEventListener("click", applyChanges);
  $("#exportButton").addEventListener("click", exportConfig);
  $("#importButton").addEventListener("click", () => $("#importFile").click());
  $("#importFile").addEventListener("change", (event) => {
    if (event.target.files[0]) importConfig(event.target.files[0]);
    event.target.value = "";
  });
  $("#clearLogsButton").addEventListener("click", () => {
    state.logsClearedAt = Date.now() / 1000; renderLogs([]);
  });
  window.addEventListener("resize", drawCharts);
  window.addEventListener("beforeunload", (event) => {
    if (state.dirty.size) { event.preventDefault(); event.returnValue = ""; }
  });
}

buildParameters();
bindEvents();
drawCharts();
pollStatus();
pollSamples();
setInterval(pollStatus, 700);
setInterval(pollSamples, 250);
