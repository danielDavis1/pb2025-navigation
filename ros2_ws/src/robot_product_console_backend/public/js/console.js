const state = {
  config: null,
  status: null,
  currentTask: null,
  history: [],
  alerts: [],
  rosLogs: [],
  operations: [],
  health: null,
  settings: null,
  vizantiLoaded: false,
};

function $(id) {
  return document.getElementById(id);
}

function formatNumber(value, digits = 2) {
  if (value === null || value === undefined || Number.isNaN(Number(value))) {
    return "--";
  }
  return Number(value).toFixed(digits);
}

function formatTime(value) {
  if (!value) return "--";
  const date = new Date(value);
  return Number.isNaN(date.getTime()) ? value : date.toLocaleString();
}

function showToast(message) {
  const toast = $("toast");
  toast.textContent = message;
  toast.classList.add("show");
  window.clearTimeout(showToast.timer);
  showToast.timer = window.setTimeout(() => toast.classList.remove("show"), 2200);
}

async function getJson(url, options) {
  const response = await fetch(url, {
    headers: { "Content-Type": "application/json" },
    ...options,
  });
  if (!response.ok) {
    throw new Error(`${response.status} ${response.statusText}`);
  }
  return response.json();
}

function activateSection(sectionName) {
  document.querySelectorAll(".nav-link").forEach((button) => {
    button.classList.toggle("active", button.dataset.section === sectionName);
  });
  document.querySelectorAll(".section").forEach((section) => {
    section.classList.toggle("active", section.id === `section-${sectionName}`);
  });
}

function renderServiceHealth(services = {}) {
  const grid = $("service-health-grid");
  const list = $("status-service-list");
  const items = Object.entries(services);
  if (!items.length) {
    grid.innerHTML = '<div class="empty-state">暂无状态</div>';
    list.innerHTML = '<div class="empty-state">暂无状态</div>';
    return;
  }

  grid.innerHTML = items
    .map(
      ([name, value]) =>
        `<div class="health-item"><span>${name}</span><strong class="${value}">${value}</strong></div>`
    )
    .join("");

  list.innerHTML = items
    .map(
      ([name, value]) =>
        `<div class="service-row"><span>${name}</span><strong class="${value}">${value}</strong></div>`
    )
    .join("");
}

function renderLogList(elementId, items, emptyText, fields = {}) {
  const container = $(elementId);
  if (!items || !items.length) {
    container.className = "log-list empty-state";
    container.textContent = emptyText;
    return;
  }

  container.className = "log-list";
  container.innerHTML = items
    .map((item) => {
      const level = item.level || item.severity || "info";
      const title = item.message || fields.message || "--";
      const meta = [item.code, item.node, formatTime(item.time)].filter(Boolean).join(" · ");
      return `
        <div class="log-item ${level}">
          <div>
            <strong>${title}</strong>
            <span class="muted">${meta}</span>
          </div>
          <span>${level}</span>
        </div>
      `;
    })
    .join("");
}

function renderTaskCurrent(task) {
  const taskName = task?.name || "--";
  const taskStatus = task?.status || "暂无任务";

  $("metric-task").textContent = taskName;
  $("metric-task-status").textContent = taskStatus;
  $("map-task-name").textContent = taskName;
  $("map-task-status").textContent = taskStatus;

  const panel = $("task-current-panel");
  if (!task) {
    panel.className = "task-state-panel empty-state";
    panel.textContent = "暂无活动任务";
    return;
  }

  panel.className = "task-state-panel";
  panel.innerHTML = `
    <div class="task-current-item"><span class="muted">任务 ID</span><strong>${task.id}</strong></div>
    <div class="task-current-item"><span class="muted">任务名称</span><strong>${task.name}</strong></div>
    <div class="task-current-item"><span class="muted">任务类型</span><strong>${task.type}</strong></div>
    <div class="task-current-item"><span class="muted">任务状态</span><strong>${task.status}</strong></div>
    <div class="task-current-item"><span class="muted">创建时间</span><strong>${formatTime(task.created_at)}</strong></div>
    <div class="task-current-item"><span class="muted">更新时间</span><strong>${formatTime(task.updated_at)}</strong></div>
  `;
}

function renderTaskHistory(history = []) {
  const container = $("task-history-table");
  if (!history.length) {
    container.className = "table-wrap empty-state";
    container.textContent = "暂无历史任务";
    return;
  }

  container.className = "table-wrap";
  container.innerHTML = `
    <table>
      <thead>
        <tr>
          <th>ID</th>
          <th>任务</th>
          <th>类型</th>
          <th>状态</th>
          <th>更新时间</th>
        </tr>
      </thead>
      <tbody>
        ${history
          .map(
            (task) => `
          <tr>
            <td>${task.id || "--"}</td>
            <td>${task.name || "--"}</td>
            <td>${task.type || "--"}</td>
            <td>${task.status || "--"}</td>
            <td>${formatTime(task.updated_at || task.archived_at)}</td>
          </tr>
        `
          )
          .join("")}
      </tbody>
    </table>
  `;
}

function renderSettings(settings) {
  if (!settings) return;
  const form = $("settings-form");
  form.robot_id.value = settings.robot_id ?? "";
  form.map_name.value = settings.map_name ?? "";
  form.default_speed.value = settings.default_speed ?? 0.6;
  form.auto_detour_enabled.checked = Boolean(settings.auto_detour_enabled);
  form.allow_remote_task_dispatch.checked = Boolean(settings.allow_remote_task_dispatch);
}

function renderStatus(status, health) {
  if (!status) return;
  $("robot-title").textContent = status.robot_id || "--";
  $("metric-online").textContent = status.online ? "在线" : "离线";
  $("metric-mode").textContent = status.mode || "--";
  $("metric-map").textContent = status.map_name || "--";
  $("mode-text").textContent = status.mode || "--";
  $("map-text").textContent = `地图 ${status.map_name || "--"}`;
  $("online-pill").textContent = status.online ? "在线" : "离线";
  $("online-pill").classList.toggle("online", Boolean(status.online));

  $("pose-x").textContent = formatNumber(status.pose?.x, 3);
  $("pose-y").textContent = formatNumber(status.pose?.y, 3);
  $("pose-yaw").textContent = formatNumber(status.pose?.yaw, 3);
  $("speed-value").textContent = formatNumber(status.velocity?.speed, 3);
  $("detour-flag").textContent = status.detour_active ? "active" : "idle";
  $("loop-status").textContent = status.loop_status || "--";
  $("traj-preview-points").textContent = status.traj_preview_points ?? "--";
  $("local-plan-points").textContent = status.local_plan_points ?? "--";

  $("status-robot-id").textContent = status.robot_id || "--";
  $("status-mode").textContent = status.mode || "--";
  $("status-pose-source").textContent = status.pose?.source || "--";
  $("status-pose-frame").textContent = status.pose?.frame || "--";
  $("status-linear-x").textContent = formatNumber(status.velocity?.linear_x, 3);
  $("status-angular-z").textContent = formatNumber(status.velocity?.angular_z, 3);

  const gps = status.gps || {};
  const gpsQuality = gps.quality;
  const gpsRtk = gps.rtk_available;
  const gpsStatusText = gps.status_text || "--";
  $("metric-gps-quality").textContent = gpsQuality === null || gpsQuality === undefined ? "--" : `${formatNumber(gpsQuality, 1)}`;
  $("metric-gps-status").textContent = gpsRtk ? "RTK 可用" : gpsStatusText;
  $("gps-quality-inline").textContent = gpsQuality === null || gpsQuality === undefined ? "--" : `${formatNumber(gpsQuality, 1)}`;
  $("gps-rtk-inline").textContent = gpsRtk ? "online" : "offline";
  $("gps-quality-text").textContent = gpsQuality === null || gpsQuality === undefined ? "--" : `${formatNumber(gpsQuality, 1)}`;
  $("gps-rtk-text").textContent = gpsRtk ? "online" : "poor";
  $("gps-status-text").textContent = gpsStatusText;

  if (health) {
    $("health-updated").textContent = formatTime(health.updated_at);
    $("cpu-load").textContent = `${formatNumber(health.cpu_load_1m)} / ${formatNumber(health.cpu_load_5m)}`;
    $("memory-usage").textContent = `${formatNumber(health.memory_used_percent, 1)}%`;
    $("network-host").textContent = health.network_host || "--";
    renderServiceHealth(health.services || {});
  }
}

function bindNav() {
  document.querySelectorAll(".nav-link").forEach((button) => {
    button.addEventListener("click", () => activateSection(button.dataset.section));
  });
}

async function postAction(url, body, successMessage) {
  const result = await getJson(url, {
    method: "POST",
    body: JSON.stringify(body || {}),
  });
  showToast(result.message || successMessage || "操作已完成");
  await refreshAll();
  return result;
}

function bindActions() {
  $("load-map-frame").addEventListener("click", () => {
    loadVizantiFrame();
    showToast("已加载地图嵌入");
  });

  $("reload-map-frame").addEventListener("click", () => {
    if (!state.vizantiLoaded) {
      loadVizantiFrame();
      showToast("已加载地图嵌入");
      return;
    }
    const iframe = $("vizanti-frame");
    iframe.src = iframe.src;
  });

  $("nav-goal-form").addEventListener("submit", async (event) => {
    event.preventDefault();
    const form = new FormData(event.currentTarget);
    await postAction("/api/nav/goal", {
      x: Number(form.get("x")),
      y: Number(form.get("y")),
      yaw: Number(form.get("yaw")),
    });
  });

  $("btn-traj-next").addEventListener("click", () => postAction("/api/task/trajectory/next"));
  $("btn-traj-start").addEventListener("click", () => postAction("/api/task/trajectory/start"));
  $("btn-pause").addEventListener("click", () => postAction("/api/task/pause"));
  $("btn-resume").addEventListener("click", () => postAction("/api/task/resume"));
  $("btn-stop").addEventListener("click", async () => {
    if (window.confirm("确认停止当前任务？")) {
      await postAction("/api/task/stop");
    }
  });
  $("btn-clear").addEventListener("click", async () => {
    if (window.confirm("确认清除当前轨迹 / 选中任务？")) {
      await postAction("/api/task/clear");
    }
  });
  $("btn-estop").addEventListener("click", async () => {
    if (window.confirm("确认触发急停？这会发送停止指令并补发零速。")) {
      await postAction("/api/emergency/stop");
    }
  });

  $("settings-form").addEventListener("submit", async (event) => {
    event.preventDefault();
    const form = event.currentTarget;
    await postAction("/api/settings", {
      robot_id: form.robot_id.value,
      map_name: form.map_name.value,
      default_speed: Number(form.default_speed.value),
      auto_detour_enabled: form.auto_detour_enabled.checked,
      allow_remote_task_dispatch: form.allow_remote_task_dispatch.checked,
    }, "设置已保存");
  });
}

function applyConfig(config) {
  state.config = config;
  const vizantiUrl = `${window.location.protocol}//${window.location.hostname}:${config.vizanti_port}${config.vizanti_path || "/"}`;
  $("advanced-debug-link").href = vizantiUrl;
  $("map-debug-link").href = vizantiUrl;
  $("camera-topic-text").textContent = config.config_summary?.camera_topic || "待确认";
}

function loadVizantiFrame() {
  if (!state.config) return;
  const vizantiUrl = `${window.location.protocol}//${window.location.hostname}:${state.config.vizanti_port}${state.config.vizanti_path || "/"}`;
  $("vizanti-frame").src = vizantiUrl;
  state.vizantiLoaded = true;
}

async function refreshAll(includeHeavy = false) {
  const tasks = [
    state.config ? Promise.resolve(state.config) : getJson("/api/config"),
    getJson("/api/robot/status"),
    getJson("/api/system/health"),
  ];

  if (includeHeavy) {
    tasks.push(
      getJson("/api/task/current"),
      getJson("/api/task/history"),
      getJson("/api/alerts"),
      getJson("/api/settings"),
    );
  }

  const results = await Promise.all(tasks);
  const [config, status, health, currentTask, history, alertsPayload, settings] = results;

  if (!state.config) {
    applyConfig(config);
  }

  state.status = status;
  state.health = health;

  if (includeHeavy) {
    state.currentTask = currentTask.current_task;
    state.history = history.history || [];
    state.alerts = alertsPayload.alerts || [];
    state.rosLogs = alertsPayload.ros_logs || [];
    state.operations = alertsPayload.operations || [];
    state.settings = settings;
  }

  renderStatus(state.status, state.health);
  if (includeHeavy) {
    renderTaskCurrent(state.currentTask);
    renderTaskHistory(state.history);
    renderSettings(state.settings);
    renderLogList("dashboard-alerts", state.alerts.slice(0, 5), "暂无告警");
    renderLogList("dashboard-operations", state.operations.slice(0, 5), "暂无操作记录");
    renderLogList("alerts-list", state.alerts, "暂无告警");
    renderLogList("ros-logs-list", state.rosLogs, "暂无警告/错误日志");
    renderLogList("operation-logs-list", state.operations, "暂无操作日志");
  }
}

async function main() {
  bindNav();
  bindActions();
  activateSection("dashboard");
  await refreshAll(true);
  window.setInterval(() => {
    refreshAll(false).catch((error) => showToast(`刷新失败: ${error.message}`));
  }, 5000);
  window.setInterval(() => {
    refreshAll(true).catch((error) => showToast(`刷新失败: ${error.message}`));
  }, 15000);
}

main().catch((error) => showToast(`初始化失败: ${error.message}`));
