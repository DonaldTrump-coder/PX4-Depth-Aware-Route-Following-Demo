(() => {
  "use strict";

  const canvas = document.getElementById("map");
  const ctx = canvas.getContext("2d");
  const cloudCanvas = document.getElementById("cloud");
  const cloudCtx = cloudCanvas.getContext("2d");
  const depthCanvas = document.getElementById("depth-image"); // <-- MODIFIED
  const depthCtx = depthCanvas.getContext("2d"); // <-- MODIFIED
  const depthBufferCanvas = document.createElement("canvas"); // <-- MODIFIED
  const depthBufferCtx = depthBufferCanvas.getContext("2d"); // <-- MODIFIED
  const sourceLabel = document.getElementById("map-source");
  const status = document.getElementById("status");
  const flightStatus = document.getElementById("flight-status");
  const connection = document.getElementById("connection");
  const pad = { left: 54, right: 22, top: 22, bottom: 38 };
  let walls = [];
  let bounds = { xmin: -10, xmax: 10, ymin: -10, ymax: 10 };
  let plot = {};
  let start = null; // <-- MODIFIED
  let latestPositionAt = 0; // <-- MODIFIED
  let goal = null; // <-- MODIFIED
  let waypoints = [];
  let mode = "goal"; // <-- MODIFIED
  let mapReady = false;
  let routeLocked = false;
  let flightStarted = false;
  let flightTrack = []; // <-- MODIFIED
  let trackingFlight = false; // <-- MODIFIED
  let latestFrame = null;
  let latestFrameAt = 0;
  let latestDepthFrame = null; // <-- MODIFIED
  let latestDepthFrameAt = 0; // <-- MODIFIED
  let renderedDepthFrame = null; // <-- MODIFIED
  let currentPhase = "waiting";
  let currentFlightStatus = "idle";
  let flightDetail = "未启动。确认航线后将锁定点位；起飞后本次会话不能修改航线。";

  const fmt = value => (Math.round(value * 10) / 10).toFixed(1);
  const directChild = (element, name) =>
    [...element.children].find(child => child.localName === name);
  const directChildren = (element, name) =>
    [...element.children].filter(child => child.localName === name);

  function readPose(parent) {
    const pose = directChild(parent, "pose");
    const values = (pose?.textContent || "0 0 0 0 0 0")
      .trim().split(/\s+/).map(Number);
    return {
      x: values[0] || 0,
      y: values[1] || 0,
      yaw: values[5] || 0
    };
  }

  function composePose(parent, child) {
    const c = Math.cos(parent.yaw), s = Math.sin(parent.yaw);
    return {
      x: parent.x + child.x * c - child.y * s,
      y: parent.y + child.x * s + child.y * c,
      yaw: parent.yaw + child.yaw
    };
  }

  function parseSdf(text) {
    const xml = new DOMParser().parseFromString(text, "application/xml");
    if (xml.querySelector("parsererror")) throw new Error("SDF XML 格式无法解析");
    const world = xml.getElementsByTagName("world")[0];
    if (!world) throw new Error("SDF 中没有 world 场景");

    const shapes = [];
    for (const model of directChildren(world, "model")) {
      const modelPose = readPose(model);
      for (const link of directChildren(model, "link")) {
        const linkPose = composePose(modelPose, readPose(link));
        for (const collision of directChildren(link, "collision")) {
          const geometry = directChild(collision, "geometry");
          const box = geometry && directChild(geometry, "box");
          const size = box && directChild(box, "size");
          if (!size) continue;
          const [w, h] = size.textContent.trim().split(/\s+/).map(Number);
          if (!(w > 0 && h > 0)) continue;
          const pose = composePose(linkPose, readPose(collision));
          shapes.push({ name: model.getAttribute("name") || "obstacle", ...pose, w, h });
        }
      }
    }
    if (!shapes.length) throw new Error("场景中没有可绘制的 box 碰撞体");
    return shapes;
  }

  function calculateBounds() {
    const xs = [], ys = [];
    for (const wall of walls) {
      const c = Math.abs(Math.cos(wall.yaw)), s = Math.abs(Math.sin(wall.yaw));
      const halfW = (wall.w * c + wall.h * s) / 2;
      const halfH = (wall.w * s + wall.h * c) / 2;
      xs.push(wall.x - halfW, wall.x + halfW);
      ys.push(wall.y - halfH, wall.y + halfH);
    }
    const margin = 5;
    bounds = {
      xmin: Math.floor(Math.min(...xs) - margin),
      xmax: Math.ceil(Math.max(...xs) + margin),
      ymin: Math.floor(Math.min(...ys) - margin),
      ymax: Math.ceil(Math.max(...ys) + margin)
    };
    if (goal && (goal.x < bounds.xmin || goal.x > bounds.xmax)) { // <-- MODIFIED
      goal = null;
    }
  }

  function worldToScreen(point) {
    return {
      x: plot.x + (point.x - bounds.xmin) * plot.scale,
      y: plot.y + (bounds.ymax - point.y) * plot.scale
    };
  }

  function screenToWorld(x, y) {
    return {
      x: bounds.xmin + (x - plot.x) / plot.scale,
      y: bounds.ymax - (y - plot.y) / plot.scale
    };
  }

  function resize() {
    const rect = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    canvas.width = Math.round(rect.width * dpr);
    canvas.height = Math.round(rect.height * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const scale = Math.min(
      (rect.width - pad.left - pad.right) / (bounds.xmax - bounds.xmin),
      (rect.height - pad.top - pad.bottom) / (bounds.ymax - bounds.ymin)
    );
    const width = (bounds.xmax - bounds.xmin) * scale;
    const height = (bounds.ymax - bounds.ymin) * scale;
    plot = {
      x: pad.left + (rect.width - pad.left - pad.right - width) / 2,
      y: pad.top + (rect.height - pad.top - pad.bottom - height) / 2,
      scale, width, height
    };
    draw();
  }

  // <-- MODIFIED
  function resizeCloud() {
    const rect = cloudCanvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    cloudCanvas.width = Math.round(rect.width * dpr);
    cloudCanvas.height = Math.round(rect.height * dpr);
    cloudCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
    drawCloud();
  }

  function resizeDepth() {
    const rect = depthCanvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    depthCanvas.width = Math.round(rect.width * dpr);
    depthCanvas.height = Math.round(rect.height * dpr);
    depthCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
    drawDepthImage();
  }

  // <-- MODIFIED: colorize the complete normalized depth frame in the browser.
  function drawDepthImage() {
    const rect = depthCanvas.getBoundingClientRect();
    const width = rect.width, height = rect.height;
    const frame = latestDepthFrame;
    depthCtx.clearRect(0, 0, width, height);
    depthCtx.fillStyle = "#172126";
    depthCtx.fillRect(0, 0, width, height);

    const live = frame && Date.now() - latestDepthFrameAt < 700;
    if (live && frame.width > 0 && frame.height > 0) {
      if (frame !== renderedDepthFrame) {
        const bytes = Uint8Array.from(atob(frame.data), char => char.charCodeAt(0));
        const expected = frame.width * frame.height;
        if (bytes.length === expected) {
          depthBufferCanvas.width = frame.width;
          depthBufferCanvas.height = frame.height;
          const image = depthBufferCtx.createImageData(frame.width, frame.height);
          for (let i = 0; i < bytes.length; i++) {
            const value = bytes[i];
            const offset = i * 4;
            if (value === 0) {
              image.data[offset + 3] = 255;
              continue;
            }
            const hue = ((value - 1) / 254) * 240;
            const h = hue / 60;
            const x = 1 - Math.abs(h % 2 - 1);
            let rgb;
            if (h < 1) rgb = [1, x, 0];
            else if (h < 2) rgb = [1 - x, 1, 0];
            else if (h < 3) rgb = [0, 1, x];
            else if (h < 4) rgb = [0, 1 - x, 1];
            else rgb = [0, 0, 1];
            image.data[offset] = Math.round(rgb[0] * 255);
            image.data[offset + 1] = Math.round(rgb[1] * 255);
            image.data[offset + 2] = Math.round(rgb[2] * 255);
            image.data[offset + 3] = 255;
          }
          depthBufferCtx.putImageData(image, 0, 0);
          depthCtx.imageSmoothingEnabled = false;
          renderedDepthFrame = frame;
        }
      }
      if (renderedDepthFrame === frame) {
        depthCtx.imageSmoothingEnabled = true;
        depthCtx.drawImage(depthBufferCanvas, 0, 0, width, height);
      }
    }
    document.getElementById("depth-status").textContent = live
      ? `${frame.width} × ${frame.height} · ${frame.valid_pixels} 个有效像素 · ${frame.min_depth.toFixed(1)}–${frame.max_depth.toFixed(1)} m`
      : "深度图未连接或已超时";
    document.getElementById("depth-status").style.color = live ? "#187d69" : "#b87516";
  }

  function drawCloud() {
    const rect = cloudCanvas.getBoundingClientRect();
    const width = rect.width, height = rect.height;
    cloudCtx.clearRect(0, 0, width, height);
    cloudCtx.fillStyle = "#fbfcfb";
    cloudCtx.fillRect(0, 0, width, height);
    const plot = { left: 48, right: 20, top: 24, bottom: 42 };
    const pw = Math.max(1, width - plot.left - plot.right);
    const ph = Math.max(1, height - plot.top - plot.bottom);
    const maxForward = 5;
    const maxLateral = 2.5;
    const toScreen = (forward, lateral) => ({
      x: plot.left + forward / maxForward * pw,
      y: plot.top + (maxLateral - lateral) / (maxLateral * 2) * ph
    });
    cloudCtx.font = "11px system-ui";
    cloudCtx.textAlign = "center";
    cloudCtx.textBaseline = "top";
    for (let distance = 0; distance <= maxForward; distance++) {
      const a = toScreen(distance, 0);
      cloudCtx.strokeStyle = distance === 0 ? "#697575" : "#e4e9e7";
      cloudCtx.beginPath(); cloudCtx.moveTo(a.x, plot.top); cloudCtx.lineTo(a.x, plot.top + ph); cloudCtx.stroke();
      cloudCtx.fillStyle = "#697575";
      cloudCtx.fillText(`${distance} m`, a.x, plot.top + ph + 8);
    }
    for (const lateral of [-2, -1, 0, 1, 2]) {
      const a = toScreen(0, lateral);
      cloudCtx.strokeStyle = lateral === 0 ? "#aab5b2" : "#e4e9e7";
      cloudCtx.beginPath(); cloudCtx.moveTo(plot.left, a.y); cloudCtx.lineTo(plot.left + pw, a.y); cloudCtx.stroke();
      cloudCtx.fillStyle = "#697575";
      cloudCtx.textAlign = "right";
      cloudCtx.textBaseline = "middle";
      cloudCtx.fillText(String(lateral), plot.left - 8, a.y);
    }
    const stopDistance = latestFrame?.stop_distance || 2;
    const zoneEnd = toScreen(Math.min(stopDistance, maxForward), 0);
    const zoneStart = toScreen(0, 0);
    const zoneTop = toScreen(0, 0.8);
    const zoneBottom = toScreen(0, -0.8);
    cloudCtx.fillStyle = "rgba(200, 79, 66, 0.09)";
    cloudCtx.fillRect(zoneStart.x, zoneTop.y, zoneEnd.x - zoneStart.x, zoneBottom.y - zoneTop.y);
    cloudCtx.strokeStyle = "#c84f42";
    cloudCtx.setLineDash([5, 4]);
    cloudCtx.strokeRect(zoneStart.x, zoneTop.y, zoneEnd.x - zoneStart.x, zoneBottom.y - zoneTop.y);
    cloudCtx.setLineDash([]);
    const vehicle = toScreen(0, 0);
    cloudCtx.fillStyle = "#202a2d";
    cloudCtx.beginPath();
    cloudCtx.moveTo(vehicle.x - 7, vehicle.y - 8);
    cloudCtx.lineTo(vehicle.x + 7, vehicle.y - 8);
    cloudCtx.lineTo(vehicle.x, vehicle.y + 3);
    cloudCtx.closePath();
    cloudCtx.fill();
    if (latestFrame?.points) {
      cloudCtx.save();
      cloudCtx.beginPath(); cloudCtx.rect(plot.left, plot.top, pw, ph); cloudCtx.clip();
      for (const point of latestFrame.points) {
        const [forward, lateral, vertical] = point;
        if (forward < 0 || forward > maxForward || Math.abs(lateral) > maxLateral || vertical > 2.5) continue;
        const p = toScreen(forward, lateral);
        cloudCtx.fillStyle = forward < stopDistance ? "#c84f42" : "#1686ae";
        cloudCtx.globalAlpha = Math.max(0.45, 1 - vertical / 4);
        cloudCtx.beginPath(); cloudCtx.arc(p.x, p.y, 2.2, 0, Math.PI * 2); cloudCtx.fill();
      }
      cloudCtx.restore();
    }
    const live = latestFrame && Date.now() - latestFrameAt < 700
      && latestFrame.cloud_live;
    document.getElementById("cloud-status").textContent = live
      ? `${latestFrame.points?.length || 0} 个抽样点 · ${latestFrame.forward_sign * 1 > 0 ? "+" : "-"}${latestFrame.forward_axis} 前向`
      : "点云未连接或已超时";
    document.getElementById("cloud-status").style.color = live ? "#187d69" : "#b87516";
  }

  function draw() {
    const rect = canvas.getBoundingClientRect();
    ctx.clearRect(0, 0, rect.width, rect.height);
    ctx.fillStyle = "#fbfcfa";
    ctx.fillRect(0, 0, rect.width, rect.height);
    ctx.fillStyle = "#fff";
    ctx.fillRect(plot.x, plot.y, plot.width, plot.height);

    for (let x = Math.ceil(bounds.xmin); x <= bounds.xmax; x++) {
      const px = worldToScreen({ x, y: 0 }).x;
      ctx.strokeStyle = x === 0 ? "#aab5b2" : (x % 5 === 0 ? "#e1e7e4" : "#f0f3f1");
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(px, plot.y); ctx.lineTo(px, plot.y + plot.height); ctx.stroke();
      if (x % 5 === 0) {
        ctx.fillStyle = "#697575"; ctx.font = "11px system-ui";
        ctx.textAlign = "center"; ctx.fillText(String(x), px, plot.y + plot.height + 18);
      }
    }
    for (let y = Math.ceil(bounds.ymin); y <= bounds.ymax; y++) {
      const py = worldToScreen({ x: 0, y }).y;
      ctx.strokeStyle = y === 0 ? "#aab5b2" : (y % 5 === 0 ? "#e1e7e4" : "#f0f3f1");
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(plot.x, py); ctx.lineTo(plot.x + plot.width, py); ctx.stroke();
      if (y % 5 === 0) {
        ctx.fillStyle = "#697575"; ctx.font = "11px system-ui";
        ctx.textAlign = "right"; ctx.fillText(String(y), plot.x - 9, py + 4);
      }
    }

    ctx.save();
    ctx.beginPath(); ctx.rect(plot.x, plot.y, plot.width, plot.height); ctx.clip();
    for (const wall of walls) drawWall(wall);
    const points = start && goal ? [start, ...waypoints, goal] : []; // <-- MODIFIED
    if (mapReady && points.length > 1) {
      ctx.beginPath();
      points.forEach((point, index) => {
        const screen = worldToScreen(point);
        if (index === 0) ctx.moveTo(screen.x, screen.y);
        else ctx.lineTo(screen.x, screen.y);
      });
      ctx.strokeStyle = "#187d69";
      ctx.lineWidth = 3;
      ctx.lineJoin = "round";
      ctx.setLineDash([8, 5]);
      ctx.stroke();
      ctx.setLineDash([]);
    }
    drawFlightTrack(); // <-- MODIFIED
    waypoints.forEach((point, index) => drawPoint(point, "#d18a28", String(index + 1)));
    if (mapReady && start) drawPoint(start, "#187d69", "S"); // <-- MODIFIED
    if (mapReady && goal) drawPoint(goal, "#c84f42", "G"); // <-- MODIFIED
    ctx.restore();
    updateInfo();
  }

  function drawFlightTrack() { // <-- MODIFIED
    if (!flightTrack.length) return;
    ctx.save();
    ctx.beginPath();
    flightTrack.forEach((point, index) => {
      const screen = worldToScreen(point);
      if (index === 0) ctx.moveTo(screen.x, screen.y);
      else ctx.lineTo(screen.x, screen.y);
    });
    ctx.strokeStyle = "#2878b8";
    ctx.lineWidth = 3;
    ctx.lineJoin = "round";
    ctx.setLineDash([]);
    ctx.stroke();
    const current = worldToScreen(flightTrack[flightTrack.length - 1]);
    ctx.beginPath();
    ctx.arc(current.x, current.y, 4, 0, Math.PI * 2);
    ctx.fillStyle = "#2878b8";
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.restore();
  }

  function drawWall(wall) {
    const center = worldToScreen(wall);
    ctx.save();
    ctx.translate(center.x, center.y);
    ctx.rotate(-wall.yaw);
    ctx.fillStyle = "#586365";
    ctx.fillRect(-wall.w * plot.scale / 2, -wall.h * plot.scale / 2,
      wall.w * plot.scale, wall.h * plot.scale);
    ctx.strokeStyle = "#394547";
    ctx.strokeRect(-wall.w * plot.scale / 2, -wall.h * plot.scale / 2,
      wall.w * plot.scale, wall.h * plot.scale);
    ctx.restore();
  }

  function drawPoint(point, color, label) {
    const screen = worldToScreen(point);
    ctx.beginPath(); ctx.arc(screen.x, screen.y, 7, 0, Math.PI * 2);
    ctx.fillStyle = "#fff"; ctx.fill();
    ctx.lineWidth = 3; ctx.strokeStyle = color; ctx.stroke();
    ctx.fillStyle = color; ctx.font = "600 11px system-ui";
    ctx.textAlign = "center"; ctx.fillText(label, screen.x, screen.y - 12);
  }

  function segmentHitsWall(a, b, wall) {
    const c = Math.cos(wall.yaw), s = Math.sin(wall.yaw);
    const toLocal = point => {
      const dx = point.x - wall.x, dy = point.y - wall.y;
      return { x: dx * c + dy * s, y: -dx * s + dy * c };
    };
    const p0 = toLocal(a), p1 = toLocal(b);
    let t0 = 0, t1 = 1;
    const dx = p1.x - p0.x, dy = p1.y - p0.y;
    const p = [-dx, dx, -dy, dy];
    const q = [p0.x + wall.w / 2, wall.w / 2 - p0.x,
      p0.y + wall.h / 2, wall.h / 2 - p0.y];
    for (let i = 0; i < 4; i++) {
      if (Math.abs(p[i]) < 1e-9) {
        if (q[i] < 0) return false;
      } else {
        const t = q[i] / p[i];
        if (p[i] < 0) t0 = Math.max(t0, t);
        else t1 = Math.min(t1, t);
        if (t0 > t1) return false;
      }
    }
    return true;
  }

  function updateInfo() {
    document.getElementById("start-coord").textContent = !latestPositionAt
      ? "等待 PX4 位置" : mapReady
      ? `(${fmt(start.x)}, ${fmt(start.y)})` : "等待地图";
    document.getElementById("goal-coord").textContent = mapReady && goal
      ? `(${fmt(goal.x)}, ${fmt(goal.y)})` : mapReady ? "未设置" : "等待地图"; // <-- MODIFIED
    document.getElementById("waypoint-count").textContent = String(waypoints.length);
    const points = start && goal ? [start, ...waypoints, goal] : []; // <-- MODIFIED
    let length = 0;
    for (let i = 1; i < points.length; i++) {
      length += Math.hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
    }
    document.getElementById("route-length").textContent = // <-- MODIFIED
      mapReady && start && goal ? `${fmt(length)} m` : "-"; // <-- MODIFIED
    const intersects = mapReady && points.slice(1).some((point, index) =>
      walls.some(wall => segmentHitsWall(points[index], point, wall)));
    status.classList.toggle("warning", intersects);
    status.textContent = !mapReady
      ? "地图加载后可设置航点。"
      : !start || Date.now() - latestPositionAt > 1500
        ? "等待 PX4 发布有效的无人机当前位置；当前位置将作为不可编辑的起点。"
      : !goal
        ? "无人机当前位置已设为起点，请在地图上选择终点并按需添加中间航点。"
      : intersects
        ? "深度停止测试：直线航段穿过墙体，预期由点云检测障碍后悬停。"
        : routeLocked ? "航线已锁定，当前会话不能再编辑。" : "当前直线航段未与地图墙体相交。";
    if (intersects) status.classList.add("warning");
    document.getElementById("undo").disabled = routeLocked || waypoints.length === 0;
    document.getElementById("clear").disabled = routeLocked || waypoints.length === 0;
    document.getElementById("reset").disabled = routeLocked;
    document.getElementById("export").disabled = !mapReady || !start || !goal; // <-- MODIFIED
    document.getElementById("confirm").disabled = !mapReady || !start || !goal
      || Date.now() - latestPositionAt > 1500 || routeLocked; // <-- MODIFIED
    document.getElementById("takeoff").disabled = !routeLocked || flightStarted;
    document.querySelectorAll(".mode").forEach(button => { button.disabled = routeLocked; });
    canvas.style.cursor = routeLocked ? "default" : "crosshair";
    flightStatus.textContent = flightDetail;
    flightStatus.classList.toggle("warning", flightStarted
      && !["takeoff", "route", "complete"].includes(currentPhase));
    flightStatus.classList.toggle("error", ["error", "blocked"].includes(currentFlightStatus));
  }

  function exportRoute() {
    const data = getRouteData();
    const blob = new Blob([JSON.stringify(data, null, 2)], { type: "application/json" });
    const link = document.createElement("a");
    link.href = URL.createObjectURL(blob);
    link.download = "px4_route_preview.json";
    link.click();
    setTimeout(() => URL.revokeObjectURL(link.href), 0);
  }

  function getRouteData() {
    return {
      frame: "gazebo_world",
      coordinate_system: "ENU",
      units: "m",
      planning: "straight_segments_only",
      start,
      waypoints,
      goal,
      route: [start, ...waypoints, goal].map((point, index) => ({ // <-- MODIFIED
        seq: index, x: point.x, y: point.y
      }))
    };
  }

  async function confirmRoute() {
    if (!mapReady || !start || !goal || Date.now() - latestPositionAt > 1500 || routeLocked) return; // <-- MODIFIED
    const button = document.getElementById("confirm");
    button.disabled = true;
    button.textContent = "正在锁定…";
    try {
      const response = await fetch("/api/route", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(getRouteData())
      });
      const result = await response.json();
      if (!response.ok) throw new Error(result.error || `HTTP ${response.status}`);
      const lockResponse = await fetch("/api/lock-route", { method: "POST" });
      const lockResult = await lockResponse.json();
      if (!lockResponse.ok) throw new Error(lockResult.error || `HTTP ${lockResponse.status}`);
      routeLocked = true;
      button.textContent = "航线已锁定";
      draw();
    } catch (error) {
      button.disabled = false;
      button.textContent = "确认并锁定航线";
      status.classList.add("warning");
      status.textContent = `无法锁定航线：${error.message}`;
    }
  }

  async function startFlight() {
    if (!routeLocked || flightStarted) return;
    const button = document.getElementById("takeoff");
    button.disabled = true;
    flightDetail = "正在启动 PX4 航线控制器…";
    draw();
    try {
      const response = await fetch("/api/start-flight", { method: "POST" });
      const result = await response.json();
      if (!response.ok) throw new Error(result.error || `HTTP ${response.status}`);
      flightStarted = true;
      flightDetail = "控制器已启动；等待 PX4 状态和传感器确认。";
      draw();
    } catch (error) {
      flightDetail = `启动失败：${error.message}`;
      button.disabled = false;
      draw();
    }
  }

  function applyState(state) {
    routeLocked = Boolean(state.route_locked);
    flightStarted = Boolean(state.flight_started);
    currentPhase = state.phase || currentPhase;
    currentFlightStatus = state.flight_status || currentFlightStatus;
    if (state.detail) flightDetail = state.detail;
    if (state.flight_status === "error") flightDetail = state.detail || "控制器发生错误";
    draw();
  }

  function resetForNextRoute() { // <-- MODIFIED
    goal = null;
    waypoints = [];
    flightTrack = []; // <-- MODIFIED
    trackingFlight = false; // <-- MODIFIED
    mode = "goal";
    document.querySelectorAll(".mode").forEach(button => {
      button.classList.toggle("active", button.dataset.mode === "goal");
    });
    flightDetail = "已降落。起点跟随无人机当前位置，请设置下一条航线。";
    draw();
  }

  function connectTelemetry() {
    const events = new EventSource("/api/events");
    events.onopen = () => {
      connection.textContent = "网页数据连接正常";
      connection.style.color = "#187d69";
    };
    events.onerror = () => {
      connection.textContent = "正在重连数据服务…";
      connection.style.color = "#b87516";
    };
    events.onmessage = event => {
      const data = JSON.parse(event.data);
      if (data.state) applyState(data.state);
      if (data.type === "session_reset") resetForNextRoute(); // <-- MODIFIED
      if (data.type === "telemetry") {
        latestFrame = data.frame;
        latestFrameAt = Date.now();
        if (data.frame.depth_image) { // <-- MODIFIED
          latestDepthFrame = data.frame.depth_image;
          latestDepthFrameAt = latestFrameAt;
        }
        if (data.frame.vehicle_position
            && data.frame.vehicle_position_age < 1.5 && !routeLocked) { // <-- MODIFIED
          start = {
            x: Math.round(data.frame.vehicle_position.x * 10) / 10,
            y: Math.round(data.frame.vehicle_position.y * 10) / 10
          };
          latestPositionAt = Date.now();
        }
        currentPhase = data.frame.phase || data.state?.phase || currentPhase; // <-- MODIFIED
        currentFlightStatus = data.frame.flight_status || data.state?.flight_status || currentFlightStatus; // <-- MODIFIED
        const flyingPhases = ["takeoff", "route", "complete", "landing"]; // <-- MODIFIED
        const position = data.frame.vehicle_position; // <-- MODIFIED
        const eventPhase = data.frame.phase || data.state?.phase || currentPhase; // <-- MODIFIED
        const eventFlightStatus = data.frame.flight_status || data.state?.flight_status || currentFlightStatus; // <-- MODIFIED
        if (eventFlightStatus === "flying"
            && flyingPhases.includes(eventPhase)
            && position
            && Number.isFinite(position.x)
            && Number.isFinite(position.y)
            && Number.isFinite(data.frame.vehicle_position_age)
            && data.frame.vehicle_position_age < 1.5) { // <-- MODIFIED
          if (!trackingFlight) {
            flightTrack = [];
            trackingFlight = true;
          }
          const point = { x: position.x, y: position.y };
          const previous = flightTrack[flightTrack.length - 1];
          if (!previous || Math.hypot(point.x - previous.x, point.y - previous.y) >= 0.05) {
            flightTrack.push(point);
          }
          draw(); // <-- MODIFIED
        }
        drawCloud();
        drawDepthImage(); // <-- MODIFIED
        if (data.state) applyState(data.state);
      }
    };
    fetch("/api/state").then(response => response.json()).then(applyState).catch(() => {});
  }

  canvas.addEventListener("click", event => {
    if (!mapReady || routeLocked) return;
    const rect = canvas.getBoundingClientRect();
    const x = event.clientX - rect.left, y = event.clientY - rect.top;
    if (x < plot.x || x > plot.x + plot.width || y < plot.y || y > plot.y + plot.height) return;
    const point = screenToWorld(x, y);
    point.x = Math.round(point.x * 10) / 10;
    point.y = Math.round(point.y * 10) / 10;
    if (mode === "goal") goal = point; // <-- MODIFIED
    else waypoints.push(point);
    draw();
  });

  document.querySelectorAll(".mode").forEach(button => {
    button.addEventListener("click", () => {
      if (routeLocked) return;
      mode = button.dataset.mode;
      document.querySelectorAll(".mode")
        .forEach(item => item.classList.toggle("active", item === button));
    });
  });
  document.getElementById("undo").addEventListener("click", () => { waypoints.pop(); draw(); });
  document.getElementById("clear").addEventListener("click", () => { waypoints = []; draw(); });
  document.getElementById("reset").addEventListener("click", () => {
    if (routeLocked) return;
    goal = null; waypoints = []; draw(); // <-- MODIFIED
  });
  document.getElementById("export").addEventListener("click", exportRoute);
  document.getElementById("confirm").addEventListener("click", confirmRoute);
  document.getElementById("takeoff").addEventListener("click", startFlight);
  window.addEventListener("resize", () => { resize(); resizeCloud(); resizeDepth(); }); // <-- MODIFIED

  async function loadMap() {
    try {
      const response = await fetch("/PX4-Autopilot/Tools/simulation/gz/worlds/walls.sdf");
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      walls = parseSdf(await response.text());
      calculateBounds();
      mapReady = true;
      sourceLabel.textContent = `已加载 walls.sdf · ${walls.length} 个 box 碰撞体`;
    } catch (error) {
      sourceLabel.textContent = "地图加载失败";
      status.classList.add("warning");
      status.textContent = `无法读取 walls.sdf：${error.message}。请从项目根目录启动 Web 服务。`;
    }
    resize();
  }

  resize();
  resizeCloud();
  resizeDepth();
  loadMap();
  connectTelemetry();
  setInterval(() => { draw(); drawCloud(); drawDepthImage(); }, 250); // <-- MODIFIED
})();
