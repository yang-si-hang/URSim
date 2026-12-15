"""Interactively edit provisional robot poses on the optical table."""

import json
import math
import subprocess
import sys
import webbrowser
from datetime import UTC, datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Timer
from typing import cast
from urllib.parse import urlparse

import yaml

ROOT = Path(__file__).resolve().parents[1]
SCENE_PATH = ROOT / "assets/scenes/ur_workcell/scene.yaml"
SCENE_CONFIG = yaml.safe_load(SCENE_PATH.read_text(encoding="utf-8"))
SCENE_LAYOUT = SCENE_CONFIG.get("layout", {})
POSES_PATH = (SCENE_PATH.parent / SCENE_LAYOUT["preview_pose_config"]).resolve()
PREVIEW_SCRIPT = ROOT / "scripts/view_ur_workcell_preview.py"
HOST = "127.0.0.1"
PORT = 8765
ROBOT_IDS = ("ur10e", "ur3e")

PAGE = r"""<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>UR 工作单元摆位编辑器</title>
  <style>
    :root { color-scheme: light; font-family: system-ui, sans-serif; color: #17212b; }
    body { margin: 0; background: #edf1f5; }
    main { max-width: 1120px; margin: 0 auto; padding: 20px; }
    h1 { margin: 0 0 8px; font-size: 24px; }
    p { line-height: 1.5; }
    .layout { display: grid; grid-template-columns: minmax(0, 1fr) 270px; gap: 18px; align-items: start; }
    .panel { background: white; border: 1px solid #d4dce4; border-radius: 10px; padding: 14px; }
    svg { display: block; width: 100%; height: auto; touch-action: none; user-select: none; }
    .field { display: grid; grid-template-columns: 1fr 110px; gap: 10px; align-items: center; margin: 12px 0; }
    input[type=number] { width: 100%; box-sizing: border-box; padding: 7px; }
    input[type=range] { width: 100%; grid-column: 1 / -1; }
    button { width: 100%; padding: 10px; margin-top: 10px; border: 0; border-radius: 7px; background: #1769aa; color: white; font-weight: 650; cursor: pointer; }
    button.secondary { background: #34495e; }
    #status { min-height: 42px; margin-top: 12px; color: #334b5e; font-size: 14px; }
    .note { font-size: 13px; color: #536575; }
    .robot-label { font-size: 15px; font-weight: 700; text-anchor: middle; dominant-baseline: central; pointer-events: none; }
    .robot-marker { cursor: grab; }
    .robot-marker:active { cursor: grabbing; }
    @media (max-width: 800px) { .layout { grid-template-columns: 1fr; } }
  </style>
</head>
<body>
<main>
  <h1>UR 工作单元摆位编辑器</h1>
  <p>在光学平台顶视图中拖动夹具圆盘调整机器人位置；选择机器人后可设置朝向。位置以平台中心为原点，单位为米，Yaw 以度表示。</p>
  <div class="layout">
    <section class="panel">
      <svg id="table" viewBox="0 0 980 660" role="img" aria-label="光学平台顶视图"></svg>
    </section>
    <section class="panel">
      <label for="robot">当前机器人</label>
      <select id="robot" style="width:100%;padding:8px;margin-top:6px">
        <option value="ur10e">UR10e</option>
        <option value="ur3e">UR3e</option>
      </select>
      <div class="field"><label for="x">X (m)</label><input id="x" type="number" step="0.005"></div>
      <div class="field"><label for="y">Y (m)</label><input id="y" type="number" step="0.005"></div>
      <div class="field" style="grid-template-columns:1fr"><label for="yaw">Yaw: <span id="yaw-value"></span>°</label><input id="yaw" type="range" min="-180" max="180" step="1"></div>
      <button id="save">保存预览位姿</button>
      <button id="launch" class="secondary">保存并打开 MotrixSim 三维预览</button>
      <div id="status"></div>
      <p class="note">图中圆盘代表机器人夹具占地。配置保存在 <code>robot_poses.yaml</code>，仅作为预览位姿。重新打开已存在的 MotrixSim 窗口前，请先关闭旧窗口。</p>
    </section>
  </div>
</main>
<script>
const svg = document.getElementById('table');
const statusBox = document.getElementById('status');
const state = {config: null, poses: {}, selected: 'ur10e', dragging: null};
const ns = 'http://www.w3.org/2000/svg';
const rect = {x: 70, y: 40, w: 840, h: 560};

function element(name, attrs = {}) {
  const node = document.createElementNS(ns, name);
  for (const [key, value] of Object.entries(attrs)) node.setAttribute(key, value);
  return node;
}
function pxX(x) { return rect.x + (x + state.config.length / 2) * rect.w / state.config.length; }
function pxY(y) { return rect.y + (state.config.width / 2 - y) * rect.h / state.config.width; }
function toWorld(point) {
  const bounds = svg.getBoundingClientRect();
  const xpx = (point.clientX - bounds.left) * 980 / bounds.width;
  const ypx = (point.clientY - bounds.top) * 660 / bounds.height;
  return {x: (xpx - rect.x) * state.config.length / rect.w - state.config.length / 2,
          y: state.config.width / 2 - (ypx - rect.y) * state.config.width / rect.h};
}
function clampPose(id) {
  const pose = state.poses[id], robot = state.config.robots[id];
  const radius = robot.diameter / 2;
  pose.x_m = Math.max(-state.config.length / 2 + radius,
    Math.min(state.config.length / 2 - radius, pose.x_m));
  pose.y_m = Math.max(-state.config.width / 2 + radius,
    Math.min(state.config.width / 2 - radius, pose.y_m));
}
function draw() {
  svg.replaceChildren();
  svg.append(element('rect', {x: 0, y: 0, width: 980, height: 660, fill: '#fff'}));
  svg.append(element('rect', {x: rect.x, y: rect.y, width: rect.w, height: rect.h,
    fill: '#30353a', stroke: '#111820', 'stroke-width': 2, rx: 3}));
  const holes = state.config.holes;
  const startX = -(holes.count_x - 1) * holes.pitch / 2;
  const startY = -(holes.count_y - 1) * holes.pitch / 2;
  for (let iy = 0; iy < holes.count_y; iy++) for (let ix = 0; ix < holes.count_x; ix++) {
    svg.append(element('circle', {cx: pxX(startX + ix * holes.pitch),
      cy: pxY(startY + iy * holes.pitch), r: 1.8, fill: '#aeb8bf'}));
  }
  svg.append(element('line', {x1: pxX(0), y1: rect.y, x2: pxX(0), y2: rect.y + rect.h,
    stroke: '#ffffff35', 'stroke-dasharray': '5 5'}));
  svg.append(element('line', {x1: rect.x, y1: pxY(0), x2: rect.x + rect.w, y2: pxY(0),
    stroke: '#ffffff35', 'stroke-dasharray': '5 5'}));
  const lengthLabel = element('text', {x: rect.x + rect.w / 2, y: 24, 'text-anchor': 'middle', fill: '#34495e'});
  lengthLabel.textContent = '1.5 m'; svg.append(lengthLabel);
  const widthLabel = element('text', {x: 20, y: rect.y + rect.h / 2, 'text-anchor': 'middle', fill: '#34495e', transform: `rotate(-90 20 ${rect.y + rect.h / 2})`});
  widthLabel.textContent = '1.0 m'; svg.append(widthLabel);

  for (const id of ['ur10e', 'ur3e']) {
    const pose = state.poses[id], robot = state.config.robots[id];
    const cx = pxX(pose.x_m), cy = pxY(pose.y_m), radius = robot.diameter * rect.w / state.config.length / 2;
    const group = element('g', {class: 'robot-marker', 'data-id': id});
    group.append(element('circle', {cx, cy, r: radius + 5, fill: 'none',
      stroke: id === state.selected ? '#00c1ff' : 'transparent', 'stroke-width': 3}));
    group.append(element('circle', {cx, cy, r: radius, fill: '#aeb8c0',
      stroke: '#f5f8fa', 'stroke-width': 3, opacity: 0.96}));
    const radians = pose.yaw_deg * Math.PI / 180;
    group.append(element('line', {x1: cx, y1: cy,
      x2: cx + Math.cos(radians) * radius * 0.78,
      y2: cy - Math.sin(radians) * radius * 0.78,
      stroke: '#12202c', 'stroke-width': 4, 'marker-end': 'url(#arrow)'}));
    const label = element('text', {x: cx, y: cy + radius * 0.38, class: 'robot-label', fill: '#17212b'});
    label.textContent = id.toUpperCase(); group.append(label); svg.append(group);
  }
  const defs = element('defs');
  const marker = element('marker', {id: 'arrow', markerWidth: 8, markerHeight: 8,
    refX: 6, refY: 3, orient: 'auto'});
  marker.append(element('path', {d: 'M0,0 L0,6 L7,3 z', fill: '#12202c'})); defs.append(marker);
  svg.prepend(defs);
}
function updateControls() {
  const p = state.poses[state.selected];
  document.getElementById('robot').value = state.selected;
  document.getElementById('x').value = p.x_m.toFixed(3);
  document.getElementById('y').value = p.y_m.toFixed(3);
  document.getElementById('yaw').value = p.yaw_deg;
  document.getElementById('yaw-value').textContent = Number(p.yaw_deg).toFixed(0);
  draw();
}
async function save(launch) {
  try {
    const response = await fetch(launch ? '/api/launch' : '/api/save', {method: 'POST',
      headers: {'Content-Type': 'application/json'}, body: JSON.stringify({poses: state.poses})});
    const result = await response.json();
    if (!response.ok) throw new Error(result.error || '保存失败');
    statusBox.textContent = launch ? `已保存。MotrixSim 三维预览已启动，日志：${result.log}` : `已保存到 ${result.path}`;
  } catch (error) { statusBox.textContent = error.message; }
}
svg.addEventListener('pointerdown', event => {
  const marker = event.target.closest('.robot-marker');
  if (!marker) return;
  state.selected = marker.dataset.id; state.dragging = state.selected;
  svg.setPointerCapture(event.pointerId); updateControls();
});
svg.addEventListener('pointermove', event => {
  if (!state.dragging) return;
  const p = toWorld(event); state.poses[state.dragging].x_m = p.x; state.poses[state.dragging].y_m = p.y;
  clampPose(state.dragging); updateControls();
});
svg.addEventListener('pointerup', () => { state.dragging = null; });
document.getElementById('robot').addEventListener('change', event => { state.selected = event.target.value; updateControls(); });
for (const axis of ['x', 'y']) document.getElementById(axis).addEventListener('input', event => {
  state.poses[state.selected][axis === 'x' ? 'x_m' : 'y_m'] = Number(event.target.value);
  clampPose(state.selected); updateControls();
});
document.getElementById('yaw').addEventListener('input', event => {
  state.poses[state.selected].yaw_deg = Number(event.target.value); updateControls();
});
document.getElementById('save').addEventListener('click', () => save(false));
document.getElementById('launch').addEventListener('click', () => save(true));

fetch('/api/config').then(response => response.json()).then(config => {
  state.config = config; state.poses = config.poses; updateControls();
}).catch(error => { statusBox.textContent = `无法读取场景配置：${error.message}`; });
</script>
</body>
</html>
"""


def mapping(value: object, label: str) -> dict[str, object]:
    if not isinstance(value, dict) or not all(isinstance(key, str) for key in value):
        raise ValueError(f"{label} must be a mapping with string keys")
    return cast(dict[str, object], value)


def read_scene() -> tuple[dict[str, object], dict[str, dict[str, object]]]:
    config = mapping(yaml.safe_load(SCENE_PATH.read_text()), "scene")
    raw_entities = config.get("entities")
    if not isinstance(raw_entities, list):
        raise TypeError("scene entities must be a list")
    entities = {
        str(mapping(item, "entity").get("id")): mapping(item, "entity")
        for item in raw_entities
    }
    return config, entities


def initial_poses(
    entities: dict[str, dict[str, object]],
) -> dict[str, dict[str, float]]:
    result: dict[str, dict[str, float]] = {}
    if POSES_PATH.exists():
        saved = mapping(yaml.safe_load(POSES_PATH.read_text()), "robot pose file")
        raw_poses = mapping(saved.get("poses"), "poses")
    else:
        raw_poses = {}

    for robot_id in ROBOT_IDS:
        if robot_id in raw_poses:
            pose = mapping(raw_poses[robot_id], robot_id)
            result[robot_id] = {
                "x_m": float(pose["x_m"]),
                "y_m": float(pose["y_m"]),
                "yaw_deg": float(pose["yaw_deg"]),
            }
            continue

        entity = entities[robot_id]
        preview = mapping(
            entity.get("preview_pose_on_table"), f"{robot_id}.preview_pose_on_table"
        )
        translation = preview.get("translation_m")
        rotation = preview.get("rotation_rpy_rad")
        if not isinstance(translation, list) or len(translation) != 3:
            raise ValueError(f"{robot_id} preview translation must contain 3 values")
        if not isinstance(rotation, list) or len(rotation) != 3:
            raise ValueError(f"{robot_id} preview rotation must contain 3 values")
        result[robot_id] = {
            "x_m": float(translation[0]),
            "y_m": float(translation[1]),
            "yaw_deg": math.degrees(float(rotation[2])),
        }
    return result


def editor_config() -> dict[str, object]:
    _, entities = read_scene()
    table = entities["optical_table"]
    dimensions = mapping(table.get("dimensions"), "optical_table.dimensions")
    holes = mapping(table.get("hole_grid"), "optical_table.hole_grid")
    robots: dict[str, dict[str, float]] = {}
    for robot_id in ROBOT_IDS:
        robot = entities[robot_id]
        fixture_id = robot.get("mounted_on")
        if not isinstance(fixture_id, str):
            raise TypeError(f"{robot_id}.mounted_on must name a fixture")
        fixture = entities[fixture_id]
        fixture_dimensions = mapping(
            fixture.get("dimensions"), f"{fixture_id}.dimensions"
        )
        robots[robot_id] = {"diameter": float(fixture_dimensions["diameter"])}
    return {
        "length": float(dimensions["length"]),
        "width": float(dimensions["width"]),
        "holes": {
            "pitch": float(holes["pitch"]),
            "count_x": int(holes["count_along_length"]),
            "count_y": int(holes["count_along_width"]),
        },
        "robots": robots,
        "poses": initial_poses(entities),
    }


def save_poses(value: object) -> None:
    body = mapping(value, "request body")
    poses = mapping(body.get("poses"), "poses")
    output: dict[str, dict[str, float]] = {}
    for robot_id in ROBOT_IDS:
        pose = mapping(poses.get(robot_id), robot_id)
        output[robot_id] = {}
        for key in ("x_m", "y_m", "yaw_deg"):
            number = pose.get(key)
            if not isinstance(number, (int, float)) or not math.isfinite(number):
                raise ValueError(f"{robot_id}.{key} must be a finite number")
            output[robot_id][key] = float(number)

    config = editor_config()
    table_length = float(config["length"])
    table_width = float(config["width"])
    robot_specs = mapping(config["robots"], "robots")
    for robot_id in ROBOT_IDS:
        pose = output[robot_id]
        robot_spec = mapping(robot_specs[robot_id], robot_id)
        radius = float(robot_spec["diameter"]) / 2
        if abs(pose["x_m"]) > table_length / 2 - radius:
            raise ValueError(f"{robot_id}.x_m places the fixture outside the table")
        if abs(pose["y_m"]) > table_width / 2 - radius:
            raise ValueError(f"{robot_id}.y_m places the fixture outside the table")
        if not -180 <= pose["yaw_deg"] <= 180:
            raise ValueError(f"{robot_id}.yaw_deg must be between -180 and 180")

    output_config = {
        "schema": "ursim.preview_robot_poses.v1",
        "preview_only": True,
        "units": {"length": "m", "angle": "deg"},
        "poses": output,
    }
    POSES_PATH.write_text(
        yaml.safe_dump(output_config, sort_keys=False, allow_unicode=True)
    )


def launch_motrix_preview() -> str:
    log_date = datetime.now(tz=UTC).astimezone().date().isoformat()
    log_dir = ROOT / "outputs" / "ur-workcell-scene" / log_date
    log_dir.mkdir(parents=True, exist_ok=True)
    log_path = log_dir / "pose-editor-preview.log"
    with log_path.open("w") as log_file:
        subprocess.Popen(
            [sys.executable, str(PREVIEW_SCRIPT), "--preview-poses"],
            cwd=ROOT,
            stdout=log_file,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
    return str(log_path.relative_to(ROOT))


class EditorHandler(BaseHTTPRequestHandler):
    def respond(self, status: int, value: object, content_type: str) -> None:
        if isinstance(value, str):
            payload = value.encode("utf-8")
        else:
            payload = json.dumps(value, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self) -> None:
        route = urlparse(self.path).path
        if route == "/":
            self.respond(200, PAGE, "text/html; charset=utf-8")
        elif route == "/api/config":
            self.respond(200, editor_config(), "application/json; charset=utf-8")
        else:
            self.respond(404, {"error": "not found"}, "application/json; charset=utf-8")

    def do_POST(self) -> None:
        route = urlparse(self.path).path
        if route not in {"/api/save", "/api/launch"}:
            self.respond(404, {"error": "not found"}, "application/json; charset=utf-8")
            return
        try:
            content_length = int(self.headers.get("Content-Length", "0"))
            if content_length <= 0 or content_length > 16_384:
                raise ValueError("request is empty or too large")
            request = json.loads(self.rfile.read(content_length))
            save_poses(request)
            result: dict[str, str] = {"path": str(POSES_PATH.relative_to(ROOT))}
            if route == "/api/launch":
                result["log"] = launch_motrix_preview()
            self.respond(200, result, "application/json; charset=utf-8")
        except (ValueError, KeyError, TypeError, json.JSONDecodeError) as exc:
            self.respond(400, {"error": str(exc)}, "application/json; charset=utf-8")

    def log_message(self, format: str, *args: object) -> None:
        print(f"{self.address_string()} - {format % args}")


def main() -> None:
    server = ThreadingHTTPServer((HOST, PORT), EditorHandler)
    url = f"http://{HOST}:{PORT}/"
    print(f"Robot pose editor: {url}")
    print(f"Saved pose config: {POSES_PATH.relative_to(ROOT)}")
    Timer(0.8, webbrowser.open, args=(url,)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("Stopping robot pose editor.")
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
