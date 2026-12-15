"""Edit the light-switch randomization area in a browser-based top view."""

import json
import math
import re
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Timer
from typing import cast
from urllib.parse import urlparse

import yaml

ROOT = Path(__file__).resolve().parents[1]
TASK_SCENE_PATH = ROOT / "tasks/turn_light_switch/scene.yaml"
BASE_SCENE_PATH = ROOT / "assets/scenes/ur_workcell/scene.yaml"
HOST = "127.0.0.1"
PORT = 8766
AXES = ("x", "y", "z")

PAGE = r"""<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>开关随机化位置范围</title>
  <style>
    :root { color-scheme: light; font-family: system-ui, sans-serif; color: #17212b; }
    body { margin: 0; background: #edf1f5; }
    main { max-width: 1280px; margin: 0 auto; padding: 20px; }
    h1 { margin: 0 0 8px; font-size: 24px; }
    p { line-height: 1.5; }
    .layout { display: grid; grid-template-columns: minmax(0, 1fr) 310px; gap: 18px; align-items: start; }
    .panel { background: white; border: 1px solid #d4dce4; border-radius: 10px; padding: 14px; }
    svg { display: block; width: 100%; height: auto; touch-action: none; user-select: none; }
    .axis-fields { display: grid; grid-template-columns: 46px 1fr 1fr; gap: 8px; align-items: center; margin: 12px 0; }
    .axis-fields input { width: 100%; box-sizing: border-box; padding: 7px; }
    button { width: 100%; padding: 10px; margin-top: 10px; border: 0; border-radius: 7px; background: #1769aa; color: white; font-weight: 650; cursor: pointer; }
    #status { min-height: 42px; margin-top: 12px; color: #334b5e; font-size: 14px; }
    .note { font-size: 13px; color: #536575; }
    .legend { display: flex; gap: 14px; flex-wrap: wrap; font-size: 13px; color: #536575; }
    .swatch { display: inline-block; width: 11px; height: 11px; margin-right: 5px; border-radius: 3px; vertical-align: -1px; }
    .handle { cursor: nwse-resize; }
    @media (max-width: 850px) { .layout { grid-template-columns: 1fr; } }
  </style>
</head>
<body>
<main>
  <h1>开关随机化位置范围</h1>
  <p>俯视图使用世界坐标系。拖动范围框可平移，拖动角点可缩放；也可输入相对开关默认位置的 X/Y 偏移边界。范围框必须留在工作台内。</p>
  <div class="layout">
    <section class="panel">
      <svg id="table" viewBox="0 0 980 660" role="img" aria-label="工作台和开关随机化范围俯视图"></svg>
      <div class="legend">
        <span><i class="swatch" style="background:#aeb8c0"></i>机器人夹具</span>
        <span><i class="swatch" style="background:#e56b32"></i>开关默认位置</span>
        <span><i class="swatch" style="background:#4bbf9a"></i>允许随机化的位置</span>
      </div>
    </section>
    <section class="panel">
      <h2 style="margin:0 0 6px;font-size:18px">位置偏移（m）</h2>
      <div class="axis-fields"><strong></strong><strong>最小值</strong><strong>最大值</strong>
        <label for="xmin">X</label><input id="xmin" type="number" step="0.005"><input id="xmax" type="number" step="0.005">
        <label for="ymin">Y</label><input id="ymin" type="number" step="0.005"><input id="ymax" type="number" step="0.005">
      </div>
      <p id="world-bounds" class="note"></p>
      <p id="yaw-bounds" class="note"></p>
      <button id="save">保存随机化范围</button>
      <div id="status" role="status"></div>
      <p class="note">Z 偏移固定为 0。编辑器会检查范围是否落在台面内，不检查与机器人或其他物体的碰撞。当前只设置范围，不执行随机采样；采样分布和种子仍待定义。</p>
    </section>
  </div>
</main>
<script>
const svg = document.getElementById('table');
const statusBox = document.getElementById('status');
const state = {config: null, ranges: null, drag: null};
const ns = 'http://www.w3.org/2000/svg';
const rect = {x: 72, y: 42, w: 836, h: 558};

function element(name, attrs = {}) {
  const node = document.createElementNS(ns, name);
  for (const [key, value] of Object.entries(attrs)) node.setAttribute(key, value);
  return node;
}
function pxX(x) { return rect.x + (x + state.config.table.length / 2) * rect.w / state.config.table.length; }
function pxY(y) { return rect.y + (state.config.table.width / 2 - y) * rect.h / state.config.table.width; }
function toWorld(point) {
  const bounds = svg.getBoundingClientRect();
  const xpx = (point.clientX - bounds.left) * 980 / bounds.width;
  const ypx = (point.clientY - bounds.top) * 660 / bounds.height;
  return {x: (xpx - rect.x) * state.config.table.length / rect.w - state.config.table.length / 2,
          y: state.config.table.width / 2 - (ypx - rect.y) * state.config.table.width / rect.h};
}
function absoluteBounds() {
  return {xmin: state.config.default_pose.x + state.ranges.x[0],
    xmax: state.config.default_pose.x + state.ranges.x[1],
    ymin: state.config.default_pose.y + state.ranges.y[0],
    ymax: state.config.default_pose.y + state.ranges.y[1]};
}
function clampRanges() {
  const table = state.config.table;
  const pose = state.config.default_pose;
  const bounds = absoluteBounds();
  let dx = 0, dy = 0;
  if (bounds.xmin < -table.length / 2) dx = -table.length / 2 - bounds.xmin;
  if (bounds.xmax + dx > table.length / 2) dx += table.length / 2 - (bounds.xmax + dx);
  if (bounds.ymin < -table.width / 2) dy = -table.width / 2 - bounds.ymin;
  if (bounds.ymax + dy > table.width / 2) dy += table.width / 2 - (bounds.ymax + dy);
  state.ranges.x = state.ranges.x.map(value => value + dx);
  state.ranges.y = state.ranges.y.map(value => value + dy);
}
function draw() {
  if (!state.config) return;
  svg.replaceChildren();
  svg.append(element('rect', {x: 0, y: 0, width: 980, height: 660, fill: '#fff'}));
  svg.append(element('rect', {x: rect.x, y: rect.y, width: rect.w, height: rect.h,
    fill: '#30353a', stroke: '#111820', 'stroke-width': 2, rx: 3}));
  const holes = state.config.holes;
  const startX = -(holes.count_x - 1) * holes.pitch / 2;
  const startY = -(holes.count_y - 1) * holes.pitch / 2;
  for (let iy = 0; iy < holes.count_y; iy++) for (let ix = 0; ix < holes.count_x; ix++) {
    svg.append(element('circle', {cx: pxX(startX + ix * holes.pitch),
      cy: pxY(startY + iy * holes.pitch), r: 1.7, fill: '#aeb8bf'}));
  }
  svg.append(element('line', {x1: pxX(0), y1: rect.y, x2: pxX(0), y2: rect.y + rect.h,
    stroke: '#ffffff45', 'stroke-dasharray': '5 5'}));
  svg.append(element('line', {x1: rect.x, y1: pxY(0), x2: rect.x + rect.w, y2: pxY(0),
    stroke: '#ffffff45', 'stroke-dasharray': '5 5'}));
  const range = absoluteBounds();
  const left = pxX(range.xmin), right = pxX(range.xmax);
  const top = pxY(range.ymax), bottom = pxY(range.ymin);
  svg.append(element('rect', {x: left, y: top, width: Math.max(1, right - left),
    height: Math.max(1, bottom - top), rx: 3, fill: '#4bbf9a55', stroke: '#76e0bd',
    'stroke-width': 3, 'data-role': 'range'}));
  const center = state.config.default_pose;
  svg.append(element('circle', {cx: pxX(center.x), cy: pxY(center.y), r: 8,
    fill: '#e56b32', stroke: '#fff', 'stroke-width': 2}));
  const defaultLabel = element('text', {x: pxX(center.x) + 12, y: pxY(center.y) - 11,
    fill: '#fff', 'font-size': 13, 'font-weight': 700});
  defaultLabel.textContent = '开关默认位置'; svg.append(defaultLabel);
  for (const fixture of state.config.fixtures) {
    const radius = fixture.diameter / 2;
    svg.append(element('circle', {cx: pxX(fixture.x), cy: pxY(fixture.y),
      r: radius * rect.w / state.config.table.length, fill: '#aeb8c0',
      stroke: '#f5f8fa', 'stroke-width': 2, opacity: 0.95}));
    const label = element('text', {x: pxX(fixture.x), y: pxY(fixture.y),
      fill: '#17212b', 'font-size': 12, 'font-weight': 700, 'text-anchor': 'middle',
      'dominant-baseline': 'central'});
    label.textContent = fixture.id.toUpperCase(); svg.append(label);
  }
  if (right - left > 14 && bottom - top > 14) {
    svg.append(element('rect', {x: left, y: top, width: right-left, height: bottom-top,
      fill: 'transparent', 'data-role': 'move-range', style: 'cursor:move'}));
  }
  const handles = {nw:[left,top], ne:[right,top], sw:[left,bottom], se:[right,bottom]};
  for (const [corner, point] of Object.entries(handles)) {
    svg.append(element('circle', {cx: point[0], cy: point[1], r: 7, fill: '#f5fff9',
      stroke: '#168568', 'stroke-width': 3, class: 'handle', 'data-corner': corner}));
  }
  const lengthLabel = element('text', {x: rect.x + rect.w / 2, y: 25,
    'text-anchor': 'middle', fill: '#34495e'});
  lengthLabel.textContent = `${state.config.table.length.toFixed(2)} m`;
  svg.append(lengthLabel);
  const widthLabel = element('text', {x: 20, y: rect.y + rect.h / 2,
    'text-anchor': 'middle', fill: '#34495e', transform: `rotate(-90 20 ${rect.y + rect.h / 2})`});
  widthLabel.textContent = `${state.config.table.width.toFixed(2)} m`;
  svg.append(widthLabel);
}
function updateControls() {
  for (const axis of ['x', 'y']) {
    document.getElementById(`${axis}min`).value = state.ranges[axis][0].toFixed(3);
    document.getElementById(`${axis}max`).value = state.ranges[axis][1].toFixed(3);
  }
  const b = absoluteBounds();
  document.getElementById('world-bounds').textContent =
    `世界坐标范围：X [${b.xmin.toFixed(3)}, ${b.xmax.toFixed(3)}] m；Y [${b.ymin.toFixed(3)}, ${b.ymax.toFixed(3)}] m。`;
  document.getElementById('yaw-bounds').textContent =
    `绕世界 Z 轴偏移：${state.config.yaw_range_deg[0].toFixed(1)}° 至 ${state.config.yaw_range_deg[1].toFixed(1)}°。`;
  draw();
}
function setCorner(corner, point) {
  const b = absoluteBounds(), pose = state.config.default_pose;
  let x = point.x - pose.x, y = point.y - pose.y;
  const maxX = state.config.table.length / 2 - pose.x;
  const minX = -state.config.table.length / 2 - pose.x;
  const maxY = state.config.table.width / 2 - pose.y;
  const minY = -state.config.table.width / 2 - pose.y;
  x = Math.max(minX, Math.min(maxX, x)); y = Math.max(minY, Math.min(maxY, y));
  const east = corner.endsWith('e'), north = corner.startsWith('n');
  state.ranges.x[east ? 1 : 0] = x;
  state.ranges.y[north ? 1 : 0] = y;
  if (state.ranges.x[0] > state.ranges.x[1]) state.ranges.x.reverse();
  if (state.ranges.y[0] > state.ranges.y[1]) state.ranges.y.reverse();
}
svg.addEventListener('pointerdown', event => {
  if (!state.config) return;
  const point = toWorld(event), target = event.target;
  const corner = target.dataset.corner;
  const role = target.dataset.role;
  if (corner) state.drag = {mode: 'corner', corner};
  else if (role === 'move-range') state.drag = {mode: 'move', point, ranges: structuredClone(state.ranges)};
  else state.drag = {mode: 'draw', point};
  svg.setPointerCapture(event.pointerId);
});
svg.addEventListener('pointermove', event => {
  if (!state.drag) return;
  const point = toWorld(event);
  if (state.drag.mode === 'corner') setCorner(state.drag.corner, point);
  if (state.drag.mode === 'draw') {
    const start = state.drag.point, pose = state.config.default_pose;
    state.ranges.x = [Math.min(start.x, point.x) - pose.x, Math.max(start.x, point.x) - pose.x];
    state.ranges.y = [Math.min(start.y, point.y) - pose.y, Math.max(start.y, point.y) - pose.y];
    clampRanges();
  }
  if (state.drag.mode === 'move') {
    const dx = point.x - state.drag.point.x, dy = point.y - state.drag.point.y;
    state.ranges = {x: state.drag.ranges.x.map(value => value + dx),
      y: state.drag.ranges.y.map(value => value + dy)};
    clampRanges();
  }
  updateControls();
});
svg.addEventListener('pointerup', () => { state.drag = null; });
svg.addEventListener('pointercancel', () => { state.drag = null; });
for (const axis of ['x','y']) for (const bound of ['min','max']) {
  document.getElementById(`${axis}${bound}`).addEventListener('input', event => {
    const index = bound === 'min' ? 0 : 1;
    state.ranges[axis][index] = Number(event.target.value);
    if (state.ranges[axis][0] > state.ranges[axis][1]) state.ranges[axis].reverse();
    updateControls();
  });
}
document.getElementById('save').addEventListener('click', async () => {
  try {
    const response = await fetch('/api/save', {method:'POST', headers:{'Content-Type':'application/json'},
      body:JSON.stringify({position_offset_range_m:{x:state.ranges.x,y:state.ranges.y,z:[0,0]}})});
    const result = await response.json();
    if (!response.ok) throw new Error(result.error || '保存失败');
    statusBox.textContent = `已保存到 ${result.path}`;
  } catch (error) { statusBox.textContent = error.message; }
});
fetch('/api/config').then(response => response.json()).then(config => {
  state.config = config;
  state.ranges = config.position_offset_range_m;
  updateControls();
}).catch(error => { statusBox.textContent = `无法读取场景配置：${error.message}`; });
</script>
</body>
</html>
"""


def mapping(value: object, label: str) -> dict[str, object]:
    if not isinstance(value, dict) or not all(isinstance(key, str) for key in value):
        raise ValueError(f"{label} must be a mapping with string keys")
    return cast(dict[str, object], value)


def entities_by_id(
    config: dict[str, object], label: str
) -> dict[str, dict[str, object]]:
    raw_entities = config.get("entities")
    if not isinstance(raw_entities, list):
        raise TypeError(f"{label}.entities must be a list")
    return {
        str(mapping(entity, f"{label}.entities[{index}]").get("id")): mapping(
            entity, f"{label}.entities[{index}]"
        )
        for index, entity in enumerate(raw_entities)
    }


def finite_number(value: object, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{label} must be numeric")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{label} must be finite")
    return number


def pair(value: object, label: str) -> list[float]:
    if not isinstance(value, list) or len(value) != 2:
        raise ValueError(f"{label} must contain lower and upper bounds")
    result = [
        finite_number(value[0], f"{label}[0]"),
        finite_number(value[1], f"{label}[1]"),
    ]
    if result[0] > result[1]:
        raise ValueError(f"{label} lower bound must not exceed upper bound")
    return result


def editor_config() -> dict[str, object]:
    task = mapping(
        yaml.safe_load(TASK_SCENE_PATH.read_text(encoding="utf-8")), "task scene"
    )
    base = mapping(
        yaml.safe_load(BASE_SCENE_PATH.read_text(encoding="utf-8")), "base scene"
    )
    task_entities = entities_by_id(task, "task scene")
    base_entities = entities_by_id(base, "base scene")
    switch = task_entities["light_switch"]
    pose = mapping(switch.get("preview_pose_in_world"), "preview_pose_in_world")
    translation = pose.get("translation_m")
    if not isinstance(translation, list) or len(translation) != 3:
        raise ValueError(
            "preview_pose_in_world.translation_m must contain three numbers"
        )
    randomization = mapping(switch.get("pose_randomization"), "pose_randomization")
    raw_position_ranges = mapping(
        randomization.get("position_offset_range_m"), "position_offset_range_m"
    )
    position_ranges = {
        axis: pair(raw_position_ranges.get(axis), f"position_offset_range_m.{axis}")
        for axis in AXES
    }
    table = base_entities["optical_table"]
    dimensions = mapping(table.get("dimensions"), "optical_table.dimensions")
    holes = mapping(table.get("hole_grid"), "optical_table.hole_grid")
    fixtures: list[dict[str, object]] = []
    for entity_id in ("ur10e_disc_mount", "ur3e_disc_mount"):
        fixture = base_entities[entity_id]
        fixture_pose = mapping(
            fixture.get("preview_pose_on_table"), f"{entity_id}.preview_pose_on_table"
        )
        fixture_translation = fixture_pose.get("translation_m")
        fixture_dimensions = mapping(
            fixture.get("dimensions"), f"{entity_id}.dimensions"
        )
        if not isinstance(fixture_translation, list) or len(fixture_translation) != 3:
            raise ValueError(
                f"{entity_id}.preview_pose_on_table.translation_m must contain three numbers"
            )
        fixtures.append(
            {
                "id": entity_id,
                "x": finite_number(fixture_translation[0], f"{entity_id}.x"),
                "y": finite_number(fixture_translation[1], f"{entity_id}.y"),
                "diameter": finite_number(
                    fixture_dimensions.get("diameter"), f"{entity_id}.diameter"
                ),
            }
        )
    yaw_range = pair(randomization.get("yaw_offset_range_rad"), "yaw_offset_range_rad")
    return {
        "table": {
            "length": finite_number(dimensions.get("length"), "table.length"),
            "width": finite_number(dimensions.get("width"), "table.width"),
        },
        "holes": {
            "pitch": finite_number(holes.get("pitch"), "holes.pitch"),
            "count_x": int(holes["count_along_length"]),
            "count_y": int(holes["count_along_width"]),
        },
        "fixtures": fixtures,
        "default_pose": {
            "x": finite_number(translation[0], "default_pose.x"),
            "y": finite_number(translation[1], "default_pose.y"),
        },
        "position_offset_range_m": position_ranges,
        "yaw_range_deg": [math.degrees(yaw_range[0]), math.degrees(yaw_range[1])],
    }


def format_number(value: float) -> str:
    if abs(value) < 5e-10:
        return "0.0"
    return f"{value:.9f}".rstrip("0").rstrip(".")


def save_position_ranges(value: object) -> None:
    request = mapping(value, "request body")
    raw_ranges = mapping(
        request.get("position_offset_range_m"), "position_offset_range_m"
    )
    ranges = {
        axis: pair(raw_ranges.get(axis), f"position_offset_range_m.{axis}")
        for axis in AXES
    }
    if ranges["z"] != [0.0, 0.0]:
        raise ValueError("Z position randomization is not supported")
    config = editor_config()
    pose = mapping(config["default_pose"], "default_pose")
    table = mapping(config["table"], "table")
    for axis, table_axis in (("x", "length"), ("y", "width")):
        center = finite_number(pose[axis], f"default_pose.{axis}")
        half_extent = finite_number(table[table_axis], f"table.{table_axis}") / 2
        if (
            center + ranges[axis][0] < -half_extent
            or center + ranges[axis][1] > half_extent
        ):
            raise ValueError(
                f"{axis.upper()} randomized switch positions must stay on the optical table"
            )

    source = TASK_SCENE_PATH.read_text(encoding="utf-8")
    block_pattern = re.compile(
        r"(?ms)(^    pose_randomization:\n)(.*?)(?=^pending:|\Z)"
    )
    match = block_pattern.search(source)
    if match is None:
        raise ValueError(
            "Could not find entities[light_switch].pose_randomization in scene.yaml"
        )
    position_block = "      position_offset_range_m:\n" + "".join(
        f"        {axis}: [{format_number(ranges[axis][0])}, {format_number(ranges[axis][1])}]\n"
        for axis in AXES
    )
    body = match.group(2)
    existing_pattern = re.compile(
        r"(?m)^      position_offset_range_m:\n(?:        [xyz]: \[[^\n]*\]\n){3}"
    )
    if existing_pattern.search(body):
        body = existing_pattern.sub(position_block, body, count=1)
    else:
        yaw_pattern = re.compile(r"(?m)^(      yaw_offset_range_rad:)")
        body, count = yaw_pattern.subn(position_block + r"\1", body, count=1)
        if count != 1:
            raise ValueError("Could not locate yaw_offset_range_rad in scene.yaml")
    updated = source[: match.start(2)] + body + source[match.end(2) :]
    yaml.safe_load(updated)
    TASK_SCENE_PATH.write_text(updated, encoding="utf-8")


class EditorHandler(BaseHTTPRequestHandler):
    def respond(self, status: int, value: object, content_type: str) -> None:
        payload = (
            value.encode("utf-8")
            if isinstance(value, str)
            else json.dumps(value, ensure_ascii=False).encode("utf-8")
        )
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
        if urlparse(self.path).path != "/api/save":
            self.respond(404, {"error": "not found"}, "application/json; charset=utf-8")
            return
        try:
            content_length = int(self.headers.get("Content-Length", "0"))
            if content_length <= 0 or content_length > 16_384:
                raise ValueError("request is empty or too large")
            save_position_ranges(json.loads(self.rfile.read(content_length)))
            self.respond(
                200,
                {"path": str(TASK_SCENE_PATH.relative_to(ROOT))},
                "application/json; charset=utf-8",
            )
        except (ValueError, KeyError, TypeError, json.JSONDecodeError) as exc:
            self.respond(400, {"error": str(exc)}, "application/json; charset=utf-8")

    def log_message(self, format: str, *args: object) -> None:
        print(f"{self.address_string()} - {format % args}")


def main() -> None:
    server = ThreadingHTTPServer((HOST, PORT), EditorHandler)
    url = f"http://{HOST}:{PORT}/"
    print(f"Light-switch randomization editor: {url}")
    print(f"Task manifest: {TASK_SCENE_PATH.relative_to(ROOT)}")
    Timer(0.8, webbrowser.open, args=(url,)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("Stopping light-switch randomization editor.")
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
