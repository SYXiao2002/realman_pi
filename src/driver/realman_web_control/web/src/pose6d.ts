import "./theme.css";
import "./pose6d.css";
import { VacuumIndicators } from "./vacuum_status";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { OBJLoader } from "three/examples/jsm/loaders/OBJLoader.js";

type Message = Record<string, any>;
const app = document.querySelector<HTMLElement>("#app")!;
app.innerHTML = `<div class="pose-page"><header class="pose-header"><h1>6D 位姿与吸盘</h1><span id="connection">未连接</span><a href="/6d_pose_history/">6D 历史</a><a href="/">控制台</a></header>
<main class="pose-main"><div class="pose-toolbar"><label>采集分割对象<select id="capture-object"><option value="eu_plug">欧标插头</option></select></label><button id="capture" class="button primary">采集并自动分割</button><a id="download" class="button secondary" hidden>下载 RGB</a><label>手工 Mask<input id="mask" type="file" accept="image/png" disabled></label><label>解算 OBJ<select id="object"><option value="eu_plug">欧规插头</option></select></label><label>位姿算法<select id="algorithm"><option value="foundationpose">FoundationPose</option></select></label><button id="infer" class="button primary" disabled>解算所选实例</button><button id="batch-infer" class="button secondary" disabled>WAPR 批量推理</button></div>
<a id="history-result" href="/6d_pose_history/" target="_blank" rel="noopener" hidden>查看本次历史</a><div id="state" class="pose-status" role="status">等待采集</div><section class="pose-detections"><div class="pose-detection-head"><h2>检测与分割</h2><p id="vision-timings">等待采集</p></div><div id="instance-list" class="pose-instance-list" aria-live="polite"></div></section><section id="batch-section" class="pose-detections" hidden><div class="pose-detection-head"><h2>WAPR 批量推理</h2><p id="batch-timings"></p></div><div id="batch-results" class="pose-instance-list" aria-live="polite"></div></section><div class="pose-workspace"><div><div class="pose-images"><figure><img id="rgb" alt="采集 RGB"><figcaption>RGB</figcaption></figure><figure><img id="depth" alt="对齐深度"><figcaption>Depth</figcaption></figure><figure class="pose-instance-image"><img id="instances-overview" alt="全部实例 ID 与检测框总览"><figcaption>实例总览 · #编号对应上方选择列表</figcaption></figure><figure class="pose-instance-image"><img id="overlay" alt="所选 SAM 实例、手工 Mask 或解算结果预览"><figcaption id="overlay-caption">所选实例 / 解算结果</figcaption></figure><figure id="score-preview" class="pose-score-image" hidden><figcaption id="score-preview-caption">vis_score · FP 最高分候选 · RGB / Depth 对比</figcaption><a id="score-preview-link" target="_blank" rel="noopener" title="打开完整 vis_score 图"><img id="score-preview-image" alt="vis_score 最高分候选，含候选 ID、分数与 RGB / Depth 对比" hidden></a><p id="score-preview-status" role="status"></p></figure></div><canvas id="viewer" class="pose-viewer" aria-label="RGB-D 点云、模型、选中吸取方式、坐标系、准备位与配置工作区"></canvas><div class="pose-legend"><label><input id="show-tangent" type="checkbox" checked>切向参考 t（青）</label><label><input id="show-camera" type="checkbox" checked>相机坐标系</label><label><input id="show-tool" type="checkbox" checked>当前 TCP</label><label><input id="show-prepare" type="checkbox" checked><span id="prepare-legend">准备位 +40 mm（紫）</span></label><label><input id="show-workspace" type="checkbox" checked>配置工作区</label><button id="fit-view" class="button secondary">显示全部</button><small>坐标轴 X 红 / Y 绿 / Z 蓝；橙色为朝外法向 n，接触系 +Z = −n。</small><small id="frames-state">采集后显示当前 TCP；相机坐标系为冻结采集帧。</small><small id="workspace-state">等待配置工作区。</small></div></div>
<aside class="pose-side"><section><h2>观测</h2><p id="observation">尚未采集</p></section><section><h2>几何验证</h2><p id="warning">尚未解算</p><p id="pose-score">尚未解算</p><pre id="metrics" class="pose-metrics"></pre></section><section><h2>吸盘与运动</h2><div id="vacuum-status" aria-label="吸盘状态"></div><div class="motion-session-actions"><button id="stop-motion" class="button secondary" disabled>停止当前运动</button><button id="close-motion" class="button secondary" disabled>关闭运动会话</button></div><div class="tool-power-control"><label><input id="tool-power" type="checkbox" disabled><span>右臂工具端 24V</span></label><span id="tool-power-state" role="status">等待电源状态</span></div><div class="pose-controls"><label class="wide">控制器 TCP<select id="controller-tool"><option value="tcpsuck">吸盘 · tcpsuck</option><option value="tcpgrip">夹爪 · tcpgrip</option></select></label><button id="apply-tool" class="button secondary wide">切换 TCP</button><p id="tool-state" class="wide">等待控制器工具状态</p><label class="wide">吸取方式<select id="grasp" disabled></select></label><div class="tcp-target-panel wide"><h2>吸取 TCP 目标</h2><pre id="tcp-target" class="pose-metrics">选择吸取方式后显示</pre><small id="tcp-target-note">显示所选吸取方式的目标 TCP；吸取位与准备位姿态以 BASE 坐标系表示。</small></div><label>当前 x / mm<input id="distance" type="text" value="—" readonly></label><label>单次步长 / mm<input id="step" type="number" min="0.1" max="500" step="0.1" value="1"></label><label class="wide review"><input id="review" type="checkbox" disabled><span>已复核位姿、告警、完整运动路径与吸盘方向；当前位到准备位、提升与回程未做障碍检测</span></label><button id="prepare" class="button secondary wide" disabled>移动到 +40 mm 准备位</button><div class="step-buttons wide"><button id="minus" class="button secondary" title="靠近物体" aria-label="靠近物体" disabled>−</button><button id="plus" class="button secondary" title="远离物体" aria-label="远离物体" disabled>+</button></div><small id="auto-vacuum" class="wide">提升后读取真空开关：已吸附则 MOVEJ 回初始姿态，确认到位后 MOVEJ 放置并关闭吸盘，再 MOVEJ 回初始姿态；未吸附则在提升位直接关闭。</small><button id="auto-suction" class="button primary wide" disabled>自动接近并提升</button><small id="auto-path" class="wide">自动路径：40 → 5 → 0 mm，BASE +Z 提升 50 mm</small><p id="motion" class="wide">运动未就绪</p><small id="cup-info" class="wide">吸盘尺寸由配置提供；细线圈表示人工标注接触区域。</small></div></section></aside></div></main></div>`;
const continuousButton = document.createElement("button");
continuousButton.id = "continuous-toggle"; continuousButton.type = "button";
continuousButton.className = "button primary"; continuousButton.textContent = "开始持续吸取";
document.querySelector(".pose-toolbar")!.append(continuousButton);
const continuousPanel = document.createElement("section");
continuousPanel.className = "pose-continuous";
continuousPanel.innerHTML = `<div><strong>持续吸取</strong><span id="continuous-status" role="status">未运行</span></div><p id="continuous-detail">启动后自动采集、WAPR 批量解算并循环吸取；真空未建立时回初始位并短暂冷却该目标。</p><small id="continuous-counts">成功 0 · 未吸住 0 · 空周期 0</small>`;
document.querySelector("#state")!.after(continuousPanel);
const replenishPanel = document.createElement("section");
replenishPanel.className = "pose-continuous";
replenishPanel.innerHTML = `<div><strong>物料补充</strong><span id="replenish-status" role="status">未运行</span></div><p id="replenish-detail">右臂经配置的轨迹补料，等待物料落下后返回初始位。</p><div class="replenish-actions"><button id="replenish-start" class="button secondary" disabled>执行补料</button><button id="replenish-stop" class="button secondary" disabled>停止补料</button></div>`;
continuousPanel.after(replenishPanel);
document.querySelector("#auto-vacuum")!.textContent = "提升过程中连续读取真空开关；实测提升距离达标后追加 home 分支：确认吸住则连续经初始姿态到放置位并停稳，关闭吸盘后回初始姿态；未吸住则到初始姿态停稳后关闭吸盘；真空状态未知则到初始姿态并保持吸盘供电，等待人工处理。";
const el = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;
function explainSuctionRejection(item: Message): string[] {
  const fmt = (value: unknown, digits = 1) => typeof value === "number" && Number.isFinite(value)
    ? value.toFixed(digits) : "未知";
  const angleList = (values: unknown) => Array.isArray(values) && values.length
    ? `${values.map(value => `${value}°`).join("、")}` : "0 个";
  const rollDetails = (details: Message) => {
    const rolls = details.roll_rejections || {};
    const parts = [
      ["prepare_workspace_invalid_rolls", "准备位工作区未通过"],
      ["contact_ik_unreachable_rolls", "接触位 IK 无解"],
      ["prepare_ik_unreachable_rolls", "准备位 IK 无解"],
      ["invalid_ik_joint_solution_rolls", "IK 关节解无效"],
    ].flatMap(([key, label]) => {
      const values = rolls[key];
      return Array.isArray(values) && values.length ? [`${label} ${angleList(values)}`] : [];
    });
    return parts.length ? parts.join("；") : "各旋转角均未通过接触位与准备位可达性检查";
  };
  if (item.pose_reliable === false) {
    const threshold = fmt(item.reliability_threshold, 3);
    const score = fmt(item.within_group, 3);
    return [`WAPR 位姿可靠性筛选：within_group ${score} < 阈值 ${threshold}，位姿被淘汰，未进入吸盘检查`];
  }
  if (item.selection_status === "unavailable") {
    const reason = String(item.selection_reason || "");
    if (reason === "SUCTION_ANNOTATION_UNAVAILABLE") return ["吸盘标注筛选：模型没有可用标注，未生成吸取候选"];
    if (reason === "SUCTION_DISABLED_FOR_MODEL") return ["模型配置筛选：该物体已禁用吸取，未执行候选可达性检查"];
    if (reason === "SUCTION_MOTION_DISABLED") return ["运动配置筛选：吸取运动未启用，未执行候选可达性检查"];
    if (reason === "CONTROLLER_SOFT_LIMITS_UNAVAILABLE") {
      return [`控制器限位检查：未取得实时软限位或采集关节参考，候选检查未完成（${item.suction_block_reason || "原因未知"}）`];
    }
    if (reason === "SUCTION_CHECK_UNAVAILABLE") return [`吸取 IK 检查：检查未能完成，不能据此判定候选不合格（${item.suction_block_reason || "原因未知"}）`];
    return [`吸取候选筛选未完成：${item.suction_block_reason || reason || "配置或检查不可用"}`];
  }
  const rejected = Array.isArray(item.suction_screening_rejections) ? item.suction_screening_rejections : [];
  const descriptions = rejected.map((row: Message) => {
    const id = row.grasp_id ? `吸取位 ${row.grasp_id}：` : "吸取位：";
    switch (row.reason) {
      case "ANNOTATION_DEPRECATED": return `${id}标注筛选，已人工标记为弃用`;
      case "NO_SUCTION_ANNOTATIONS": return "吸盘标注筛选：模型没有任何已配置的接触位，无法开始候选检查";
      case "INVALID_CONTACT_OR_PREPARE_POSE": return `${id}接触位/准备位计算，接触标注几何无效`;
      case "DOWN_ANGLE_EXCEEDED": return `${id}下压角筛选，${fmt(row.down_angle_deg)}° 超过上限 ${fmt(row.maximum_down_angle_deg)}°`;
      case "PREPARE_WORKSPACE_INVALID": return `${id}准备位工作区筛选，${row.workspace_reason || "准备 TCP 或吸盘本体越界"}`;
      case "SUCTION_PATH_COLLISION": {
        const collision = row.suction_collision || {};
        const pixels = Number.isFinite(collision.collision_pixels) ? `，碰撞像素 ${collision.collision_pixels}` : "";
        return `${id}吸取通道碰撞筛选，${collision.reason || "检测到明确碰撞"}${pixels}`;
      }
      case "SUCTION_CHECK_UNAVAILABLE": {
        const failures = Array.isArray(row.check_failures) ? row.check_failures : [];
        const reasons = failures.map((failure: Message) => {
          const stage = failure.stage === "contact_ik" ? "接触位 IK" : "准备位 IK";
          return `${stage} ${failure.roll_degrees}° 检查失败（${failure.reason}）`;
        });
        return `${id}IK 可达性检查阶段未完成，不能据此判定姿态不合格${reasons.length ? `：${reasons.join("；")}` : `（${(row.check_errors || []).join("、") || "检查服务不可用"}）`}`;
      }
      case "NO_ROLL_WITH_CONTACT_AND_PREPARE_IK":
        return `${id}局部旋转与可达性筛选，8 种 roll 均未同时通过；${rollDetails(row)}`;
      case "CONTROLLER_LIMITS_OR_JOINT_REFERENCE_INVALID": return `${id}控制器限位/采集关节参考校验，输入无效`;
      case "MISSING_BASE_CAMERA": return `${id}坐标变换检查，缺少采集时 BASE-相机变换`;
      default: return `${id}筛选环节 ${row.reason || "未知"}${row.workspace_reason ? `：${row.workspace_reason}` : ""}`;
    }
  });
  if (descriptions.length) return descriptions;
  return ["逐位淘汰明细未返回；请检查本轮 WAPR 诊断数据"];
}
const vacuumIndicators = new VacuumIndicators(el("vacuum-status"));
const canvas = el<HTMLCanvasElement>("viewer"), renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
const scene = new THREE.Scene(); scene.background = new THREE.Color("#e0e6e3");
const camera = new THREE.PerspectiveCamera(48, 1, .001, 10); camera.position.set(.2, -.25, -.35); camera.up.set(0, -1, 0);
const controls = new OrbitControls(camera, canvas); controls.enableDamping = true;
scene.add(new THREE.HemisphereLight(0xffffff, 0x586a62, 2));
const light = new THREE.DirectionalLight(0xffffff, 2); light.position.set(-1, -2, -1); scene.add(light);
const content = new THREE.Group(); scene.add(content);
function resize() { const rect = canvas.getBoundingClientRect(); renderer.setSize(rect.width, rect.height, false); camera.aspect = rect.width / rect.height; camera.updateProjectionMatrix(); }
new ResizeObserver(resize).observe(canvas); resize();
function tick() { controls.update(); renderer.render(scene, camera); requestAnimationFrame(tick); } tick();
function matrix(value: number[][]) { return new THREE.Matrix4().set(...value.flat() as [number, number, number, number, number, number, number, number, number, number, number, number, number, number, number, number]); }
function clearScene(root: THREE.Object3D = content) { while (root.children.length) { const item = root.children[0]; root.remove(item); item.traverse((o: any) => { o.geometry?.dispose(); const materials = Array.isArray(o.material) ? o.material : [o.material]; materials.forEach((m: any) => { m?.map?.dispose(); m?.dispose(); }); }); } }
function label(text: string, color = "#182625") {
  const bitmap = document.createElement("canvas"), ctx = bitmap.getContext("2d")!;
  ctx.font = "32px sans-serif"; bitmap.width = Math.ceil(ctx.measureText(text).width) + 24; bitmap.height = 48;
  ctx.fillStyle = "rgba(255,255,255,0.9)"; ctx.fillRect(0, 0, bitmap.width, bitmap.height);
  ctx.font = "32px sans-serif"; ctx.fillStyle = color; ctx.textAlign = "center"; ctx.fillText(text, bitmap.width / 2, 36);
  const texture = new THREE.CanvasTexture(bitmap); texture.colorSpace = THREE.SRGBColorSpace;
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, depthTest: false, depthWrite: false, sizeAttenuation: false, toneMapped: false }));
  sprite.scale.set(.032 * bitmap.width / bitmap.height, .032, 1); sprite.position.set(0, -.012, 0); sprite.renderOrder = 10; return sprite;
}
function frame(text: string, size: number) { const group = new THREE.Group(); group.add(new THREE.AxesHelper(size), label(text)); return group; }
const cameraAxes = frame("相机 · 采集帧", .055), toolAxes = frame("当前 TCP", .045), liveCameraAxes = frame("相机 · 当前", .035);
liveCameraAxes.children[1].position.y = .015;
scene.add(cameraAxes, toolAxes, liveCameraAxes); toolAxes.visible = liveCameraAxes.visible = false;
let frozenBaseCamera: THREE.Matrix4 | null = null, latestFrames: Message | null = null, framesReceivedAt = 0;
const workspace = new THREE.Group(); workspace.visible = false; workspace.matrixAutoUpdate = false; scene.add(workspace);
let workspaceBounds: number[][] | null = null, workspaceFrame = "", workspaceKey = "";
function receiveWorkspace(msg: Message) {
  if (!("workspace_m" in msg)) return;
  const bounds = msg.workspace_m;
  const valid = Array.isArray(bounds) && bounds.length === 2 && bounds.every(row => Array.isArray(row) && row.length === 3 && row.every(Number.isFinite))
    && bounds[0].every((value: number, i: number) => value < bounds[1][i]) && typeof msg.base_frame === "string" && !!msg.base_frame;
  const key = JSON.stringify([valid ? bounds : null, msg.base_frame]);
  if (key === workspaceKey) return;
  workspaceKey = key; clearScene(workspace);
  workspaceBounds = valid ? bounds : null; workspaceFrame = valid ? msg.base_frame : "";
  if (workspaceBounds) {
    const lo = new THREE.Vector3(...workspaceBounds[0] as [number, number, number]), hi = new THREE.Vector3(...workspaceBounds[1] as [number, number, number]);
    const box = new THREE.BoxGeometry(...hi.clone().sub(lo).toArray() as [number, number, number]);
    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(box), new THREE.LineBasicMaterial({ color: 0x2f7585, transparent: true, opacity: .85, depthTest: false }));
    box.dispose(); edges.position.copy(lo.clone().add(hi).multiplyScalar(.5)); workspace.add(edges);
    const text = label("配置工作区"); text.position.copy(hi); workspace.add(text);
  }
}
function updateWorkspace() {
  workspace.visible = !!workspaceBounds && !!frozenBaseCamera && el<HTMLInputElement>("show-workspace").checked;
  // The configured axis-aligned box is in BASE; keep it fixed in the same
  // captured camera frame as the point cloud, rather than the moving camera.
  if (workspaceBounds && frozenBaseCamera) workspace.matrix.copy(frozenBaseCamera.clone().invert());
  if (!workspaceBounds) el("workspace-state").textContent = "配置工作区未提供。";
  else if (!frozenBaseCamera) el("workspace-state").textContent = "配置工作区：采集并获得手眼变换后显示。";
  else {
    const axes = ["X", "Y", "Z"].map((axis, i) => `${axis} ${Number((workspaceBounds![0][i] * 1000).toFixed(1))}～${Number((workspaceBounds![1][i] * 1000).toFixed(1))}`);
    el("workspace-state").textContent = `${workspaceFrame} · ${axes.join(" / ")} mm`;
  }
}
function updateFrames() {
  updateWorkspace();
  cameraAxes.visible = el<HTMLInputElement>("show-camera").checked;
  const live = latestFrames?.available && performance.now() - framesReceivedAt < 1500 && frozenBaseCamera;
  toolAxes.visible = !!live && el<HTMLInputElement>("show-tool").checked;
  liveCameraAxes.visible = !!live && !!latestFrames?.T_base_camera_live && cameraAxes.visible;
  if (live) {
    const cameraBase = frozenBaseCamera!.clone().invert();
    toolAxes.matrixAutoUpdate = false; toolAxes.matrix.copy(cameraBase.clone().multiply(matrix(latestFrames!.T_base_tcp)));
    if (latestFrames!.T_base_camera_live) { liveCameraAxes.matrixAutoUpdate = false; liveCameraAxes.matrix.copy(cameraBase.multiply(matrix(latestFrames!.T_base_camera_live))); }
    el("frames-state").textContent = `当前 TCP · ${latestFrames!.tool_name} · 实时更新；原点为采集相机，所有数据对齐到同一冻结帧。`;
  } else el("frames-state").textContent = !frozenBaseCamera ? "采集并获得手眼变换后显示当前 TCP。" : `当前 TCP 不可用：${latestFrames?.message || "等待新鲜反馈"}`;
}
window.setInterval(updateFrames, 500);
let grasps: Message[] = [], groups: THREE.Group[] = [], preparationGroups: THREE.Group[] = [], tangentArrows: THREE.Object3D[] = [];
function showLayers() {
  const selected = el<HTMLSelectElement>("grasp").value || grasps[0]?.grasp_id;
  groups.forEach((group, i) => { group.visible = grasps[i].grasp_id === selected; });
  tangentArrows.forEach(arrow => { arrow.visible = el<HTMLInputElement>("show-tangent").checked; });
  preparationGroups.forEach((group, i) => { group.visible = el<HTMLInputElement>("show-prepare").checked && grasps[i].grasp_id === selected; });
  updateFrames();
}
function fitView() {
  scene.updateMatrixWorld(true);
  const box = new THREE.Box3();
  content.traverseVisible((item: any) => { if (item.isMesh) box.expandByObject(item); });
  if (cameraAxes.visible) box.expandByPoint(new THREE.Vector3());
  if (toolAxes.visible) box.expandByPoint(new THREE.Vector3().setFromMatrixPosition(toolAxes.matrixWorld));
  if (workspace.visible) box.expandByObject(workspace);
  if (box.isEmpty()) box.setFromCenterAndSize(new THREE.Vector3(), new THREE.Vector3(.15, .15, .15));
  const center = box.getCenter(new THREE.Vector3()), radius = Math.max(.07, box.getSize(new THREE.Vector3()).length() / 2);
  const fov = Math.min(THREE.MathUtils.degToRad(camera.fov), 2 * Math.atan(Math.tan(THREE.MathUtils.degToRad(camera.fov) / 2) * camera.aspect));
  const distance = radius / Math.sin(fov / 2) * 1.2;
  controls.target.copy(center); camera.position.copy(center).add(new THREE.Vector3(.5, -.6, -1).normalize().multiplyScalar(distance)); controls.update();
}
function draw(result: Message) {
  clearScene(); groups = []; preparationGroups = []; tangentArrows = []; grasps = result.grasps;
  const positions = new Float32Array(result.cloud.xyz_m.flat()), colors = new Float32Array(result.cloud.rgb.flat().map((v: number) => v / 255));
  const geo = new THREE.BufferGeometry(); geo.setAttribute("position", new THREE.BufferAttribute(positions, 3)); geo.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  content.add(new THREE.Points(geo, new THREE.PointsMaterial({ size: .0018, vertexColors: true })));
  const object = new OBJLoader().parse(result.mesh_obj); object.traverse((item: any) => { if (item.isMesh) item.material = new THREE.MeshStandardMaterial({ color: 0x77ad9c, transparent: true, opacity: .7, side: THREE.DoubleSide }); });
  object.matrixAutoUpdate = false; object.matrix.copy(matrix(result.T_camera_object)); content.add(object);
  const axes = new THREE.AxesHelper(.035); axes.matrixAutoUpdate = false; axes.matrix.copy(matrix(result.T_camera_object)); content.add(axes);
  const cupRadius = Number(result.suction?.cup_diameter_m ?? .01) / 2;
  grasps.forEach((grasp, index) => {
    const group = new THREE.Group(); group.matrixAutoUpdate = false; group.matrix.copy(matrix(grasp.T_camera_contact));
    const material = new THREE.MeshBasicMaterial({ color: index === 0 ? 0xe96d42 : 0x2f7585, transparent: true, opacity: .75, side: THREE.DoubleSide });
    group.add(new THREE.Mesh(new THREE.CircleGeometry(cupRadius, 32), new THREE.MeshBasicMaterial({ color: 0xf4b942, transparent: true, opacity: .58, side: THREE.DoubleSide })));
    const ring = new THREE.Mesh(new THREE.RingGeometry(grasp.radius_m * .98, grasp.radius_m, 32), material); group.add(ring); group.userData.ring = ring;
    group.add(new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(), .025, 0xe96d42, .006, .003));
    group.add(new THREE.AxesHelper(.018), label(grasp.grasp_id));
    // The annotation's reference can have a normal component; display it as
    // supplied, separately from the projected contact +X used for motion.
    const tangent = grasp.tangent_camera ? new THREE.Vector3(...grasp.tangent_camera as [number, number, number]).transformDirection(group.matrix.clone().invert()) : new THREE.Vector3(1, 0, 0);
    const arrow = new THREE.Group(); arrow.add(new THREE.ArrowHelper(tangent, new THREE.Vector3(), .03, 0x008ba3, .006, .003));
    const text = label("切向参考 t", "#008ba3"); text.position.copy(tangent.clone().multiplyScalar(.04)); arrow.add(text); group.add(arrow); tangentArrows.push(arrow);
    content.add(group); groups.push(group);
    const prepared = new THREE.Group();
    const preparePose = grasp.T_camera_prepare_contact ? matrix(grasp.T_camera_prepare_contact) : group.matrix.clone().multiply(new THREE.Matrix4().makeTranslation(0, 0, -prepareDistanceMm / 1000));
    prepared.matrixAutoUpdate = false; prepared.matrix.copy(preparePose);
    prepared.add(new THREE.Mesh(new THREE.CircleGeometry(cupRadius, 32), new THREE.MeshBasicMaterial({ color: 0x8656b0, transparent: true, opacity: .55, side: THREE.DoubleSide })));
    prepared.add(new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), .04, 0x8656b0, .005, .002));
    const readyAxes = frame(`准备位吸盘 · +${prepareDistanceMm.toFixed(0)} mm`, .025); prepared.add(readyAxes);
    if (grasp.T_camera_prepare_tcp) {
      const tcp = frame("准备位 TCP", .02); tcp.matrixAutoUpdate = false; tcp.matrix.copy(preparePose.clone().invert().multiply(matrix(grasp.T_camera_prepare_tcp)));
      // Avoid two overlapping frames when the controller TCP is the contact.
      if (!tcp.matrix.equals(new THREE.Matrix4())) prepared.add(tcp);
    }
    content.add(prepared); preparationGroups.push(prepared);
  });
  showLayers(); fitView();
}
function highlight() { const id = el<HTMLSelectElement>("grasp").value; el<HTMLInputElement>("review").checked = false; groups.forEach((g, i) => g.userData.ring.material.color.set(grasps[i].grasp_id === id ? 0xe96d42 : 0x2f7585)); showLayers(); updateTcpTarget(); update(); }
function analyticIkLabel(grasp: Message) {
  const finalIk = grasp.analytic_ik;
  const pregraspIk = grasp.pregrasp_ik;
  // Keep compatibility with reviews produced before pregrasp IK was added.
  if (pregraspIk === undefined) {
    if (finalIk?.checked !== true) return `解析 IK 未完成检查${finalIk?.reason ? `（${finalIk.reason}）` : ""}`;
    if (finalIk.reachable === true) return `有解析 IK（${finalIk.valid_solution_count} 解）`;
    if (finalIk.reachable === false) return `无解析 IK${finalIk.reason ? `（${finalIk.reason}）` : ""}`;
    return "解析 IK 未完成检查";
  }

  const reachable = (ik: Message) => ik?.checked === true && typeof ik.reachable === "boolean"
    ? ik.reachable : null;
  const pregrasp = reachable(pregraspIk);
  const final = reachable(finalIk);
  const unreachable = (label: string, ik: Message) =>
    `${label}无解${ik?.reason === "ALL_SOLUTIONS_OUT_OF_JOINT_LIMITS" ? "（全解均超软关节限位）" : ""}`;
  const unknown = (label: string, ik: Message) =>
    `${label} IK 未完成检查${ik?.reason ? `（${ik.reason}）` : ""}`;
  if (pregrasp === true && final === true) return "有解";
  if (pregrasp === false && final === false) {
    const reason = pregraspIk?.reason === "ALL_SOLUTIONS_OUT_OF_JOINT_LIMITS"
      || finalIk?.reason === "ALL_SOLUTIONS_OUT_OF_JOINT_LIMITS"
      ? "（全解均超软关节限位）" : "";
    return `pregrasp和最终都无解${reason}`;
  }
  if (pregrasp === false && final === true) return unreachable("pregrasp", pregraspIk);
  if (pregrasp === true && final === false) return unreachable("最终", finalIk);
  if (pregrasp === null && final === null) {
    return `${unknown("pregrasp", pregraspIk)}；${unknown("最终", finalIk)}`;
  }
  if (pregrasp === null) {
    return `${unknown("pregrasp", pregraspIk)}；${final === false ? unreachable("最终", finalIk) : "最终有解"}`;
  }
  return `${pregrasp === false ? unreachable("pregrasp", pregraspIk) : "pregrasp有解"}；${unknown("最终", finalIk)}`;
}
function suctionCollisionLabel(grasp: Message) {
  const collision = grasp.suction_collision;
  if (collision?.status === "collision") return "吸取路径上有物体";
  if (collision?.status === "clear") return "吸取路径未发现物体";
  if (collision?.status === "unknown") return "吸取路径无法判断（深度缺失、遮挡或数据无效）";
  return "吸取路径未检查";
}
function graspOptions(candidates: Message[]) {
  return candidates.map((grasp, index) => ({ grasp, index })).sort((a, b) => {
    const eligibility = Number(b.grasp.workspace_valid === true) - Number(a.grasp.workspace_valid === true);
    if (eligibility) return eligibility;
    const angleA = Number.isFinite(a.grasp.vertical_down_angle_deg) ? a.grasp.vertical_down_angle_deg : Infinity;
    const angleB = Number.isFinite(b.grasp.vertical_down_angle_deg) ? b.grasp.vertical_down_angle_deg : Infinity;
    return angleA - angleB || a.index - b.index;
  }).map(({ grasp }) => {
    const angle = Number.isFinite(grasp.vertical_down_angle_deg)
      ? `向下偏角 ${Number(grasp.vertical_down_angle_deg).toFixed(1)}°` : "角度未知";
    const reason = grasp.workspace_valid === true ? "" : ` · 警告：${grasp.workspace_reason || "workspace 未通过或无法判定"}`;
    const reliability = grasp.pose_reliable === false ? " · 6D低可靠，吸取方式不可靠" : "";
    const option = new Option(`${grasp.grasp_id} · ${grasp.status} · ${angle} · ${analyticIkLabel(grasp)} · ${suctionCollisionLabel(grasp)}${reliability}${reason}`, grasp.grasp_id);
    option.dataset.poseReliable = String(grasp.pose_reliable !== false);
    option.disabled = grasp.workspace_valid !== true;
    option.title = `${analyticIkLabel(grasp)} · ${suctionCollisionLabel(grasp)}${reliability} · ${grasp.workspace_valid === true ? `${angle} · workspace 合格`
      : grasp.workspace_reason || "workspace 未通过或无法判定"}`;
    return option;
  });
}
let socket: WebSocket | undefined, observation = "", resultId = "", pending = "", mask = "", maskRevision = 0, requestTimer = 0;
let instances: Message[] = [], selectedInstance = "";
let modelChoicesKey = "", algorithmChoicesKey = "", maskPreview = "", maskPreviewCaption = "所选实例 / 解算结果";
let visionTimingText = "", algorithmTimingText = "";
let motionReady = false, motionState = "review", motionSession = "", motionPending = "", stopPending = "";
let motionBusy = false;
let autoSuctionReady = false, prepareDistanceMm = 40, secondPrepareDistanceMm = 5, liftHeightMm = 50;
let contactOffsetMm = 0;
let placeJointDegrees: number[] = [];
let toolPowerAvailable = false, toolPowerVoltage: number | null = null;
let toolPowerSetPending = "", toolPowerSetRequested: boolean | null = null;
let toolPowerStatusPending = "", toolPowerError = "";
let continuousRunId = "", continuousStartRequest = "", continuousStatusRequest = "";
let continuousStarting = false, continuousActive = false, continuousState = "idle";
let replenishActive = false, replenishOwned = false, replenishStopping = false, replenishAccepted = false, replenishRequest = "", replenishStopRequest = "";
let continuousCounts = { success: 0, miss: 0, empty: 0, cooled: 0, agitation: 0, target: "" };
const state = (text: string, error = false) => { el("state").textContent = text; el("state").dataset.error = String(error); };
function applyContinuousStatus(message: Message) {
  if (message.run_id && (continuousRunId === "" || message.run_id === continuousRunId)) {
    continuousRunId = String(message.run_id);
  }
  continuousState = String(message.state || "idle");
  if (message.success_count != null) continuousCounts.success = Number(message.success_count) || 0;
  if (message.miss_count != null) continuousCounts.miss = Number(message.miss_count) || 0;
  if (message.empty_count != null) continuousCounts.empty = Number(message.empty_count) || 0;
  if (message.cooled_count != null) continuousCounts.cooled = Number(message.cooled_count) || 0;
  if (message.agitation_count != null) continuousCounts.agitation = Number(message.agitation_count) || 0;
  if (message.target_instance_id != null) continuousCounts.target = String(message.target_instance_id || "");
  continuousStarting = false;
  continuousActive = ["starting", "running", "stopping"].includes(continuousState);
  const stages: Record<string, string> = { capture: "采集", segment: "YOLO / SAM2", wapr_batch: "WAPR batch",
    no_target: "等待目标", no_candidate: "等待可用位姿", vision_retry: "视觉重试", select_target: "优先高处目标",
    agitation_check: "柔振条件检查", agitating: "柔振打散", agitation_settling: "等待物料稳定",
    prepare: "移动准备位", suction: "接近与吸取", close_cycle: "关闭运动会话", cycle_complete: "周期完成",
    stopped: "已停止", fault: "故障暂停" };
  const label = continuousState === "running" ? `运行中 · 第 ${message.cycle || 0} 轮 · ${stages[message.stage] || "准备中"}`
    : continuousState === "stopping" ? "正在安全停止…"
    : continuousState === "fault" ? "已暂停 · 故障"
    : continuousState === "stopped" ? "已停止"
    : "未运行";
  el("continuous-status").textContent = label;
  el("continuous-status").dataset.state = continuousState;
  el("continuous-detail").textContent = String(message.message || "持续吸取未运行");
  el("continuous-counts").textContent = `成功 ${continuousCounts.success} · 未吸住 ${continuousCounts.miss} · 空周期 ${continuousCounts.empty}`
    + ` · 柔振 ${continuousCounts.agitation}`
    + (continuousCounts.cooled ? ` · 冷却跳过 ${continuousCounts.cooled}` : "")
    + (continuousCounts.target ? ` · 目标 ${continuousCounts.target}` : "");
  const button = el<HTMLButtonElement>("continuous-toggle");
  button.textContent = continuousActive ? (continuousState === "stopping" ? "正在停止…" : "停止持续吸取") : "开始持续吸取";
  button.classList.toggle("danger", continuousActive);
  button.disabled = continuousStarting || continuousState === "stopping" || !socket || socket.readyState !== WebSocket.OPEN;
  if (message.stage === "agitating") {
    clearObservation();
    el("observation").textContent = "柔振改变了物料位置，等待重新采集";
  }
  update();
}
function requestContinuousStatus() {
  if (!socket || socket.readyState !== WebSocket.OPEN) return;
  continuousStatusRequest = crypto.randomUUID();
  socket.send(JSON.stringify({ type: "pose6d_continuous_status", request_id: continuousStatusRequest }));
}
function startOrStopContinuous() {
  if (!socket || socket.readyState !== WebSocket.OPEN || continuousStarting) return;
  if (continuousActive) {
    if (!continuousRunId) return;
    socket.send(JSON.stringify({ type: "pose6d_continuous_stop", request_id: crypto.randomUUID(), run_id: continuousRunId }));
    continuousState = "stopping"; applyContinuousStatus({ state: "stopping", run_id: continuousRunId,
      message: "停止已请求：完成当前安全步骤后不再开始下一轮" });
    return;
  }
  // A new run gets a new backend identity; do not filter its frame events by
  // the previous run's id after a stop or fault.
  continuousRunId = "";
  continuousCounts = { success: 0, miss: 0, empty: 0, cooled: 0, agitation: 0, target: "" };
  continuousStarting = true;
  continuousStartRequest = crypto.randomUUID();
  state("正在启动持续吸取…"); update();
  socket.send(JSON.stringify({ type: "pose6d_continuous_start", request_id: continuousStartRequest,
    object_id: el<HTMLSelectElement>("object").value }));
}
// 检测/分割与算法解算的计时分两段独立存储：视觉段在分割完成时刷新，算法段在每次解算结果到达时整体替换，避免多次解算累加。
function renderTimings() {
  el("vision-timings").textContent = [visionTimingText, algorithmTimingText].filter(Boolean).join("\n") || "等待采集";
}
function formatPose(pose: Message, frameName: string) {
  return `XYZ (${frameName})  ${pose.xyz_mm.map((value: number) => value.toFixed(1)).join(", ")} mm\nRPY (${frameName})  ${pose.rpy_deg.map((value: number) => value.toFixed(1)).join(", ")}°`;
}
function updateTcpTarget() {
  const selected = grasps.find(grasp => grasp.grasp_id === el<HTMLSelectElement>("grasp").value);
  const output = el("tcp-target");
  const note = el("tcp-target-note");
  if (!selected) {
    output.textContent = "解算完成并选择吸取方式后显示目标 TCP。";
    note.textContent = "吸取位已计入配置的接触偏移；准备位按配置的预备距离计算。";
    return;
  }
  const targets = selected.tcp_targets;
  if (!targets?.suction) {
    output.textContent = `${analyticIkLabel(selected)}\n${suctionCollisionLabel(selected)}\n当前吸取方式没有后端提供的目标 TCP 展示数据。`;
    note.textContent = "目标 TCP 坐标与解析 IK 状态由后端提供。";
    return;
  }
  const frameName = targets.frame;
  const lines = [
    `${selected.grasp_id} · ${selected.tool_name || "tcpsuck"}`,
    analyticIkLabel(selected),
    suctionCollisionLabel(selected),
    `吸取位（接触偏移 −${contactOffsetMm.toFixed(1)} mm）`,
    formatPose(targets.suction, frameName),
  ];
  if (targets.prepare) lines.push(`准备位（+${prepareDistanceMm.toFixed(1)} mm）`, formatPose(targets.prepare, frameName));
  output.textContent = lines.join("\n");
  note.textContent = frozenBaseCamera
    ? `按采集时的 T_base_camera 换算到 ${frameName}；目标取自当前吸取方式的 ${selected.tool_name || "tcpsuck"} 运动路径。`
    : "缺少采集时的手眼变换，当前显示相机坐标系下的目标 TCP。";
  note.textContent += "解析 IK 检查针对吸取位，结果由 ROS 节点提供。";
}
function clearScorePreview() {
  el("score-preview").hidden = true;
  const image = el<HTMLImageElement>("score-preview-image");
  image.onload = null; image.onerror = null; image.hidden = true; image.removeAttribute("src");
  el<HTMLAnchorElement>("score-preview-link").removeAttribute("href");
  el("score-preview-status").textContent = "";
}
function showScorePreview(message: Message) {
  clearScorePreview();
  if (message.score_preview_available === false) return;
  if (typeof message.history_id !== "string" || !/^\d+$/.test(message.history_id)) return;
  el("score-preview").hidden = false;
  el("score-preview-caption").textContent = "vis_score · 最高分候选 · RGB / Depth 对比";
  const status = el("score-preview-status");
  if (message.archive_status !== "complete") {
    status.textContent = "本次历史归档不可用，无法加载评分候选图"; return;
  }
  const root = `/6d_pose_history/api/records/${message.history_id}`;
  const image = el<HTMLImageElement>("score-preview-image");
  const link = el<HTMLAnchorElement>("score-preview-link");
  link.href = `${root}/files/vis_score.png`;
  link.title = "打开完整 vis_score 图";
  status.textContent = "正在加载最高分候选…";
  image.onload = () => { image.hidden = false; status.textContent = ""; };
  image.onerror = () => { image.hidden = true; status.textContent = "本次结果的最高分候选图暂不可用"; };
  image.src = `${root}/preview/score`;
}
function clearReview() { clearScorePreview(); el<HTMLAnchorElement>("history-result").hidden = true; clearScene(); groups = []; preparationGroups = []; tangentArrows = []; grasps = []; resultId = ""; motionReady = false; motionState = "review"; motionSession = ""; motionPending = ""; stopPending = ""; autoSuctionReady = false; const select = el<HTMLSelectElement>("grasp"); select.replaceChildren(); select.disabled = true; el<HTMLInputElement>("review").checked = false; el<HTMLInputElement>("review").disabled = true; el("warning").textContent = "尚未解算"; el("pose-score").textContent = "尚未解算"; el("metrics").textContent = ""; el("motion").textContent = "运动未就绪"; el<HTMLInputElement>("distance").value = "—"; algorithmTimingText = ""; renderTimings(); updateTcpTarget(); }
function clearObservation() { maskPreview = ""; maskPreviewCaption = "所选实例 / 解算结果"; ++maskRevision; observation = ""; mask = ""; instances = []; selectedInstance = ""; frozenBaseCamera = null; updateFrames(); clearReview(); el<HTMLInputElement>("mask").value = ""; el("instance-list").replaceChildren(); visionTimingText = ""; algorithmTimingText = ""; renderTimings(); el("batch-section").hidden = true; el("batch-results").replaceChildren(); el("batch-timings").textContent = ""; for (const id of ["rgb", "depth", "instances-overview", "overlay"]) el<HTMLImageElement>(id).removeAttribute("src"); el<HTMLAnchorElement>("download").hidden = true; el("observation").textContent = "尚未采集"; }
function receiveModelChoices(message: Message) {
  if (!Array.isArray(message.pose6d_models)) return;
  const models = message.pose6d_models.filter((item: Message) => typeof item?.object_id === "string" && item.object_id);
  const key = JSON.stringify(models);
  if (key === modelChoicesKey || !models.length) return;
  const select = el<HTMLSelectElement>("object"), previous = modelChoicesKey ? select.value : "";
  modelChoicesKey = key;
  select.replaceChildren(...models.map((item: Message) => new Option(
    item.mesh_file ? `${item.label || item.object_id} · ${item.mesh_file}` : String(item.label || item.object_id), item.object_id)));
  select.value = models.some((item: Message) => item.object_id === previous)
    ? previous : (models.find((item: Message) => item.default)?.object_id || models[0].object_id);
  update();
}
function receiveAlgorithmChoices(message: Message) {
  if (!Array.isArray(message.pose6d_algorithms)) return;
  const algorithms = message.pose6d_algorithms.filter((item: Message) =>
    typeof item?.algorithm === "string" && item.algorithm && typeof item?.label === "string");
  const key = JSON.stringify(algorithms);
  if (key === algorithmChoicesKey || !algorithms.length) return;
  const select = el<HTMLSelectElement>("algorithm"), previous = algorithmChoicesKey ? select.value : "";
  algorithmChoicesKey = key;
  select.replaceChildren(...algorithms.map((item: Message) => new Option(item.label, item.algorithm)));
  select.value = algorithms.some((item: Message) => item.algorithm === previous)
    ? previous : (algorithms.find((item: Message) => item.default)?.algorithm || algorithms[0].algorithm);
  update();
}
function send(type: string, fields: Message = {}) { if (!socket || socket.readyState !== WebSocket.OPEN || pending) return; pending = crypto.randomUUID(); const id = pending; socket.send(JSON.stringify({ type, request_id: id, ...fields })); requestTimer = window.setTimeout(() => { if (pending !== id) return; pending = ""; clearObservation(); state("请求超时，请重新采集", true); update(); }, 180000); update(); }
function sendMotion(type: string, fields: Message = {}) {
  if (!socket || socket.readyState !== WebSocket.OPEN) return;
  if (type === "stop") {
    if (stopPending) return;
    stopPending = crypto.randomUUID(); socket.send(JSON.stringify({ type: "pose6d_stop", request_id: stopPending, ...fields }));
  } else {
    if (motionPending) return;
    motionPending = crypto.randomUUID(); socket.send(JSON.stringify({ type: `pose6d_${type}`, request_id: motionPending, ...fields }));
  }
  update();
}
function requestToolPowerStatus() {
  if (!socket || socket.readyState !== WebSocket.OPEN || toolPowerStatusPending || toolPowerSetPending || motionPending) return;
  toolPowerStatusPending = crypto.randomUUID();
  socket.send(JSON.stringify({ type: "tool_power_status", request_id: toolPowerStatusPending }));
}
function applyToolPowerState(message: Message) {
  toolPowerAvailable = message.available === true && [0, 1, 2, 3].includes(message.voltage_type);
  toolPowerVoltage = toolPowerAvailable && Number.isFinite(Number(message.voltage_v)) ? Number(message.voltage_v) : null;
  toolPowerError = message.success === false ? String(message.message || "工具电源请求失败") : "";
  const state = el("tool-power-state");
  const unexpectedVoltage = toolPowerAvailable && toolPowerVoltage !== 0 && toolPowerVoltage !== 24;
  state.dataset.error = String(!!toolPowerError || !toolPowerAvailable || unexpectedVoltage);
  if (!toolPowerAvailable) state.textContent = toolPowerError || String(message.message || "电源状态未知");
  else if (toolPowerVoltage === 24) state.textContent = toolPowerError ? `24 V · ${toolPowerError}` : "24 V · 已供电";
  else if (toolPowerVoltage === 0) state.textContent = toolPowerError ? `0 V · ${toolPowerError}` : "0 V · 已关闭";
  else state.textContent = `${toolPowerVoltage} V · 非预期输出${toolPowerError ? ` · ${toolPowerError}` : ""}`;
  update();
}
function setToolPower(enabled: boolean) {
  if (!socket || socket.readyState !== WebSocket.OPEN || toolPowerSetPending) return;
  toolPowerStatusPending = "";
  toolPowerSetPending = crypto.randomUUID();
  toolPowerSetRequested = enabled;
  toolPowerError = "";
  el("tool-power-state").textContent = enabled ? "正在请求 24 V…" : "正在请求 0 V…";
  socket.send(JSON.stringify({ type: "tool_power_set", request_id: toolPowerSetPending, enabled }));
  update();
}
function update() {
  const online = !!socket && socket.readyState === WebSocket.OPEN;
  const continuousLocked = continuousActive || continuousStarting || replenishActive;
  const continuousButton = el<HTMLButtonElement>("continuous-toggle");
  continuousButton.disabled = !online || continuousStarting || continuousState === "stopping"
    || (!continuousActive && (!!pending || !!motionPending || !!motionSession || replenishActive));
  el<HTMLButtonElement>("replenish-start").disabled = !online || replenishActive || continuousActive || continuousStarting
    || !!pending || !!motionPending || !!motionSession || !!toolPowerSetPending;
  el<HTMLButtonElement>("replenish-stop").disabled = !online || !replenishActive || !replenishOwned || replenishStopping;
  const power = el<HTMLInputElement>("tool-power");
  power.checked = toolPowerSetPending && toolPowerSetRequested !== null
    ? toolPowerSetRequested
    : toolPowerAvailable && toolPowerVoltage === 24;
  power.disabled = !online || !toolPowerAvailable || !!toolPowerSetPending || !!pending || !!motionPending || !!motionSession || continuousLocked;
  el<HTMLButtonElement>("apply-tool").disabled = !online || !!pending || !!motionPending || !!motionSession || continuousLocked;
  el<HTMLButtonElement>("capture").disabled = !online || !!pending || !!motionPending || !!motionSession || continuousLocked;
  el<HTMLSelectElement>("capture-object").disabled = !online || !!pending || !!motionPending || !!motionSession || continuousLocked;
  el<HTMLSelectElement>("object").disabled = !online || !!pending || !!motionPending || !!motionSession || continuousLocked;
  el<HTMLSelectElement>("algorithm").disabled = !online || !!pending || !!motionPending || !!motionSession || continuousLocked;
  el<HTMLInputElement>("mask").disabled = !observation || !!pending || !!motionPending || !!motionSession || continuousLocked;
  el<HTMLButtonElement>("infer").disabled = !observation || (!mask && !selectedInstance) || !!pending || !!motionPending || !!motionSession || continuousLocked;
  const batchReady = observation && instances.filter(i => i.status === "ok" && Number(i.valid_depth_pixels) >= 4).length >= 1 && !pending && !motionPending && !motionSession && !continuousLocked;
  el<HTMLButtonElement>("batch-infer").disabled = !batchReady;
  const checked = el<HTMLInputElement>("review").checked, locked = !!motionPending || !!toolPowerSetPending || !online || continuousLocked;
  const selectedGrasp = grasps.find(grasp => grasp.grasp_id === el<HTMLSelectElement>("grasp").value);
  const pregraspKnownUnreachable = selectedGrasp?.pregrasp_ik?.checked === true
    && selectedGrasp.pregrasp_ik.reachable === false;
  const suctionKnownUnreachable = selectedGrasp?.analytic_ik?.checked === true
    && selectedGrasp.analytic_ik.reachable === false;
  el<HTMLButtonElement>("prepare").disabled = !motionReady || selectedGrasp?.workspace_valid !== true
    || pregraspKnownUnreachable || !checked || locked || motionState !== "review";
  el<HTMLButtonElement>("minus").disabled = locked || motionState !== "ready";
  el<HTMLButtonElement>("plus").disabled = locked || motionState !== "ready";
  el<HTMLButtonElement>("auto-suction").disabled = !autoSuctionReady || suctionKnownUnreachable || locked;
  el<HTMLButtonElement>("stop-motion").disabled = !motionSession || !online
    || (!motionBusy && motionState !== "blocked") || !!stopPending;
  el<HTMLButtonElement>("close-motion").disabled = !motionSession || !online || motionBusy
    || !!motionPending || !!stopPending || continuousLocked;
  el<HTMLSelectElement>("grasp").disabled = !grasps.length || !!motionSession || locked;
  for (const button of Array.from(el("instance-list").querySelectorAll<HTMLButtonElement>("button[data-instance-id]"))) {
    const item = instances.find((candidate) => candidate.instance_id === button.dataset.instanceId);
    button.disabled = !item || item.status !== "ok" || Number(item.valid_depth_pixels) < 4 || !!pending || !!motionSession || continuousLocked;
  }
  for (const button of Array.from(el("batch-results").querySelectorAll<HTMLButtonElement>("button[data-instance-id]"))) {
    button.disabled = button.dataset.status !== "ok" || button.dataset.selectionStatus === "deprecated"
      || !!pending || !!motionPending || !!motionSession || continuousLocked;
  }
}
function applyMotion(msg: Message) {
  if (typeof msg.state === "string") motionState = msg.state;
  if (typeof msg.busy === "boolean") motionBusy = msg.busy;
  autoSuctionReady = msg.auto_suction_ready === true;
  if (msg.tool_power && typeof msg.tool_power === "object") {
    toolPowerStatusPending = "";
    applyToolPowerState(msg.tool_power);
  }
  if (msg.session_id) motionSession = msg.session_id;
  else if (!msg.lease_retained && !msg.busy) motionSession = "";
  if (msg.confirmed_mm != null) el<HTMLInputElement>("distance").value = Number(msg.confirmed_mm).toFixed(1);
  else if (msg.state === "returning_home") el<HTMLInputElement>("distance").value = "返回初始姿态";
  else if (msg.state === "transiting_to_place") el<HTMLInputElement>("distance").value = "经初始姿态 blending 到放置位";
  else if (msg.state === "at_home") el<HTMLInputElement>("distance").value = "初始姿态到位";
  else if (msg.state === "returning_after_place") el<HTMLInputElement>("distance").value = "放置后回初始位";
  else if (msg.state === "completed") el<HTMLInputElement>("distance").value = "已回初始位";
  else if (msg.state === "placing") el<HTMLInputElement>("distance").value = "前往放置位";
  else if (msg.state === "placed") el<HTMLInputElement>("distance").value = "已到放置位";
  else if (msg.state === "lifted") el<HTMLInputElement>("distance").value = "提升完成";
  else if (msg.state === "missed") el<HTMLInputElement>("distance").value = "未吸到，已回初始位";
  else if (msg.state === "blocked") el<HTMLInputElement>("distance").value = "位置未确认";
  if (msg.message) el("motion").textContent = msg.message;
  if (msg.state === "ready") el<HTMLInputElement>("review").disabled = true;
  else if (msg.state === "review") {
    el<HTMLInputElement>("review").disabled = !resultId || !motionReady;
    if (!msg.session_id && !msg.lease_retained) motionReady = false;
  }
  update();
}
// API2 status codes returned by the controller/SDK when a motion command such as
// MOVEJ_P fails. Codes 1..-6 are the general transport/command codes; the -3x range
// covers inverse-kinematics failures surfaced while the controller plans the move.
// Authoritative list: https://develop.realman-robotics.com/robot/apierrorList2/
const API2_ERROR_EXPLANATIONS: Record<number, string> = {
  1: "控制器返回失败：下发参数有误或机械臂状态异常（未使能、存在故障等）",
  [-1]: "数据发送失败：与控制器通信异常，请检查网络连接",
  [-2]: "数据接收失败：控制器超时未返回，请检查网络或固件版本兼容性",
  [-3]: "返回值解析失败：控制器返回的数据格式不正确或不完整",
  [-4]: "到位设备校验失败：可能有其他设备正在并发下发运动指令",
  [-5]: "阻塞模式超时未收到返回：超时时间过短或通信异常",
  [-6]: "机械臂停止运动规划：外部发送了停止 / 急停指令",
  [-32]: "计算逆解失败：目标位姿无法求出有效关节角（不可达或迭代不收敛）",
  [-33]: "逆解位于奇异点：目标位姿处于机械臂奇异位形，无法稳定求解",
  [-34]: "逆解超出软限位：求出的关节角超过机器人软限位范围",
  [-39]: "输入数据错误：目标位姿数据无效，无法计算逆解",
};
function explainMotionFailure(msg: Message) {
  const base = String(msg.message || "运动失败，请检查锁定状态");
  const code = Number(msg.api2_status);
  if (!Number.isFinite(code) || code === 0) return base;
  const command = typeof msg.api2_command === "string" && msg.api2_command ? `${msg.api2_command} ` : "";
  const reason = API2_ERROR_EXPLANATIONS[code] || "未知错误码，请查阅睿尔曼官方 API2 错误码表";
  return `${command}失败（API2 错误码 ${code}）：${reason}。控制器原始信息：${base}`;
}
function onMotionEvent(msg: Message) {
  if (msg.type === "pose6d_error" && msg.motion) {
    if (msg.request_id === motionPending) motionPending = "";
    if (msg.request_id === stopPending || !msg.motion.busy) stopPending = "";
    applyMotion(msg.motion); state(explainMotionFailure(msg), true); update(); return;
  }
  if (msg.type !== "pose6d_motion") return;
  applyMotion(msg);
  if (msg.request_id === motionPending && !msg.busy) motionPending = "";
  if (stopPending && !msg.busy) stopPending = "";
  update();
}
function connect() {
  socket = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`);
  socket.onopen = () => {
    el("connection").textContent = "已连接"; requestToolPowerStatus(); requestContinuousStatus(); update();
  };
  socket.onclose = () => { vacuumIndicators.disconnect(); window.clearTimeout(requestTimer); pending = ""; motionPending = ""; stopPending = ""; continuousStarting = false; continuousActive = false; continuousRunId = ""; replenishActive = false; replenishOwned = false; replenishStopping = false; replenishAccepted = false; replenishRequest = ""; replenishStopRequest = ""; el("replenish-status").textContent = "连接中断"; el("replenish-detail").textContent = "补料状态未知，请确认机械臂状态"; toolPowerAvailable = false; toolPowerVoltage = null; toolPowerSetPending = ""; toolPowerSetRequested = null; toolPowerStatusPending = ""; toolPowerError = "连接中断，电源状态未知"; el("tool-power-state").textContent = toolPowerError; el("tool-power-state").dataset.error = "true"; el("connection").textContent = "未连接"; state("连接中断；持续任务将停止开启新周期，请确认实际 TCP", true); clearObservation(); update(); setTimeout(connect, 2000); };
  socket.onmessage = (event) => {
    const msg = JSON.parse(event.data);
    vacuumIndicators.receive(msg);
    if (msg.action === "material_replenish" && msg.arm === "r") {
      if (msg.type === "action_state") {
        if (["submitting", "accepted", "canceling", "cancel_requested"].includes(msg.state)) {
          if ((!replenishActive || msg.state === "submitting") && !motionSession && !motionPending) clearObservation();
          replenishActive = true;
          if (msg.state === "accepted") replenishAccepted = true;
          replenishOwned = !!replenishRequest && msg.request_id === replenishRequest;
          replenishStopping = ["canceling", "cancel_requested"].includes(msg.state)
            || (msg.state === "accepted" && replenishStopping);
          el("replenish-status").textContent = replenishStopping ? "正在停止…" : "运行中";
        } else if (["rejected", "stopped"].includes(msg.state) || (msg.state === "error" && !replenishAccepted)) {
          replenishActive = false; replenishOwned = false; replenishStopping = false; replenishAccepted = false; replenishRequest = "";
          el("replenish-status").textContent = "未完成";
          el("replenish-detail").textContent = String(msg.message || "补料请求被拒绝");
        } else if (msg.state === "cancel_rejected" || msg.state === "error") {
          replenishStopping = false;
          el("replenish-detail").textContent = String(msg.message || "停止请求未被接受，请检查机械臂");
        }
        update(); return;
      }
      if (msg.type === "action_feedback") {
        replenishActive = true;
        const feedback = msg.feedback || {};
        const remaining = Number(feedback.wait_remaining_sec);
        const stages: Record<string, string> = { validating: "检查中", approach: "前往准备位", enter_raise: "进入并上升", waiting: "等待物料", lower_exit: "下降并退出", return_home: "返回初始位" };
        el("replenish-status").textContent = stages[String(feedback.stage)] || "运行中";
        el("replenish-detail").textContent = String(feedback.detail || "补料运行中")
          + (Number.isFinite(remaining) && remaining > 0 ? ` · 等待 ${remaining.toFixed(1)} 秒` : "");
        update(); return;
      }
      if (msg.type === "action_result") {
        replenishActive = false; replenishOwned = false; replenishStopping = false; replenishAccepted = false; replenishRequest = "";
        el("replenish-status").textContent = msg.result?.success ? "已完成" : "未完成";
        el("replenish-detail").textContent = String(msg.result?.message || (msg.result?.success ? "补料完成" : "补料已停止或失败"));
        update(); return;
      }
    }
    if (msg.type === "error" && msg.request_id === replenishRequest) {
      replenishActive = false; replenishOwned = false; replenishStopping = false; replenishAccepted = false; replenishRequest = "";
      el("replenish-status").textContent = "启动失败";
      el("replenish-detail").textContent = String(msg.message || "补料启动失败");
      update(); return;
    }
    if (msg.type === "error" && msg.request_id === replenishStopRequest) {
      replenishStopRequest = ""; replenishStopping = false;
      el("replenish-detail").textContent = String(msg.message || "停止请求失败，请检查机械臂");
      update(); return;
    }
    if (msg.type === "pose6d_continuous_status") {
      const isOurStart = msg.request_id === continuousStartRequest;
      const isOurStatus = msg.request_id === continuousStatusRequest;
      const isOurRun = !!msg.run_id && (!continuousRunId || msg.run_id === continuousRunId);
      if (isOurStart || isOurStatus || isOurRun) {
        if (isOurStart && typeof msg.run_id === "string") continuousRunId = msg.run_id;
        applyContinuousStatus(msg);
        if (isOurStart) continuousStartRequest = "";
        if (isOurStatus) continuousStatusRequest = "";
        if (msg.message) state(msg.message, msg.state === "fault");
      }
      return;
    }
    if (msg.type === "pose6d_error" && msg.request_id === continuousStartRequest) {
      continuousStartRequest = ""; continuousStarting = false; continuousActive = false;
      continuousState = "fault"; el("continuous-status").textContent = "启动失败";
      el("continuous-detail").textContent = String(msg.message || "持续吸取启动失败");
      state(String(msg.message || "持续吸取启动失败"), true); update(); return;
    }
    const isContinuousEvent = !!msg.run_id && !!continuousRunId && msg.run_id === continuousRunId;
    if (isContinuousEvent && msg.type === "pose6d_error" && msg.motion) {
      onMotionEvent(msg);
      applyContinuousStatus({ type: "pose6d_continuous_status", run_id: continuousRunId, state: "fault",
        cycle: Number(msg.cycle || 0), message: String(msg.message || "运动故障，持续吸取已暂停"),
        success_count: Number(el("continuous-counts").textContent.match(/成功 (\d+)/)?.[1] || 0),
        miss_count: Number(el("continuous-counts").textContent.match(/未吸住 (\d+)/)?.[1] || 0),
        empty_count: Number(el("continuous-counts").textContent.match(/空周期 (\d+)/)?.[1] || 0) });
      state(String(msg.message || "运动故障，持续吸取已暂停"), true); return;
    }
    if (msg.type === "tool_power_state" && msg.arm === "r") {
      const isStatusResponse = msg.request_id === toolPowerStatusPending;
      const isSetResponse = msg.request_id === toolPowerSetPending;
      if (!isStatusResponse && !isSetResponse) return;
      if (isStatusResponse) toolPowerStatusPending = "";
      if (isStatusResponse && toolPowerSetPending) return;
      if (isSetResponse) { toolPowerSetPending = ""; toolPowerSetRequested = null; }
      applyToolPowerState(msg); return;
    }
    if (msg.type === "error" && (msg.request_id === toolPowerStatusPending || msg.request_id === toolPowerSetPending)) {
      if (msg.request_id === toolPowerStatusPending) toolPowerStatusPending = "";
      if (msg.request_id === toolPowerSetPending) { toolPowerSetPending = ""; toolPowerSetRequested = null; }
      toolPowerAvailable = false; toolPowerVoltage = null; toolPowerError = String(msg.message || "电源服务不可用");
      el("tool-power-state").textContent = toolPowerError; el("tool-power-state").dataset.error = "true"; update(); return;
    }
    if (msg.type === "pose6d_frames" && msg.arm === "r") { latestFrames = msg; receiveModelChoices(msg); receiveAlgorithmChoices(msg); receiveWorkspace(msg); framesReceivedAt = performance.now(); updateFrames(); return; }
    if (msg.type === "coordinate_state" && msg.arm === "r") {
      const tool = String(msg.current_tool ?? "");
      if (["tcpsuck", "tcpgrip"].includes(tool)) el<HTMLSelectElement>("controller-tool").value = tool;
      el("tool-state").textContent = `当前 ${tool || "未知"} · ${msg.motion_allowed ? "READY" : "BLOCKED"}`;
    }
    if (msg.type === "pose6d_motion" || (msg.type === "pose6d_error" && msg.motion)) onMotionEvent(msg);
    if (msg.type === "pose6d_tool_selected" && msg.request_id === pending) {
      window.clearTimeout(requestTimer); pending = ""; clearObservation();
      el<HTMLSelectElement>("controller-tool").value = msg.tool_name;
      el("tool-state").textContent = `当前 ${msg.tool_name} · 已验证匹配`;
      state(`${msg.tool_name} 已选中，请重新采集和解算`); update(); return;
    }
    if (msg.type === "pose6d_vision_progress" && (msg.request_id === pending || isContinuousEvent) && msg.observation_id === observation) {
      state(msg.message || (msg.stage === "yolo" ? "YOLO 正在检测" : "SAM2 正在分割"));
      if (msg.stage === "yolo") { visionTimingText = "YOLO 正在检测…"; renderTimings(); }
      else if (msg.stage === "sam2") {
        visionTimingText = `YOLO ${Number(msg.yolo_inference_ms || 0).toFixed(1)} ms · ${msg.detection_count} 个目标 · SAM2 正在分割…`; renderTimings();
      }
      return;
    }
    if (!isContinuousEvent && (!msg.request_id || msg.request_id !== pending)) return;
    if (!isContinuousEvent) { window.clearTimeout(requestTimer); pending = ""; }
    if (msg.type === "pose6d_error" || msg.type === "error") state(msg.message, true);
    else if (msg.type === "pose6d_capture") {
      clearObservation(); observation = msg.observation_id; el<HTMLImageElement>("rgb").src = msg.rgb; el<HTMLImageElement>("depth").src = msg.depth;
      frozenBaseCamera = msg.T_base_camera ? matrix(msg.T_base_camera) : null; receiveWorkspace(msg); updateFrames(); fitView();
      const download = el<HTMLAnchorElement>("download"); download.href = msg.rgb; download.download = `rgb-${observation}.png`; download.hidden = false;
      const objectLabel = msg.object_label || el<HTMLSelectElement>("capture-object").selectedOptions[0]?.textContent || msg.object_id;
      el("observation").textContent = `${objectLabel} · ${msg.profile} · ${msg.width}×${msg.height} · ${msg.camera_frame} · ${msg.calibration}`;
      state("图像已冻结，正在运行 YOLO 检测和 SAM 分割");
      if (!isContinuousEvent) send("pose6d_segment", { observation_id: observation });
    } else if (msg.type === "pose6d_instances" && msg.observation_id === observation) {
      instances = Array.isArray(msg.detections) ? msg.detections : [];
      mask = ""; selectedInstance = ""; el<HTMLImageElement>("instances-overview").src = msg.detection_overlay || "";
      el<HTMLImageElement>("overlay").removeAttribute("src"); el("overlay-caption").textContent = "所选实例 / 解算结果";
      const timing = msg.timings || {};
      visionTimingText = `YOLO 总计websocket往返 ${Number(timing.yolo_round_trip_ms || 0).toFixed(1)} ms（docker推理 ${Number(timing.yolo_inference_ms || 0).toFixed(1)} ms, ROS2服务 ${Number(timing.yolo_request_ms || 0).toFixed(1)} ms）\nSAM 总计websocket往返 ${Number(timing.sam_round_trip_ms || 0).toFixed(1)} ms（共享图像处理 ${Number(timing.sam_image_ms || 0).toFixed(1)} + 所有实例解算 ${Number(timing.sam_predict_ms_total || 0).toFixed(1)} ms）`;
      renderTimings();
      const list = el("instance-list"); list.replaceChildren();
      if (!instances.length) { const empty = document.createElement("p"); empty.textContent = "YOLO 没有检测到目标"; list.append(empty); }
      for (const item of instances) {
        const button = document.createElement("button"); button.type = "button"; button.className = "pose-instance";
        button.dataset.instanceId = item.instance_id;
        button.disabled = item.status !== "ok" || Number(item.valid_depth_pixels) < 4;
        button.textContent = `#${item.detection_id} · ${item.class_name} · ${Number(item.confidence).toFixed(2)} · SAM ${item.status === "ok" ? `${Number(item.sam_score).toFixed(2)} / ${Number(item.sam_predict_ms).toFixed(1)} ms` : "失败"} · ${item.mask_pixels} px`;
        button.title = `${item.instance_id} · ${item.message || `${item.bbox.join(", ")} · 有效深度 ${item.valid_depth_pixels} px`}`;
        button.onclick = () => { selectedInstance = item.instance_id; mask = ""; maskPreview = ""; maskPreviewCaption = `#${item.detection_id} · SAM 实例`;
          el<HTMLImageElement>("overlay").removeAttribute("src"); el("overlay-caption").textContent = `#${item.detection_id} · SAM 实例`; el<HTMLInputElement>("mask").value = ""; clearReview();
          for (const row of Array.from(list.querySelectorAll("button"))) row.dataset.selected = String(row === button);
          send("pose6d_preview", { observation_id: observation, instance_id: selectedInstance }); state("正在预览所选 SAM 实例"); };
        list.append(button);
      }
      state(msg.status === "ok" || msg.status === "partial" ? `分割完成：${instances.length} 个 YOLO 目标` : msg.message, msg.status === "error");
    } else if (msg.type === "pose6d_instance_preview" && msg.observation_id === observation && msg.instance_id === selectedInstance) {
      maskPreview = msg.preview; maskPreviewCaption = `#${instances.find(item => item.instance_id === selectedInstance)?.detection_id} · SAM 实例`;
      el<HTMLImageElement>("overlay").src = maskPreview;
      state(`已选择 ${selectedInstance} · 前景 ${msg.mask_pixels} px · 有效深度 ${msg.valid_depth_pixels} px`);
    } else if (msg.type === "pose6d_result" && msg.observation_id === observation) {
      if (isContinuousEvent && typeof msg.instance_id === "string") {
        selectedInstance = msg.instance_id;
        for (const row of Array.from(el("batch-results").querySelectorAll<HTMLButtonElement>("button[data-instance-id]"))) {
          row.dataset.selected = String(row.dataset.instanceId === selectedInstance);
        }
      }
      const historyLink = el<HTMLAnchorElement>("history-result");
      if (typeof msg.history_id === "string" && /^\d+$/.test(msg.history_id)) {
        historyLink.href = `/6d_pose_history/${msg.history_id}/`; historyLink.hidden = false;
        historyLink.textContent = msg.archive_status === "failed" ? "本次历史归档失败" : "查看本次历史";
      }
      showScorePreview(msg);
      const algorithmTimings = msg.algorithm_timings || {};
      if (Number.isFinite(Number(algorithmTimings.round_trip_ms))) {
        const parts = [`docker推理 ${Number(algorithmTimings.inference_ms ?? algorithmTimings.round_trip_ms).toFixed(1)} ms`];
        if (Number.isFinite(Number(algorithmTimings.registration_ms))) parts.push(`docker核心register推理 ${Number(algorithmTimings.registration_ms).toFixed(1)} ms`);
        if (Number.isFinite(Number(algorithmTimings.score_vis_ms))) parts.push(`vis_score生成 ${Number(algorithmTimings.score_vis_ms).toFixed(1)} ms`);
        algorithmTimingText = `${msg.algorithm_label || msg.algorithm || "算法"} 总计websocket往返 ${Number(algorithmTimings.round_trip_ms).toFixed(1)} ms (${parts.join(", ")})`;
      } else algorithmTimingText = "";
      renderTimings();
      if (msg.T_base_camera) frozenBaseCamera = matrix(msg.T_base_camera);
      receiveWorkspace(msg);
      const waypoints = msg.motion_waypoints || {};
      prepareDistanceMm = Number(waypoints.prepare_distance_mm ?? 40);
      secondPrepareDistanceMm = Number(waypoints.second_prepare_distance_mm ?? 5);
      contactOffsetMm = Number(waypoints.contact_offset_mm ?? 0);
      liftHeightMm = Number(waypoints.lift_height_mm ?? 50);
      placeJointDegrees = Array.isArray(waypoints.place_joint_degrees) && waypoints.place_joint_degrees.length === 6
        && waypoints.place_joint_degrees.every(Number.isFinite) ? waypoints.place_joint_degrees : [];
      el("prepare-legend").textContent = `准备位 +${prepareDistanceMm.toFixed(0)} mm（紫）`;
      el<HTMLButtonElement>("prepare").textContent = `移动到 +${prepareDistanceMm.toFixed(0)} mm 准备位`;
      const configuredHome = waypoints.home_joint_degrees;
      const yamlHome = Array.isArray(configuredHome) && configuredHome.length === 6 && configuredHome.every(Number.isFinite);
      const homeLabel = yamlHome ? "初始姿态（YAML）" : "控制器初始姿态";
      const homeDescription = yamlHome ? `初始关节角 [${configuredHome.map((value: number) => value.toFixed(3)).join(", ")}]°；` : "";
      const minimumLiftMm = Number(waypoints.minimum_lift_height_mm ?? liftHeightMm);
      const approachBlendPercent = Number(waypoints.approach_blend_radius_percent ?? 100);
      const liftBlendPercent = Number(waypoints.lift_home_blend_radius_percent ?? 0);
      const homeBlendPercent = Number(waypoints.home_place_blend_radius_percent ?? 0);
      const configuredVia = waypoints.home_place_via_joint_degrees;
      const viaJoints = Array.isArray(configuredVia) && configuredVia.length === 6
        && configuredVia.every(Number.isFinite) ? configuredVia as number[] : [];
      const viaBlendPercent = Number(waypoints.home_place_via_blend_radius_percent ?? homeBlendPercent);
      const viaDescription = viaJoints.length
        ? ` → 中间 MOVEJ [${viaJoints.map(value => value.toFixed(3)).join(", ")}]°（blend ${viaBlendPercent}%）`
        : "";
      el("auto-path").textContent = `自动路径：${prepareDistanceMm.toFixed(0)} → ${secondPrepareDistanceMm.toFixed(0)} → ${(-contactOffsetMm).toFixed(0)} mm（接近 blend ${approachBlendPercent}%）并停稳；BASE +Z 提升 ${liftHeightMm.toFixed(0)} mm（实测至少 ${minimumLiftMm.toFixed(0)} mm，blend ${liftBlendPercent}%）；${homeDescription}提升中确认吸住后 MOVEJ 经初始姿态（blend ${homeBlendPercent}%）${viaDescription} → 放置位并停稳，关节角 ${placeJointDegrees.length ? `[${placeJointDegrees.map(value => value.toFixed(3)).join(", ")}]°` : "未配置"} → 关闭吸盘 → MOVEJ 回初始姿态；未吸住则到初始姿态后关闭吸盘`;
      draw(msg); resultId = msg.result_id; motionReady = msg.motion_ready; motionState = "review";
      const cupMm = Number(msg.suction?.cup_diameter_m ?? .01) * 1000;
      el("cup-info").textContent = `吸盘实物直径 ${cupMm.toFixed(1)} mm，细线圈表示人工标注接触区域。`;
      const select = el<HTMLSelectElement>("grasp"); select.replaceChildren(...graspOptions(msg.grasps));
      if (!select.value && select.options.length) select.options[0].selected = true;
      highlight();
      el<HTMLInputElement>("review").disabled = !msg.grasps.some((g: Message) => g.workspace_valid === true) || !motionReady;
      if (msg.overlay) { el<HTMLImageElement>("overlay").src = msg.overlay; el("overlay-caption").textContent = selectedInstance ? `#${instances.find(item => item.instance_id === selectedInstance)?.detection_id} · 解算结果` : "解算结果"; }
      el("warning").textContent = `${msg.screening.status}${msg.screening.warning ? ` · ${msg.screening.warning}` : ""}`;
      const hasWaprCandidateScores = [msg.within_group, msg.between_group].every(value =>
        Number.isFinite(value) && typeof value === "number");
      const scoreLabel = `${msg.algorithm_label || "FoundationPose"} · ${msg.score_type || "score"}: ${Number(msg.score).toFixed(4)}`;
      const reliabilityNote = msg.pose_reliable === false
        ? ` · 6D低可靠（within_group ${Number(msg.within_group).toFixed(3)} < ${Number(msg.reliability_threshold).toFixed(3)}；所有吸取方式均按不可靠显示）`
        : "";
      el("pose-score").textContent = (hasWaprCandidateScores
        ? `${scoreLabel} · within_group ${msg.within_group.toFixed(3)} · between_group ${msg.between_group.toFixed(3)}`
        : scoreLabel) + reliabilityNote;
      el("metrics").textContent = JSON.stringify(msg.screening.metrics, null, 2);
      el("motion").textContent = msg.motion_reason;
      el("cup-info").textContent = msg.suction_available === false
        ? "该模型尚未标注吸盘接触区域；当前仅提供 6D 位姿计算与审阅，运动控制已禁用。"
        : `吸盘实物直径 ${cupMm.toFixed(1)} mm，细线圈表示人工标注接触区域。`;
      state(`${msg.algorithm_label || "FoundationPose"} 解算完成，请复核模型、告警和吸盘方向`);
    } else if (msg.type === "pose6d_batch_result" && msg.observation_id === observation) {
      const section = el("batch-section"); section.hidden = false;
      const timings = msg.timings || {};
      const batchMs = Number(timings.round_trip_ms || 0);
      const n = msg.instance_count || 1;
      const avgMs = (Number(timings.registration_ms || 0) / n).toFixed(0);
      el("batch-timings").textContent = `${n} 个实例 · 批量往返 ${batchMs.toFixed(1)} ms · WAPR核心 ${Number(timings.registration_ms || 0).toFixed(1)} ms · 平均 ${avgMs} ms/实例` +
        (timings.chunk_size ? ` · 分批 ${timings.chunk_size}` : "") +
        (Number.isFinite(Number(timings.peak_gpu_allocated_bytes)) ? ` · 峰值显存 ${(Number(timings.peak_gpu_allocated_bytes) / 1048576).toFixed(0)} MB` : "");
      const container = el("batch-results");
      container.replaceChildren(...(msg.results || []).map((item: Message) => {
        const btn = document.createElement("button");
        btn.className = "pose-instance";
        btn.dataset.instanceId = item.instance_id;
        btn.dataset.status = item.status;
        btn.dataset.selectionStatus = String(item.selection_status || "");
        btn.dataset.selected = String(item.instance_id === selectedInstance);
        btn.dataset.suctionReady = String(item.suction_ready === true);
        btn.dataset.suctionCandidateReady = String(item.suction_candidate_ready === true);
        btn.dataset.poseReliable = String(item.pose_reliable !== false);
        btn.dataset.screeningStatus = String(item.screening_status || "unknown");
        const det = instances.find(i => i.instance_id === item.instance_id);
        const detId = det?.detection_id ?? "?";
        const idLabel = document.createElement("strong");
        idLabel.className = "pose-instance-id";
        idLabel.textContent = `#${detId}`;
        btn.append(idLabel);
        if (item.status === "ok") {
          const format = (value: unknown, digits: number) =>
            typeof value === "number" && Number.isFinite(value) ? value.toFixed(digits) : "—";
          const score = document.createElement("span");
          score.textContent = ` · score_6d ${format(item.score, 4)} · within_group ${format(item.within_group, 3)} · between_group ${format(item.between_group, 3)}`;
          btn.append(score);
          if (item.selection_status === "deprecated") {
            const deprecated = document.createElement("span");
            deprecated.className = "pose-instance-unreliable";
            deprecated.textContent = ` · 已淘汰：within_group < ${Number(item.reliability_threshold).toFixed(3)}，不进入吸取筛选`;
            btn.append(deprecated);
          } else if (item.suction_ready === true) {
            const ready = document.createElement("span");
            ready.className = "pose-instance-ready";
            ready.textContent = item.suction_collision_status === "unknown"
              ? ` · 吸取可用 · 通道未知（已标记） · roll ${Number(item.suction_roll_degrees).toFixed(0)}°`
              : ` · 吸取可用 · roll ${Number(item.suction_roll_degrees).toFixed(0)}°`;
            btn.append(ready);
            if (item.screening_status !== "pass_screening") {
              const screening = document.createElement("span");
              screening.className = "pose-instance-screening-note";
              screening.textContent = ` · screening ${item.screening_status || "unknown"}（仅诊断）`;
              btn.append(screening);
            }
          } else if (item.pose_reliable === false) {
            const unreliable = document.createElement("span");
            unreliable.className = "pose-instance-unreliable";
            unreliable.textContent = ` · 6D低可靠，吸取方式不可靠（within_group < ${Number(item.reliability_threshold).toFixed(3)}）`;
            btn.append(unreliable);
          } else if (item.suction_candidate_ready === true) {
            const screening = document.createElement("span");
            screening.className = "pose-instance-screening-warning";
            screening.textContent = " · 吸取候选暂不可执行";
            btn.append(screening);
          } else if (item.selection_status === "no_candidate" || item.selection_status === "unavailable") {
            const rejected = document.createElement("span");
            rejected.className = "pose-instance-screening-warning pose-instance-rejection-details";
            rejected.textContent = explainSuctionRejection(item).map(reason => `淘汰明细：${reason}`).join("\n");
            btn.append(rejected);
          }
          if (item.score_preview_available === true && item.archive_status === "complete"
              && typeof item.history_id === "string" && /^\d+$/.test(item.history_id)) {
            const scorePreview = document.createElement("img");
            scorePreview.className = "pose-batch-score-preview";
            scorePreview.alt = `#${detId} WAPR 最高分候选 vis_score`;
            scorePreview.loading = "lazy";
            scorePreview.src = `/6d_pose_history/api/records/${item.history_id}/preview/score`;
            btn.append(scorePreview);
          }
        } else {
          btn.append(document.createTextNode(` · 失败: ${item.reason || "unknown"}`));
        }
        btn.disabled = item.status !== "ok" || item.selection_status === "deprecated";
        btn.title = item.pose_reliable === false
          ? `${item.instance_id} · within_group ${item.within_group} 低于可靠性阈值 ${item.reliability_threshold}：位姿已淘汰，不参与后续吸取筛选`
          : item.suction_ready === true
          ? `${item.instance_id} · ${item.suction_grasp_id || "存在可用吸取方式"}：接触位和准备位 IK 可达、workspace 通过、吸取通道 ${item.suction_collision_status || "unknown"}、roll=${item.suction_roll_degrees}° · 自动模式可选${item.screening_status && item.screening_status !== "pass_screening" ? ` · screening=${item.screening_status}（仅诊断）` : ""}`
          : item.selection_status === "no_candidate" || item.selection_status === "unavailable"
          ? `${item.instance_id}\n${explainSuctionRejection(item).join("\n")}`
          : `${item.instance_id} · 点击加载该 WAPR 位姿并审阅吸取方式`;
        btn.onclick = () => {
          if (item.status !== "ok" || item.selection_status === "deprecated") return;
          selectedInstance = item.instance_id; mask = ""; maskPreview = "";
          clearReview();
          for (const row of Array.from(el("instance-list").querySelectorAll<HTMLButtonElement>("button[data-instance-id]"))) {
            row.dataset.selected = String(row.dataset.instanceId === selectedInstance);
          }
          for (const row of Array.from(container.querySelectorAll<HTMLButtonElement>("button[data-instance-id]"))) {
            row.dataset.selected = String(row.dataset.instanceId === selectedInstance);
          }
          send("pose6d_batch_select", { observation_id: observation, instance_id: selectedInstance });
          state(`正在加载 #${detId} 的 WAPR 批量位姿…`);
        };
        return btn;
      }));
      state(`WAPR 批量推理完成：${msg.instance_count} 个实例，耗时 ${batchMs.toFixed(0)} ms`);
    }
    update();
  };
}
el<HTMLButtonElement>("capture").onclick = () => { const objectId = el<HTMLSelectElement>("capture-object").value; clearObservation(); send("pose6d_capture", { object_id: objectId }); state("正在采集"); };
el<HTMLSelectElement>("object").onchange = () => {
  clearReview();
  if (maskPreview) el<HTMLImageElement>("overlay").src = maskPreview;
  else el<HTMLImageElement>("overlay").removeAttribute("src");
  el("overlay-caption").textContent = maskPreviewCaption;
  state(observation ? "解算 OBJ 已切换，可使用当前图像和 Mask 重新解算" : "解算 OBJ 已切换，请先采集并分割");
  update();
};
el<HTMLSelectElement>("algorithm").onchange = () => {
  clearReview();
  if (maskPreview) el<HTMLImageElement>("overlay").src = maskPreview;
  else el<HTMLImageElement>("overlay").removeAttribute("src");
  state(observation ? "位姿算法已切换，可用当前图像和 Mask 重新解算" : "位姿算法已切换，请先采集并分割");
  update();
};
el<HTMLButtonElement>("apply-tool").onclick = () => {
  const tool = el<HTMLSelectElement>("controller-tool").value;
  clearObservation(); send("pose6d_select_tool", { tool_name: tool }); state(`正在切换到 ${tool}`);
};
el<HTMLInputElement>("mask").onchange = async (event) => {
  const file = (event.target as HTMLInputElement).files?.[0], revision = ++maskRevision, captured = observation;
  mask = ""; selectedInstance = ""; maskPreview = ""; maskPreviewCaption = "手工 Mask"; clearReview(); el<HTMLImageElement>("overlay").removeAttribute("src"); el("overlay-caption").textContent = "手工 Mask";
  for (const button of Array.from(el("instance-list").querySelectorAll("button"))) button.dataset.selected = "false";
  update(); if (!file) return;
  if (file.size > 5 * 1024 * 1024) { state("Mask 文件过大", true); return; }
  try { const data = await new Promise<string>((resolve, reject) => { const reader = new FileReader(); reader.onload = () => resolve(String(reader.result)); reader.onerror = reject; reader.readAsDataURL(file); });
    if (revision !== maskRevision || !captured || captured !== observation) return; mask = data.split(",", 2)[1] || ""; maskPreview = data; el<HTMLImageElement>("overlay").src = data; state("Mask 已选择"); update();
  } catch { if (revision === maskRevision) state("Mask 读取失败", true); }
};
el<HTMLButtonElement>("infer").onclick = () => { const algorithm = el<HTMLSelectElement>("algorithm").value; clearScorePreview(); send("pose6d_infer", { algorithm, object_id: el<HTMLSelectElement>("object").value, observation_id: observation, ...(mask ? { mask_png: mask } : { instance_id: selectedInstance }) }); state(`正在使用 ${el<HTMLSelectElement>("algorithm").selectedOptions[0]?.textContent || algorithm} 解算位姿`); };
el<HTMLButtonElement>("batch-infer").onclick = () => { clearReview(); send("pose6d_batch_infer", { object_id: el<HTMLSelectElement>("object").value, observation_id: observation }); state("正在运行 WAPR 批量推理…"); };
el<HTMLSelectElement>("grasp").onchange = highlight;
for (const id of ["show-tangent", "show-camera", "show-tool", "show-prepare", "show-workspace"]) el<HTMLInputElement>(id).onchange = showLayers;
el<HTMLButtonElement>("fit-view").onclick = fitView;
el<HTMLInputElement>("review").onchange = update;
el<HTMLInputElement>("tool-power").onchange = (event) => setToolPower((event.target as HTMLInputElement).checked);
el<HTMLButtonElement>("prepare").onclick = () => sendMotion("prepare", { observation_id: observation, result_id: resultId, grasp_id: el<HTMLSelectElement>("grasp").value, review_confirmed: true, warning_confirmed: true });
el<HTMLButtonElement>("minus").onclick = () => sendMotion("jog", { session_id: motionSession, step_mm: -Math.abs(Number(el<HTMLInputElement>("step").value)) });
el<HTMLButtonElement>("plus").onclick = () => sendMotion("jog", { session_id: motionSession, step_mm: Math.abs(Number(el<HTMLInputElement>("step").value)) });
el<HTMLButtonElement>("auto-suction").onclick = () => sendMotion("auto_suction", { session_id: motionSession });
el<HTMLButtonElement>("stop-motion").onclick = () => sendMotion("stop", { session_id: motionSession });
el<HTMLButtonElement>("close-motion").onclick = () => {
  sendMotion("close", { session_id: motionSession });
  state("正在关闭运动会话…");
};
el<HTMLButtonElement>("continuous-toggle").onclick = startOrStopContinuous;
el<HTMLButtonElement>("replenish-start").onclick = () => {
  if (!socket || socket.readyState !== WebSocket.OPEN || replenishActive) return;
  replenishRequest = crypto.randomUUID(); replenishActive = true; replenishOwned = true; replenishStopping = false; replenishAccepted = false;
  el("replenish-status").textContent = "正在启动…";
  el("replenish-detail").textContent = "正在请求补料轨迹";
  socket.send(JSON.stringify({ type: "material_replenish", request_id: replenishRequest })); update();
};
el<HTMLButtonElement>("replenish-stop").onclick = () => {
  if (!socket || socket.readyState !== WebSocket.OPEN || !replenishOwned || replenishStopping) return;
  replenishStopping = true;
  el("replenish-status").textContent = "正在停止…";
  replenishStopRequest = crypto.randomUUID();
  socket.send(JSON.stringify({ type: "cancel_action", arm: "r", action: "material_replenish", request_id: replenishStopRequest })); update();
};
window.setInterval(() => requestToolPowerStatus(), 5000);
connect(); update();
