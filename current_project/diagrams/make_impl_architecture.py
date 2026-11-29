#!/usr/bin/env python3
"""직접 구현하는 부분의 시스템 아키텍처(impl_architecture.png)를 그린다.

사용(current_project/ 에서): python3 diagrams/make_impl_architecture.py
- 박스의 [A]~[I] 배지는 sys_architecture_scope.png의 표시 영역 ID와 같다.
- 박스 안 IN/OUT은 implementation_files.md 4장의 입출력 규격을 줄인 것이다.
  Raw = 관측 원본, Plan = 장면 배치, Task = 작업 진행 상태 (모두 datatypes.py)
"""
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
DST = ROOT / "impl_architecture.png"

REG = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
BLD = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"


def F(path, size):
    try:
        return ImageFont.truetype(path, size, index=2)
    except OSError:
        return ImageFont.truetype(path, size)


F_TITLE, F_BODY, F_LABEL, F_BADGE, F_CLUS = F(BLD, 32), F(REG, 27), F(REG, 25), F(BLD, 34), F(BLD, 34)

IMPL = ((255, 243, 191), (245, 159, 0))
REUSE = ((233, 236, 239), (134, 142, 150))
RED, GREEN, INK, GRAY = (201, 42, 42), (43, 138, 62), (33, 37, 41), (73, 80, 87)

W, H = 3000, 3250
img = Image.new("RGB", (W, H), "white")
d = ImageDraw.Draw(img)


def tw(text, font):
    return d.textlength(text, font=font)


def wrap(text, font, width):
    """공백 기준으로 줄바꿈하되, 공백이 없는 긴 한글은 글자 단위로 자른다."""
    out, cur = [], ""
    for word in text.split(" "):
        trial = word if not cur else cur + " " + word
        if tw(trial, font) <= width:
            cur = trial
            continue
        if cur:
            out.append(cur)
        cur = word
        while tw(cur, font) > width:
            k = len(cur)
            while k > 1 and tw(cur[:k], font) > width:
                k -= 1
            out.append(cur[:k])
            cur = cur[k:]
    if cur:
        out.append(cur)
    return out


class Box:
    PAD = 16

    def __init__(self, x, y, w, badge, title, rows, colors=IMPL, dashed=False):
        self.x, self.y, self.w = x, y, w
        self.badge, self.title, self.colors, self.dashed = badge, title, colors, dashed
        inner = w - 2 * self.PAD
        self.rows = []  # (kind, [lines])
        for kind, text in rows:
            indent = 74 if kind in ("IN", "OUT") else 0
            self.rows.append((kind, wrap(text, F_BODY, inner - indent)))
        title_x = (62 if badge else 0)
        self.title_lines = wrap(title, F_TITLE, inner - title_x)
        self.h = (self.PAD * 2 + 42 * len(self.title_lines)
                  + sum(36 * len(ls) + 6 for _, ls in self.rows))

    @property
    def cx(self):
        return self.x + self.w // 2

    @property
    def bottom(self):
        return self.y + self.h

    @property
    def right(self):
        return self.x + self.w

    @property
    def cy(self):
        return self.y + self.h // 2

    def draw(self):
        bg, edge = self.colors
        box = [self.x, self.y, self.right, self.bottom]
        d.rectangle(box, fill=bg, outline=edge, width=4)
        if self.dashed:
            dashed_rect(box, edge)
        x0, y = self.x + self.PAD, self.y + self.PAD
        if self.badge:
            d.rounded_rectangle([x0, y + 1, x0 + 44, y + 41], radius=8, fill=edge)
            d.text((x0 + 22, y + 22), self.badge, font=F_BADGE, fill=(0, 0, 0), anchor="mm")
        tx = x0 + (62 if self.badge else 0)
        for line in self.title_lines:
            d.text((tx, y), line, font=F_TITLE, fill=INK)
            y += 42
        for kind, lines in self.rows:
            if kind in ("IN", "OUT"):
                d.text((x0, y + 2), kind, font=F_LABEL, fill=RED if kind == "IN" else GREEN)
            for line in lines:
                d.text((x0 + (74 if kind in ("IN", "OUT") else 0), y), line, font=F_BODY, fill=INK)
                y += 36
            y += 6


def dashed_rect(box, color, dash=18, gap=12, width=4):
    x0, y0, x1, y1 = box
    d.rectangle(box, outline=(255, 255, 255), width=width + 1)
    for (a, b, horiz) in ((x0, x1, True), (y0, y1, False)):
        pos = a
        while pos < b:
            end = min(pos + dash, b)
            if horiz:
                d.line([(pos, y0), (end, y0)], fill=color, width=width)
                d.line([(pos, y1), (end, y1)], fill=color, width=width)
            else:
                d.line([(x0, pos), (x0, end)], fill=color, width=width)
                d.line([(x1, pos), (x1, end)], fill=color, width=width)
            pos += dash + gap


def cluster(x0, y0, x1, y1, label):
    dashed_rect([x0, y0, x1, y1], (134, 142, 150), dash=22, gap=14, width=3)
    d.text((x0 + 18, y0 + 10), label, font=F_CLUS, fill=GRAY)


def head(p, q, color, size=20):
    """p -> q 방향 화살촉(q 끝)."""
    import math
    ang = math.atan2(q[1] - p[1], q[0] - p[0])
    pts = [q,
           (q[0] - size * math.cos(ang - 0.45), q[1] - size * math.sin(ang - 0.45)),
           (q[0] - size * math.cos(ang + 0.45), q[1] - size * math.sin(ang + 0.45))]
    d.polygon(pts, fill=color)


def arrow(points, end=True, start=False, dashed=False, color=GRAY, width=4):
    if dashed:
        for a, b in zip(points, points[1:]):
            import math
            L = math.dist(a, b)
            n = int(L // 22)
            for k in range(0, n, 2):
                p0 = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
                p1 = (a[0] + (b[0] - a[0]) * (k + 1) / n, a[1] + (b[1] - a[1]) * (k + 1) / n)
                d.line([p0, p1], fill=color, width=width)
    else:
        d.line(points, fill=color, width=width, joint="curve")
    if end:
        head(points[-2], points[-1], color)
    if start:
        head(points[1], points[0], color)


def label(x, y, text, anchor="la", font=F_LABEL, width=None):
    lines = wrap(text, font, width) if width else text.split("\n")
    if "\n" in text and width:
        lines = [l for part in text.split("\n") for l in wrap(part, font, width)]
    lh = 31
    widest = max(tw(l, font) for l in lines)
    if anchor[0] == "m":
        x -= widest / 2
    elif anchor[0] == "r":
        x -= widest
    d.rectangle([x - 6, y - 3, x + widest + 6, y + lh * len(lines) + 1], fill="white")
    for k, line in enumerate(lines):
        d.text((x, y + k * lh), line, font=font, fill=INK)


# ============================== 레이아웃 ==============================
C1, C2, C3, CW = 40, 980, 1920, 740  # 열 x, 열 너비

# --- 행 0: 호스트 (A) ---
y = 40
runs = Box(C1, y + 62, CW, "I", "runs/<실험>/", [
    ("IN", "train/eval 스크립트의 기록"),
    ("OUT", "model.zip · progress.csv · eval.json")])
pkg = Box(C2, y + 62, CW, "B", "package.xml · setup.py · setup.cfg", [
    ("IN", "src/so_arm_rl 소스"),
    ("OUT", "/ros2_ws 오버레이 설치 (colcon)")])
rowA_bottom = max(runs.bottom, pkg.bottom)
cluster(20, y, 2710, rowA_bottom + 24, "호스트 · current_project/src/so_arm_rl   [A]")

# --- 행 1: PPO (C) ---
y1 = rowA_bottom + 24 + 110
train = Box(C2, y1 + 62, CW, "C", "train_ppo.py · eval_ppo.py", [
    ("IN", "ppo_*.yaml · rl_env.yaml · (평가) model.zip"),
    ("OUT", "runs/ 파일 · 성공 n/N")])
checks = Box(C3, y1 + 62, CW, "C", "check_env.py · scripted_policy_check.py", [
    ("IN", "작업 이름 · 시나리오 이름"),
    ("OUT", "PASS/FAIL · 재현성 오차")])
rowC_bottom = max(train.bottom, checks.bottom)
cluster(C2 - 20, y1, C3 + CW + 20, rowC_bottom + 24, "프로세스 A · SB3 PPO 학습·평가   [C]")

# --- 행 2: 환경 (D) ---
y2 = rowC_bottom + 24 + 130
env = Box(C2, y2, C3 + CW - C2, "D", "env.py  (SoArmRosEnv)", [
    ("IN", "a[4] ∈ [-1, 1] · seed"),
    ("OUT", "obs[26] · reward · terminated · truncated · info")])

# --- 행 3: D 보조 모듈(왼쪽 열), E 어댑터(가운데·오른쪽 열) ---
y3 = env.bottom + 150
scene = Box(C1, y3 + 62, CW, "D", "scene.py", [
    ("IN", "task · seed"), ("OUT", "Plan {cube_poses, goal_xyz, tray}")])
obs = Box(C1, scene.bottom + 70, CW, "D", "observation.py", [
    ("IN", "Raw · Plan · Task"), ("OUT", "obs float32[26]")])
tasks = Box(C1, obs.bottom + 70, CW, "D", "tasks/ (base · pick_place · stack)", [
    ("IN", "Raw · Plan · 이전 Task"),
    ("OUT", "Task {reward, success, failed, phase, hold_s}")])
types = Box(C1, tasks.bottom + 70, CW, "D", "datatypes.py (공용)", [
    ("", "Raw {t, q[6], dq[6], cubes{이름: p[3], quat[4], v[3], w[3]}}"),
    ("", "Plan · Task 정의. 모든 모듈이 import")], dashed=True)
cluster(20, y3, C1 + CW + 20, types.bottom + 24, "프로세스 A · Gymnasium 작업 환경   [D]")

act = Box(C2, y3 + 62, CW, "E", "action_mapping.py", [
    ("IN", "a[4] · Raw"),
    ("OUT", "q_target[6] (rad) · flags {clipped, ik_fail}")])
kin = Box(C2, act.bottom + 90, CW, "E", "kinematics.py (_PinocchioIK 래퍼)", [
    ("IN", "q{관절: rad} · 목표 xyz[3]"),
    ("OUT", "ee_xyz[3] · q_goal 또는 None")])
sim = Box(C3, y3 + 62 + 56, CW, "E", "sim_manager.py", [
    ("IN", "reset(seed, Plan) · advance(n_ctrl)"),
    ("OUT", "ok · t_sim")])
ros = Box(C3, sim.bottom + 70, CW, "E", "ros_interface.py", [
    ("IN", "q_target[6] · 구독 토픽 4개"),
    ("OUT", "Raw · 발행 joint_trajectory")])
cluster(C2 - 20, y3, C3 + CW + 20, max(kin.bottom, ros.bottom) + 24,
        "프로세스 A · ROS 2 어댑터   [E]")
# 공유 rclpy Node 묶음
node_rect = [C3 - 12, sim.y - 52, C3 + CW + 12, ros.bottom + 14]
dashed_rect(node_rect, GRAY, dash=10, gap=8, width=3)
d.text((C3, node_rect[1] + 8), "공유 rclpy Node", font=F_LABEL, fill=GRAY)

rowE_bottom = max(kin.bottom, ros.bottom, types.bottom) + 24

# --- 행 4: 프로세스 B (G, H) ---
# 어댑터에서 내려오는 연결선이 D 열을 가로지르지 않도록 D 열 아래에 버스를 둔다.
yb1 = rowE_bottom + 150
yb2 = yb1 + 85
y4 = yb2 + 45
ctrl = Box(C1, y4 + 110, CW, "", "so_arm_controller · joint_state_broadcaster",
           [("", "재사용 (수정 없음)")], REUSE)
mj = Box(C2, y4 + 110, CW, "", "mujoco_ros2_control (SO-101 · 큐브 3개 · 트레이)",
         [("", "재사용 (수정 없음)")], REUSE)
plg = Box(C3, y4 + 110, CW, "", "FreeJointStatePublisherPlugin",
          [("", "재사용 (수정 없음)")], REUSE)
rowG1_bottom = max(ctrl.bottom, mj.bottom, plg.bottom)
launch = Box(C1, rowG1_bottom + 150, C2 + CW - C1, "G", "launch/rl_sim.launch.py", [
    ("IN", "launch 인자 (기본값 고정)"), ("OUT", "위의 재사용 노드 기동")])
yaml_ = Box(C3, rowG1_bottom + 150, CW, "H", "mujoco_free_joint_plugin.yaml", [
    ("IN", "—"), ("OUT", "body_names · frame_id · topic 파라미터")])
rowG2_bottom = max(launch.bottom, yaml_.bottom)
cluster(20, y4 - 20, C3 + CW + 20, rowG2_bottom + 24, "프로세스 B   [G] [H]")

# 박스 그리기
for b in (runs, pkg, train, checks, env, scene, obs, tasks, types, act, kin, sim, ros,
          ctrl, mj, plg, launch, yaml_):
    b.draw()

# ============================== 화살표 ==============================
# pkg -> train (빌드 후 실행)
px = pkg.x + 600  # 클러스터 라벨을 피해 오른쪽에서 내려보낸다
arrow([(px, pkg.bottom), (px, train.y)], dashed=True)
label(px + 14, (pkg.bottom + train.y) // 2 - 16, "colcon 빌드 후 실행")
# train -> runs
yy = train.y + 40
arrow([(train.x, yy), (runs.cx, yy), (runs.cx, runs.bottom)])
label(runs.cx + 14, runs.bottom + 22, "체크포인트 · CSV · JSON 기록")
# train <-> env
arrow([(train.cx, train.bottom), (train.cx, env.y)], start=True)
label(train.cx + 16, train.bottom + 36, "a[4]  ⇄  obs · reward\nterminated · truncated · info")
# checks -> env
arrow([(checks.cx, checks.bottom), (checks.cx, env.y)])
label(checks.cx + 16, checks.bottom + 36, "reset / step 호출")

# env -> D 보조 모듈 (왼쪽 버스)
bus = (C1 + CW + C2) // 2
arrow([(env.x, env.cy), (bus, env.cy), (bus, tasks.cy)], end=False)
for b, txt in ((scene, "seed → Plan"), (obs, "Raw·Plan·Task\n→ obs[26]"), (tasks, "Raw·Plan·Task\n→ Task'")):
    arrow([(bus, b.cy), (b.right, b.cy)])
    label(bus, b.cy - 62, txt, anchor="mm", font=F(REG, 22))
# env -> act
ax = act.x + 580  # 클러스터 라벨을 피한다
arrow([(ax, env.bottom), (ax, act.y)], end=True)
label(ax + 14, env.bottom + 40, "a[4] · Raw\n→ q_target[6]")
# act -> kin
arrow([(kin.cx, act.bottom), (kin.cx, kin.y)])
label(kin.cx + 14, act.bottom + 22, "xyz · q → q_goal")
# env -> sim
arrow([(sim.cx, env.bottom), (sim.cx, node_rect[1])])
label(sim.cx + 14, env.bottom + 40, "reset(seed, Plan)\nadvance(n_ctrl)")
# env -> ros (오른쪽 버스)
rbus = C3 + CW + 40
arrow([(env.right, env.cy), (rbus, env.cy), (rbus, ros.cy), (ros.right, ros.cy)])
label(rbus + 14, env.cy + 20, "publish(q_target[6])\nget_raw() → Raw", font=F(REG, 24))
# sim - ros
arrow([(sim.cx, sim.bottom), (sim.cx, ros.y)], start=True, dashed=True)

# 공유 rclpy Node -> 재사용 노드 (토픽 + 서비스)
nb = node_rect[3]
x_ctrl, x_mj, x_plg = C3 + 140, C3 + 420, C3 + 640
cx_in = ctrl.x + 560
arrow([(x_ctrl, nb), (x_ctrl, yb1), (cx_in, yb1), (cx_in, ctrl.y)], start=True)
label(cx_in + 20, yb1 - 98,
      "토픽 pub  /so_arm_controller/joint_trajectory  (JointTrajectory)\n"
      "토픽 sub  /joint_states · /so_arm_controller/controller_state\n"
      "서비스  switch_controller")
arrow([(x_mj, nb), (x_mj, yb2), (mj.cx, yb2), (mj.cx, mj.y)], start=True)
label(mj.cx + 20, yb2 + 14,
      "토픽 sub  /clock  (Clock)\n서비스  set_pause · step_simulation · reset_world(free_joints)")
arrow([(x_plg, nb), (x_plg, plg.y)], start=True, end=False)
label(x_plg + 20, nb + 30, "토픽 sub  /rl/cube_states\n(FreeJointStateArray)")

# launch / yaml
arrow([(ctrl.cx, launch.y), (ctrl.cx, ctrl.bottom)], dashed=True)
arrow([(mj.cx, launch.y), (mj.cx, mj.bottom)], dashed=True)
label(ctrl.cx + 14, (ctrl.bottom + launch.y) // 2 - 16, "기동")
arrow([(plg.cx, yaml_.y), (plg.cx, plg.bottom)])
label(plg.cx + 14, (plg.bottom + yaml_.y) // 2 - 16, "플러그인 params")

# ============================== 범례 ==============================
ly = rowG2_bottom + 80
d.rectangle([40, ly, 100, ly + 40], fill=IMPL[0], outline=IMPL[1], width=4)
d.text((116, ly + 2), "직접 구현", font=F_BODY, fill=INK)
d.rectangle([330, ly, 390, ly + 40], fill=REUSE[0], outline=REUSE[1], width=4)
d.text((406, ly + 2), "재사용 (수정 없음)", font=F_BODY, fill=INK)
d.rounded_rectangle([760, ly, 806, ly + 40], radius=8, fill=IMPL[1])
d.text((783, ly + 21), "E", font=F_BADGE, fill=(0, 0, 0), anchor="mm")
d.text((822, ly + 2), "= sys_architecture_scope.png의 영역 ID", font=F_BODY, fill=INK)
d.text((40, ly + 60),
       "Raw = 관측 원본 · Plan = 장면 배치 · Task = 작업 진행 상태 (정의: datatypes.py)    "
       "IN/OUT = 파일의 입력/출력",
       font=F_BODY, fill=GRAY)

img = img.crop((0, 0, W, ly + 130))
img.save(DST)
print("saved", DST, img.size)
