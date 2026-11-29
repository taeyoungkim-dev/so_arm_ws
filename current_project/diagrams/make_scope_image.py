#!/usr/bin/env python3
"""sys_architecture.png 위에 직접 구현할 영역(A~I)을 표시해 sys_architecture_scope.png를 만든다.

사용: python3 diagrams/make_scope_image.py   (current_project/ 에서 실행)
좌표는 617x1024로 줄여 본 원본 이미지 기준이며 실제 크기에 맞춰 환산한다.
"""
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "sys_architecture.png"
DST = ROOT / "sys_architecture_scope.png"

FONT_REG = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
FONT_BOLD = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
KR = 2  # .ttc 안의 Noto Sans CJK KR 인덱스를 못 찾으면 0으로 대체

# (ID, 왼쪽, 위, 오른쪽, 아래, 점선 여부) - 617x1024 기준
REGIONS = [
    ("A", 163, 40, 296, 79, False),
    ("B", 282, 321, 411, 359, False),
    ("C", 270, 447, 392, 486, False),
    ("D", 255, 515, 392, 566, False),
    ("E", 257, 594, 417, 645, False),
    ("E", 12, 713, 600, 738, False),  # 어댑터가 구독·발행·호출하는 인터페이스 라벨
    ("G", 257, 785, 591, 1007, True),
    ("H", 431, 967, 578, 995, False),
    ("I", 330, 183, 444, 199, False),
]

LEGEND = [
    ("A", "호스트 current_project/src",
     "so_arm_rl 패키지 전체가 놓이는 위치"),
    ("B", "/ros2_ws 오버레이 colcon 빌드",
     "package.xml · setup.py · setup.cfg · resource/so_arm_rl"),
    ("C", "프로세스 A: SB3 PPO 학습·평가",
     "scripts/train_ppo.py · eval_ppo.py · check_env.py\nscripts/scripted_policy_check.py\nconfig/ppo_pick_place.yaml · ppo_stack.yaml"),
    ("D", "프로세스 A: Gymnasium 작업 환경",
     "env.py · observation.py · scene.py · datatypes.py\ntasks/base.py · pick_place.py · stack.py · config/rl_env.yaml"),
    ("E", "프로세스 A: ROS 2 어댑터와 화살표 인터페이스",
     "ros_interface.py · sim_manager.py\nkinematics.py · action_mapping.py"),
    ("G", "프로세스 B: 시뮬레이터 기동 (ros2 launch)",
     "launch/rl_sim.launch.py"),
    ("H", "FreeJointStatePublisherPlugin 로드 설정",
     "config/mujoco_free_joint_plugin.yaml"),
    ("I", "체크포인트·성공 횟수 보관 (컨테이너 → 호스트)",
     "src/so_arm_rl/runs/<실험 이름>/ 에 기록"),
]

FILL = (255, 196, 0, 80)
EDGE = (255, 160, 0, 255)


def font(path, size):
    try:
        return ImageFont.truetype(path, size, index=KR)
    except OSError:
        return ImageFont.truetype(path, size, index=0)


def main():
    base = Image.open(SRC).convert("RGBA")
    scale = base.width / 617.0

    overlay = Image.new("RGBA", base.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(overlay)
    badge_font = font(FONT_BOLD, 46)

    for rid, x0, y0, x1, y1, dashed in REGIONS:
        box = [round(v * scale) for v in (x0, y0, x1, y1)]
        pad = 8
        box = [box[0] - pad, box[1] - pad, box[2] + pad, box[3] + pad]
        if dashed:
            d.rectangle(box, outline=EDGE, width=8)
            # 점선 효과: 안쪽을 일정 간격으로 지워 점선처럼 보이게 한다.
            for x in range(box[0], box[2], 40):
                d.rectangle([x + 20, box[1] - 2, x + 38, box[1] + 10], fill=(0, 0, 0, 0))
        else:
            d.rectangle(box, fill=FILL, outline=EDGE, width=7)
        r = 30
        cx, cy = box[0] + 4, box[1] + 4
        d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=EDGE, outline=(0, 0, 0, 255), width=3)
        d.text((cx, cy - 2), rid, font=badge_font, fill=(0, 0, 0, 255), anchor="mm")

    scoped = Image.alpha_composite(base, overlay)

    # 오른쪽에 범례 패널을 붙인다.
    panel_w = 1700
    canvas = Image.new("RGBA", (scoped.width + panel_w, scoped.height), (24, 24, 24, 255))
    canvas.paste(scoped, (0, 0))
    g = ImageDraw.Draw(canvas)
    title_f, name_f, file_f = font(FONT_BOLD, 54), font(FONT_BOLD, 44), font(FONT_REG, 38)
    x0 = scoped.width + 60
    y = 80
    g.text((x0, y), "직접 구현하는 영역 (노란색)", font=title_f, fill=(255, 255, 255, 255))
    y += 110
    for rid, name, files in LEGEND:
        r = 32
        g.ellipse([x0, y, x0 + 2 * r, y + 2 * r], fill=EDGE, outline=(0, 0, 0, 255), width=3)
        g.text((x0 + r, y + r - 2), rid, font=badge_font, fill=(0, 0, 0, 255), anchor="mm")
        g.text((x0 + 2 * r + 30, y - 2), name, font=name_f, fill=(255, 255, 255, 255))
        g.multiline_text((x0 + 2 * r + 30, y + 58), files, font=file_f,
                         fill=(200, 200, 200, 255), spacing=10)
        y += 58 + 54 * (files.count("\n") + 1) + 70
    y += 20
    g.text((x0, y), "표시되지 않은 박스", font=name_f, fill=(255, 255, 255, 255))
    g.multiline_text(
        (x0, y + 66),
        "재사용(수정 없음): /underlay_ws, so_arm_controller,\n"
        "joint_state_broadcaster, mujoco_ros2_control\n"
        "범위 밖: 기존 LeRobot 환경, SO-ARM-101 실물·카메라,\n"
        "current_goal.md · current_enviroment.md (문서)",
        font=file_f, fill=(200, 200, 200, 255), spacing=10)

    canvas.convert("RGB").save(DST)
    print("saved", DST, canvas.size)


if __name__ == "__main__":
    main()
