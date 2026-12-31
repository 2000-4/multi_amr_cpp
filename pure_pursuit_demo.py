import csv
import math
import sys
import cv2
import numpy as np
from PIL import Image

CELL = 60
HEADER = 50

COLORS = [
    (255, 140, 40),   # A: 파랑
    (60, 80, 255),    # B: 빨강
    (60, 210, 90),    # C: 초록
]
NAMES = ["A", "B", "C"]


def load_map(path="map.csv"):
    with open(path, newline="") as f:
        return [list(map(int, row)) for row in csv.reader(f) if row]


def load_all_paths(path="paths.csv"):
    robots = {}
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            rid = int(row["robot_id"])
            robots.setdefault(rid, []).append((float(row["r"]), float(row["c"])))
    return [robots[k] for k in sorted(robots)]


def normalize_angle(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def simulate_multi_pursuit(all_waypoints):
    """여러 로봇이 동시에 각자의 A* 경로를 Pure Pursuit으로 추종"""
    dt = 0.1
    lookahead = 0.85

    agents = []
    for wps in all_waypoints:
        r, c = wps[0]
        heading = math.atan2(wps[1][0] - r, wps[1][1] - c) if len(wps) > 1 else 0.0
        agents.append({
            "wps": wps,
            "r": r,
            "c": c,
            "heading": heading,
            "wp_idx": 0,
            "done": False,
        })

    timeline = []
    for _ in range(600):
        frame_states = []
        all_done = True

        # 현재 위치 기준 전방 안전 센서(1.1칸, 정면 ±55도 이내 다른 로봇 감지)
        blocked = [False] * len(agents)
        for i, ag in enumerate(agents):
            if ag["done"]:
                continue
            for j, other in enumerate(agents):
                if i == j:
                    continue
                d = math.hypot(other["r"] - ag["r"], other["c"] - ag["c"])
                if d < 1.1:
                    ang_to_other = math.atan2(other["r"] - ag["r"], other["c"] - ag["c"])
                    rel = abs(normalize_angle(ang_to_other - ag["heading"]))
                    if rel < math.radians(55):
                        # 정면 마주침 교착 방지: 우선순위가 낮은(번호가 큰) 로봇이 정지 양보
                        ang_to_me = math.atan2(ag["r"] - other["r"], ag["c"] - other["c"])
                        other_rel = abs(normalize_angle(ang_to_me - other["heading"]))
                        if other_rel >= math.radians(55) or i > j or other["done"]:
                            blocked[i] = True
                            break

        for i, ag in enumerate(agents):
            wps = ag["wps"]
            if ag["done"]:
                frame_states.append((ag["r"], ag["c"], ag["heading"], 0.0, 0.0, wps[-1], True, False))
                continue

            while ag["wp_idx"] < len(wps) - 1:
                dr = wps[ag["wp_idx"]][0] - ag["r"]
                dc = wps[ag["wp_idx"]][1] - ag["c"]
                if math.hypot(dr, dc) >= lookahead:
                    break
                ag["wp_idx"] += 1

            tr, tc = wps[ag["wp_idx"]]
            dist_goal = math.hypot(wps[-1][0] - ag["r"], wps[-1][1] - ag["c"])
            if dist_goal < 0.25 and ag["wp_idx"] >= len(wps) - 2:
                ag["done"] = True
                frame_states.append((ag["r"], ag["c"], ag["heading"], 0.0, 0.0, (tr, tc), True, False))
                continue

            all_done = False
            if blocked[i]:
                frame_states.append((ag["r"], ag["c"], ag["heading"], 0.0, 0.0, (tr, tc), False, True))
                continue

            desired = math.atan2(tr - ag["r"], tc - ag["c"])
            err = normalize_angle(desired - ag["heading"])

            angular = max(-2.5, min(2.5, 3.0 * err))
            linear = max(0.8, 2.2 - 0.8 * abs(err))

            frame_states.append((ag["r"], ag["c"], ag["heading"], linear, angular, (tr, tc), False, False))

            ag["heading"] = normalize_angle(ag["heading"] + angular * dt)
            ag["r"] += linear * math.sin(ag["heading"]) * dt
            ag["c"] += linear * math.cos(ag["heading"]) * dt

        timeline.append(frame_states)
        if all_done:
            break

    return timeline


def cell_px(r, c):
    return int((c + 0.5) * CELL), int(HEADER + (r + 0.5) * CELL)


def draw_base(grid, all_waypoints):
    rows, cols = len(grid), len(grid[0])
    img = np.full((HEADER + rows * CELL, cols * CELL, 3), (36, 38, 42), dtype=np.uint8)
    cv2.rectangle(img, (0, 0), (cols * CELL, HEADER), (24, 26, 30), -1)

    for r in range(rows):
        for c in range(cols):
            x1, y1 = c * CELL, HEADER + r * CELL
            x2, y2 = x1 + CELL, y1 + CELL
            cv2.rectangle(img, (x1, y1), (x2, y2), (55, 58, 64), 1)
            if grid[r][c] == 1:
                cv2.rectangle(img, (x1 + 4, y1 + 4), (x2 - 4, y2 - 4), (100, 105, 115), -1)

    for i, wps in enumerate(all_waypoints):
        color = COLORS[i % len(COLORS)]
        faint = (color[0] // 2, color[1] // 2, color[2] // 2)
        for k in range(len(wps) - 1):
            cv2.line(img, cell_px(*wps[k]), cell_px(*wps[k + 1]), faint, 1)
        gx, gy = cell_px(*wps[-1])
        name = NAMES[i] if i < len(NAMES) else str(i)
        cv2.rectangle(img, (gx - 16, gy - 16), (gx + 16, gy + 16), color, 2)
        cv2.putText(img, f"G{name}", (gx - 13, gy + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1)

    return img


def render_frame(base, trails, states, step, total):
    frame = base.copy()

    for i, trail in enumerate(trails):
        color = COLORS[i % len(COLORS)]
        for k in range(len(trail) - 1):
            cv2.line(frame, cell_px(*trail[k]), cell_px(*trail[k + 1]), color, 2)

    any_stopped = False
    for i, st in enumerate(states):
        r, c, heading, lin, ang, target, done, is_stopped = st
        color = COLORS[i % len(COLORS)]
        name = NAMES[i] if i < len(NAMES) else str(i)

        if not done:
            tx, ty = cell_px(*target)
            cv2.circle(frame, (tx, ty), 5, (0, 215, 255), -1)

        rx, ry = cell_px(r, c)
        # 전방 안전 센서 부채꼴 (정지 시 빨강, 주행 시 옅은 회색)
        deg = math.degrees(heading)
        sensor_color = (0, 70, 255) if is_stopped else (90, 95, 105)
        cv2.ellipse(frame, (rx, ry), (int(CELL * 0.9), int(CELL * 0.9)), 0, deg - 55, deg + 55, sensor_color, 2 if is_stopped else 1)

        border_color = (0, 70, 255) if is_stopped else (255, 255, 255)
        cv2.circle(frame, (rx, ry), 17, color, -1)
        cv2.circle(frame, (rx, ry), 17, border_color, 2)
        hx = int(rx + 21 * math.cos(heading))
        hy = int(ry + 21 * math.sin(heading))
        cv2.arrowedLine(frame, (rx, ry), (hx, hy), (0, 255, 255), 2, tipLength=0.35)
        cv2.putText(frame, name, (rx - 6, ry + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
        if is_stopped:
            any_stopped = True
            cv2.putText(frame, "STOP", (rx - 18, ry - 22), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 80, 255), 2)

    txt = f"3-Robot Pure Pursuit + Sensor  |  step {step}/{total}"
    if any_stopped:
        txt += "  [SAFETY STOP]"
    cv2.putText(frame, txt, (15, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 120, 255) if any_stopped else (235, 235, 235), 2)
    return frame


def main():
    grid = load_map()
    all_wps = load_all_paths()
    timeline = simulate_multi_pursuit(all_wps)
    base = draw_base(grid, all_wps)
    num_robots = len(all_wps)

    if "nowindow" in sys.argv[1:]:
        trails = [[(st[i][0], st[i][1]) for st in timeline] for i in range(num_robots)]
        frame = render_frame(base, trails, timeline[-1], len(timeline) - 1, len(timeline) - 1)
        cv2.imwrite("pursuit_preview.png", frame)
        print(f"3대 Pure Pursuit 완료! 총 {len(timeline)} 스텝")
        return

    if "gif" in sys.argv[1:]:
        frames = []
        trails = [[] for _ in range(num_robots)]
        for idx, states in enumerate(timeline):
            for i in range(num_robots):
                trails[i].append((states[i][0], states[i][1]))
            if idx % 3 == 0 or idx == len(timeline) - 1:
                fr = render_frame(base, trails, states, idx, len(timeline) - 1)
                frames.append(Image.fromarray(cv2.cvtColor(fr, cv2.COLOR_BGR2RGB)))
        frames.extend([frames[-1]] * 12)
        frames[0].save("pursuit_demo.gif", save_all=True, append_images=frames[1:], duration=95, loop=0)
        print(f"pursuit_demo.gif 저장 완료! ({len(frames)} 프레임)")
        return

    while True:
        trails = [[] for _ in range(num_robots)]
        quit_flag = False
        for idx, states in enumerate(timeline):
            for i in range(num_robots):
                trails[i].append((states[i][0], states[i][1]))
            frame = render_frame(base, trails, states, idx, len(timeline) - 1)
            cv2.imshow("3-Robot Pure Pursuit", frame)
            if cv2.waitKey(75) & 0xFF == ord("q"):
                quit_flag = True
                break
        if quit_flag:
            break
        while True:
            k = cv2.waitKey(0) & 0xFF
            if k == ord("r"):
                break
            if k in (ord("q"), 27):
                quit_flag = True
                break
        if quit_flag:
            break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
