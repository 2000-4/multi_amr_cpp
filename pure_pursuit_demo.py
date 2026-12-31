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

# 로봇별 초기 설정 (임의 시나리오: A=빈차/여유, B=배터리부족, C=짐적재)
ROBOT_PROFILES = [
    {"load": "EMPTY", "init_bat": 85},
    {"load": "EMPTY", "init_bat": 32},
    {"load": "LOADED", "init_bat": 80},
]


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


def calc_urgency_score(ag):
    """긴급도 점수 계산 (임의 설정 가중치: 배터리 + 적재 + 남은거리)"""
    bat = ag["battery"]
    if bat <= 25:
        bat_score = 100
        tag = "LOW_BAT"
    elif bat <= 45:
        bat_score = 30
        tag = ag["load"]
    else:
        bat_score = 0
        tag = ag["load"]

    load_score = 40 if ag["load"] == "LOADED" else 0
    rem_dist = math.hypot(ag["wps"][-1][0] - ag["r"], ag["wps"][-1][1] - ag["c"])
    dist_score = max(0, int((15.0 - rem_dist) * 2))

    total = bat_score + load_score + dist_score
    return total, tag, (bat_score, load_score, dist_score)


def simulate_multi_pursuit(all_waypoints, verbose=False):
    """동적 긴급도 점수 기반 우선순위가 적용된 다중 로봇 Pure Pursuit"""
    dt = 0.1
    lookahead = 0.45

    agents = []
    for i, wps in enumerate(all_waypoints):
        prof = ROBOT_PROFILES[i % len(ROBOT_PROFILES)]
        r, c = wps[0]
        heading = math.atan2(wps[1][0] - r, wps[1][1] - c) if len(wps) > 1 else 0.0
        agents.append({
            "id": i,
            "wps": wps,
            "r": r,
            "c": c,
            "heading": heading,
            "wp_idx": 0,
            "done": False,
            "load": prof["load"],
            "battery": float(prof["init_bat"]),
        })

    timeline = []
    logged_pairs = set()

    for step in range(600):
        frame_states = []
        all_done = True

        scores = [calc_urgency_score(ag) for ag in agents]
        blocked = [False] * len(agents)

        for i, ag in enumerate(agents):
            if ag["done"]:
                continue
            for j, other in enumerate(agents):
                if i == j:
                    continue
                d = math.hypot(other["r"] - ag["r"], other["c"] - ag["c"])
                if d < 1.15:
                    ang_to_other = math.atan2(other["r"] - ag["r"], other["c"] - ag["c"])
                    rel = abs(normalize_angle(ang_to_other - ag["heading"]))
                    if rel < math.radians(55):
                        ang_to_me = math.atan2(ag["r"] - other["r"], ag["c"] - other["c"])
                        other_rel = abs(normalize_angle(ang_to_me - other["heading"]))
                        my_score = scores[i][0]
                        other_score = scores[j][0]

                        # 상대가 날 못 보거나(뒤따라감), 상대 점수가 더 높거나, 동점일 때 내 번호가 크면 정지 양보
                        should_yield = (
                            other["done"]
                            or other_rel >= math.radians(55)
                            or my_score < other_score
                            or (my_score == other_score and i > j)
                        )
                        if should_yield:
                            blocked[i] = True
                            pair_key = (i, j)
                            if verbose and pair_key not in logged_pairs:
                                logged_pairs.add(pair_key)
                                print(
                                    f"[step {step}] 로봇 {NAMES[i]}(점수 {my_score}, {scores[i][1]}) -> "
                                    f"로봇 {NAMES[j]}(점수 {other_score}, {scores[j][1]})에게 양보 정지!"
                                )
                            break

        for i, ag in enumerate(agents):
            wps = ag["wps"]
            score, tag, _ = scores[i]
            bat_int = int(round(ag["battery"]))

            if ag["done"]:
                frame_states.append((ag["r"], ag["c"], ag["heading"], 0.0, 0.0, wps[-1], True, False, score, tag, bat_int))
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
                frame_states.append((ag["r"], ag["c"], ag["heading"], 0.0, 0.0, (tr, tc), True, False, score, tag, bat_int))
                continue

            all_done = False
            if blocked[i]:
                frame_states.append((ag["r"], ag["c"], ag["heading"], 0.0, 0.0, (tr, tc), False, True, score, tag, bat_int))
                continue

            desired = math.atan2(tr - ag["r"], tc - ag["c"])
            err = normalize_angle(desired - ag["heading"])

            angular = max(-3.5, min(3.5, 4.5 * err))
            linear = max(0.5, 2.0 - 0.9 * abs(err))

            frame_states.append((ag["r"], ag["c"], ag["heading"], linear, angular, (tr, tc), False, False, score, tag, bat_int))

            ag["heading"] = normalize_angle(ag["heading"] + angular * dt)
            ag["r"] += linear * math.sin(ag["heading"]) * dt
            ag["c"] += linear * math.cos(ag["heading"]) * dt
            ag["battery"] = max(5.0, ag["battery"] - 0.22)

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
        r, c, heading, lin, ang, target, done, is_stopped, score, tag, bat = st
        color = COLORS[i % len(COLORS)]
        name = NAMES[i] if i < len(NAMES) else str(i)

        if not done:
            tx, ty = cell_px(*target)
            cv2.circle(frame, (tx, ty), 5, (0, 215, 255), -1)

        rx, ry = cell_px(r, c)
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

        label = f"P:{score}"
        if is_stopped:
            any_stopped = True
            label = "STOP"
        cv2.putText(frame, label, (rx - 18, ry - 22), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 80, 255) if is_stopped else (220, 220, 220), 1)

    txt = f"Dynamic Priority Pure Pursuit  |  step {step}/{total}"
    if any_stopped:
        txt += "  [YIELD STOP]"
    cv2.putText(frame, txt, (15, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 120, 255) if any_stopped else (235, 235, 235), 2)
    return frame


def main():
    grid = load_map()
    all_wps = load_all_paths()
    timeline = simulate_multi_pursuit(all_wps, verbose=True)
    base = draw_base(grid, all_wps)
    num_robots = len(all_wps)

    if "nowindow" in sys.argv[1:]:
        trails = [[(st[i][0], st[i][1]) for st in timeline] for i in range(num_robots)]
        frame = render_frame(base, trails, timeline[-1], len(timeline) - 1, len(timeline) - 1)
        cv2.imwrite("pursuit_preview.png", frame)
        print(f"동적 우선순위 Pure Pursuit 완료! 총 {len(timeline)} 스텝")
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
            cv2.imshow("Dynamic Priority Pure Pursuit", frame)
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
