import csv
import math
import sys
import cv2
import numpy as np
from PIL import Image

CELL = 60
HEADER = 50


def load_map(path="map.csv"):
    with open(path, newline="") as f:
        return [list(map(int, row)) for row in csv.reader(f) if row]


def load_robot_path(robot_id=0, path="paths.csv"):
    pts = []
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            if int(row["robot_id"]) == robot_id:
                pts.append((float(row["r"]), float(row["c"])))
    return pts


def normalize_angle(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def simulate_pursuit(waypoints):
    """관제 경로(waypoints)를 바퀴 속도(linear, angular)로 추종하는 자율주행 제어"""
    r, c = waypoints[0]
    if len(waypoints) > 1:
        heading = math.atan2(waypoints[1][0] - r, waypoints[1][1] - c)
    else:
        heading = 0.0

    dt = 0.1
    lookahead = 0.85
    wp_idx = 0
    history = []

    for step in range(400):
        # 현재 위치에서 lookahead 거리 앞의 목표점 찾기
        while wp_idx < len(waypoints) - 1:
            dr = waypoints[wp_idx][0] - r
            dc = waypoints[wp_idx][1] - c
            if math.hypot(dr, dc) >= lookahead:
                break
            wp_idx += 1

        target_r, target_c = waypoints[wp_idx]
        dist_goal = math.hypot(waypoints[-1][0] - r, waypoints[-1][1] - c)
        if dist_goal < 0.22:
            history.append((r, c, heading, 0.0, 0.0, (target_r, target_c)))
            break

        desired_angle = math.atan2(target_r - r, target_c - c)
        angle_err = normalize_angle(desired_angle - heading)

        # 커브가 크면 감속, 직선이면 가속 (OpenCV 차선 주행과 동일한 원리!)
        angular = max(-2.5, min(2.5, 3.0 * angle_err))
        linear = max(0.8, 2.2 - 0.8 * abs(angle_err))

        history.append((r, c, heading, linear, angular, (target_r, target_c)))

        heading = normalize_angle(heading + angular * dt)
        r += linear * math.sin(heading) * dt
        c += linear * math.cos(heading) * dt

    return history


def cell_px(r, c):
    return int((c + 0.5) * CELL), int(HEADER + (r + 0.5) * CELL)


def draw_base(grid, waypoints):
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

    # 관제(A*)가 내려준 목표 경로 선
    for i in range(len(waypoints) - 1):
        cv2.line(img, cell_px(*waypoints[i]), cell_px(*waypoints[i + 1]), (80, 200, 120), 2)

    gx, gy = cell_px(*waypoints[-1])
    cv2.rectangle(img, (gx - 18, gy - 18), (gx + 18, gy + 18), (0, 220, 120), 2)
    cv2.putText(img, "GOAL", (gx - 18, gy + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 220, 120), 1)
    return img


def render_frame(base, trail, state, step, total):
    frame = base.copy()
    r, c, heading, lin, ang, target = state

    # 실제 로봇이 바퀴로 그린 궤적
    for i in range(len(trail) - 1):
        cv2.line(frame, cell_px(*trail[i]), cell_px(*trail[i + 1]), (255, 180, 60), 2)

    # 전방 주시점(Lookahead Target)
    tx, ty = cell_px(*target)
    cv2.circle(frame, (tx, ty), 6, (0, 215, 255), -1)

    # 로봇 본체 + 바라보는 방향 화살표
    rx, ry = cell_px(r, c)
    cv2.circle(frame, (rx, ry), 18, (255, 140, 40), -1)
    cv2.circle(frame, (rx, ry), 18, (255, 255, 255), 2)
    hx = int(rx + 22 * math.cos(heading))
    hy = int(ry + 22 * math.sin(heading))
    cv2.arrowedLine(frame, (rx, ry), (hx, hy), (0, 255, 255), 2, tipLength=0.35)

    txt = f"step {step}/{total}  linear={lin:.2f}  angular={ang:+.2f}"
    cv2.putText(frame, txt, (15, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (235, 235, 235), 2)
    return frame


def main():
    grid = load_map()
    waypoints = load_robot_path(robot_id=0)
    history = simulate_pursuit(waypoints)
    base = draw_base(grid, waypoints)

    if "nowindow" in sys.argv[1:]:
        trail = [(s[0], s[1]) for s in history]
        frame = render_frame(base, trail, history[-1], len(history) - 1, len(history) - 1)
        cv2.imwrite("pursuit_preview.png", frame)
        print(f"Pure Pursuit 완료! 총 {len(history)} 스텝")
        return

    if "gif" in sys.argv[1:]:
        frames = []
        trail = []
        for idx, st in enumerate(history):
            trail.append((st[0], st[1]))
            if idx % 2 == 0 or idx == len(history) - 1:
                fr = render_frame(base, trail, st, idx, len(history) - 1)
                frames.append(Image.fromarray(cv2.cvtColor(fr, cv2.COLOR_BGR2RGB)))
        frames.extend([frames[-1]] * 10)
        frames[0].save("pursuit_demo.gif", save_all=True, append_images=frames[1:], duration=50, loop=0)
        print(f"pursuit_demo.gif 저장 완료! ({len(frames)} 프레임)")
        return

    while True:
        trail = []
        quit_flag = False
        for idx, st in enumerate(history):
            trail.append((st[0], st[1]))
            frame = render_frame(base, trail, st, idx, len(history) - 1)
            cv2.imshow("Path Planning + Autonomous Steering", frame)
            if cv2.waitKey(30) & 0xFF == ord("q"):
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
