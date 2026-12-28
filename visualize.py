import csv
import sys
import cv2
import numpy as np
from PIL import Image

CELL = 60
HEADER = 50
SUBSTEPS = 12

COLORS = [
    (255, 140, 40),   # Robot A: 파랑
    (60, 80, 255),    # Robot B: 빨강
    (60, 210, 90),    # Robot C: 초록
]
NAMES = ["A", "B", "C"]


def load_map(path="map.csv"):
    with open(path, newline="") as f:
        return [list(map(int, row)) for row in csv.reader(f) if row]


def load_paths(path="paths.csv"):
    robots = {}
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            rid = int(row["robot_id"])
            robots.setdefault(rid, []).append((int(row["r"]), int(row["c"])))
    return [robots[k] for k in sorted(robots)]


def load_events(path="events.csv"):
    events = []
    try:
        with open(path, newline="") as f:
            for row in csv.DictReader(f):
                events.append((int(row["t"]), int(row["r"]), int(row["c"])))
    except FileNotFoundError:
        pass
    return events


def cell_center(r, c):
    return int((c + 0.5) * CELL), int(HEADER + (r + 0.5) * CELL)


def draw_base(grid, paths):
    rows, cols = len(grid), len(grid[0])
    img = np.full((HEADER + rows * CELL, cols * CELL, 3), (36, 38, 42), dtype=np.uint8)

    # 상단 바
    cv2.rectangle(img, (0, 0), (cols * CELL, HEADER), (24, 26, 30), -1)

    # 격자선 & 선반
    for r in range(rows):
        for c in range(cols):
            x1, y1 = c * CELL, HEADER + r * CELL
            x2, y2 = x1 + CELL, y1 + CELL
            cv2.rectangle(img, (x1, y1), (x2, y2), (55, 58, 64), 1)
            if grid[r][c] == 1:
                cv2.rectangle(img, (x1 + 4, y1 + 4), (x2 - 4, y2 - 4), (100, 105, 115), -1)
                cv2.rectangle(img, (x1 + 4, y1 + 4), (x2 - 4, y2 - 4), (140, 145, 155), 2)

    # 목적지(G) 표시
    for i, path in enumerate(paths):
        gr, gc = path[-1]
        gx, gy = cell_center(gr, gc)
        cv2.rectangle(img, (gx - 18, gy - 18), (gx + 18, gy + 18), COLORS[i % len(COLORS)], 2)
        cv2.putText(img, f"G{NAMES[i]}", (gx - 14, gy + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, COLORS[i % len(COLORS)], 1)

    return img


def get_pos(path, t, alpha):
    if t >= len(path) - 1:
        return float(path[-1][0]), float(path[-1][1])
    r1, c1 = path[t]
    r2, c2 = path[t + 1]
    return r1 + (r2 - r1) * alpha, c1 + (c2 - c1) * alpha


def render_frame(base, paths, events, t, alpha):
    frame = base.copy()
    max_t = max(len(p) for p in paths) - 1

    # 돌발 장애물 그리기 (t >= event_t 일 때 등장)
    replan_notice = False
    for ev_t, er, ec in events:
        if t >= ev_t:
            x1, y1 = ec * CELL, HEADER + er * CELL
            x2, y2 = x1 + CELL, y1 + CELL
            cv2.rectangle(frame, (x1 + 5, y1 + 5), (x2 - 5, y2 - 5), (0, 140, 255), -1)
            cv2.rectangle(frame, (x1 + 5, y1 + 5), (x2 - 5, y2 - 5), (0, 220, 255), 2)
            cv2.putText(frame, "!", (x1 + 23, y1 + 42), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 3)
            if t == ev_t or t == ev_t + 1:
                replan_notice = True

    # 지나온 궤적 그리기
    for i, path in enumerate(paths):
        color = COLORS[i % len(COLORS)]
        limit = min(t + 1, len(path) - 1)
        for k in range(limit):
            p1 = cell_center(*path[k])
            p2 = cell_center(*path[k + 1])
            cv2.line(frame, p1, p2, color, 2)

    # 로봇 본체 그리기
    for i, path in enumerate(paths):
        color = COLORS[i % len(COLORS)]
        r, c = get_pos(path, t, alpha)
        cx, cy = int((c + 0.5) * CELL), int(HEADER + (r + 0.5) * CELL)
        cv2.circle(frame, (cx, cy), 18, color, -1)
        cv2.circle(frame, (cx, cy), 18, (255, 255, 255), 2)
        cv2.putText(frame, NAMES[i], (cx - 6, cy + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

    status = f"Step t = {min(t, max_t)} / {max_t}"
    if replan_notice:
        status += "   [!] OBSTACLE -> REPLANNING!"
    else:
        status += "   |   R: Replay   Q: Quit"
    color_txt = (0, 220, 255) if replan_notice else (230, 230, 230)
    cv2.putText(frame, status, (15, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.58, color_txt, 2)
    return frame


def main():
    grid = load_map()
    paths = load_paths()
    events = load_events()
    base = draw_base(grid, paths)
    max_t = max(len(p) for p in paths) - 1

    if "nowindow" in sys.argv[1:]:
        frame = render_frame(base, paths, events, max_t, 0.0)
        cv2.imwrite("preview.png", frame)
        print("preview.png 저장 완료!", frame.shape)
        return

    if "gif" in sys.argv[1:]:
        gif_frames = []
        for t in range(max_t + 1):
            sub = 6 if t < max_t else 1
            for s in range(sub):
                frame = render_frame(base, paths, events, t, s / sub)
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                gif_frames.append(Image.fromarray(rgb))
        # 마지막 도착 장면 1초 정도 유지
        gif_frames.extend([gif_frames[-1]] * 12)
        gif_frames[0].save(
            "multi_amr_demo.gif",
            save_all=True,
            append_images=gif_frames[1:],
            duration=65,
            loop=0,
        )
        print(f"multi_amr_demo.gif 저장 완료! (총 {len(gif_frames)} 프레임)")
        return

    while True:
        quit_flag = False
        for t in range(max_t + 1):
            steps = SUBSTEPS if t < max_t else 1
            for s in range(steps):
                alpha = s / SUBSTEPS
                frame = render_frame(base, paths, events, t, alpha)
                cv2.imshow("Multi-AMR Simulator", frame)
                key = cv2.waitKey(35) & 0xFF
                if key == ord("q"):
                    quit_flag = True
                    break
            if quit_flag:
                break
        if quit_flag:
            break

        # 도착 후 R 누르면 다시 재생, Q 누르면 종료
        while True:
            key = cv2.waitKey(0) & 0xFF
            if key == ord("r"):
                break
            if key == ord("q") or key == 27:
                quit_flag = True
                break
        if quit_flag:
            break

    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
