import csv
import sys
import cv2
import numpy as np
from PIL import Image

CELL = 60
HEADER = 50
SUBSTEPS = 12

COLORS = [
    (255, 140, 40),   # A: 파랑
    (60, 80, 255),    # B: 빨강
    (60, 210, 90),    # C: 초록
    (0, 215, 255),    # D: 노랑
    (255, 100, 220),  # E: 보라
    (220, 220, 60),   # F: 하늘
    (80, 165, 255),   # G: 주황
    (180, 180, 255),  # H: 연분홍
]
NAMES = ["A", "B", "C", "D", "E", "F", "G", "H"]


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


def load_chargers(path="chargers.csv"):
    chargers = []
    try:
        with open(path, newline="") as f:
            for row in csv.DictReader(f):
                chargers.append((int(row["r"]), int(row["c"])))
    except FileNotFoundError:
        pass
    return chargers


def load_status(path="robot_status.csv"):
    status = {}
    try:
        with open(path, newline="") as f:
            for row in csv.DictReader(f):
                rid = int(row["robot_id"])
                t = int(row["t"])
                status.setdefault(rid, {})[t] = (int(row["battery"]), row["state"])
    except FileNotFoundError:
        pass
    return status


def cell_center(r, c):
    return int((c + 0.5) * CELL), int(HEADER + (r + 0.5) * CELL)


def draw_base(grid, paths, chargers):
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
                cv2.rectangle(img, (x1 + 4, y1 + 4), (x2 - 4, y2 - 4), (140, 145, 155), 2)

    # 충전소 표시
    for cr, cc in chargers:
        cx, cy = cell_center(cr, cc)
        cv2.rectangle(img, (cx - 22, cy - 22), (cx + 22, cy + 22), (0, 200, 255), 2)
        cv2.putText(img, "CHG", (cx - 16, cy + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 255), 1)

    # 최종 목표지 표시 (충전소가 아닌 경우만 G 표시)
    charger_set = set(chargers)
    for i, path in enumerate(paths):
        gr, gc = path[-1]
        if (gr, gc) in charger_set:
            continue
        gx, gy = cell_center(gr, gc)
        name = NAMES[i] if i < len(NAMES) else str(i)
        cv2.rectangle(img, (gx - 18, gy - 18), (gx + 18, gy + 18), COLORS[i % len(COLORS)], 2)
        cv2.putText(img, f"G{name}", (gx - 14, gy + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, COLORS[i % len(COLORS)], 1)

    return img


def get_pos(path, t, alpha):
    if t >= len(path) - 1:
        return float(path[-1][0]), float(path[-1][1])
    r1, c1 = path[t]
    r2, c2 = path[t + 1]
    return r1 + (r2 - r1) * alpha, c1 + (c2 - c1) * alpha


def render_frame(base, paths, events, status_map, t, alpha):
    frame = base.copy()
    max_t = max(len(p) for p in paths) - 1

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

    for i, path in enumerate(paths):
        color = COLORS[i % len(COLORS)]
        limit = min(t + 1, len(path) - 1)
        for k in range(limit):
            p1 = cell_center(*path[k])
            p2 = cell_center(*path[k + 1])
            cv2.line(frame, p1, p2, color, 2)

    low_bat_notice = False
    for i, path in enumerate(paths):
        color = COLORS[i % len(COLORS)]
        r, c = get_pos(path, t, alpha)
        cx, cy = int((c + 0.5) * CELL), int(HEADER + (r + 0.5) * CELL)

        bat, st = status_map.get(i, {}).get(min(t, max_t), (100, "MOVE"))
        if st == "LOW_BAT":
            low_bat_notice = True
            border_color = (0, 215, 255)
        elif st == "CHARGING":
            border_color = (0, 255, 180)
        else:
            border_color = (255, 255, 255)

        radius = max(12, CELL // 3 - 2)
        name = NAMES[i] if i < len(NAMES) else str(i)
        cv2.circle(frame, (cx, cy), radius, color, -1)
        cv2.circle(frame, (cx, cy), radius, border_color, 2)
        cv2.putText(frame, name, (cx - 6, cy + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        if i in status_map and status_map[i]:
            cv2.putText(frame, f"{bat}%", (cx - 16, cy - radius - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, border_color, 1)

    status = f"t={min(t, max_t)}/{max_t}"
    if replan_notice:
        status += "  [!] OBSTACLE + REPLAN"
    elif low_bat_notice:
        status += "  [B] LOW BAT -> CHARGER"
    else:
        status += "  |  R: Replay  Q: Quit"
    color_txt = (0, 220, 255) if (replan_notice or low_bat_notice) else (230, 230, 230)
    cv2.putText(frame, status, (15, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color_txt, 2)
    return frame


def main():
    global CELL
    grid = load_map()
    CELL = min(60, 660 // max(len(grid), len(grid[0])))
    paths = load_paths()
    events = load_events()
    chargers = load_chargers()
    status_map = load_status()
    base = draw_base(grid, paths, chargers)
    max_t = max(len(p) for p in paths) - 1

    if "nowindow" in sys.argv[1:]:
        frame = render_frame(base, paths, events, status_map, max_t, 0.0)
        cv2.imwrite("preview.png", frame)
        print("preview.png 저장 완료!", frame.shape)
        return

    if "gif" in sys.argv[1:]:
        gif_frames = []
        for t in range(max_t + 1):
            sub = 6 if t < max_t else 1
            for s in range(sub):
                frame = render_frame(base, paths, events, status_map, t, s / sub)
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                gif_frames.append(Image.fromarray(rgb))
        gif_name = next((arg for arg in sys.argv[1:] if arg.endswith(".gif")), "multi_amr_demo.gif")
        gif_frames.extend([gif_frames[-1]] * 12)
        gif_frames[0].save(
            gif_name,
            save_all=True,
            append_images=gif_frames[1:],
            duration=65,
            loop=0,
        )
        print(f"{gif_name} 저장 완료! (총 {len(gif_frames)} 프레임)")
        return

    while True:
        quit_flag = False
        for t in range(max_t + 1):
            steps = SUBSTEPS if t < max_t else 1
            for s in range(steps):
                alpha = s / SUBSTEPS
                frame = render_frame(base, paths, events, status_map, t, alpha)
                cv2.imshow("Multi-AMR Simulator", frame)
                key = cv2.waitKey(35) & 0xFF
                if key == ord("q"):
                    quit_flag = True
                    break
            if quit_flag:
                break
        if quit_flag:
            break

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
