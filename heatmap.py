import os
os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_csv(path):
    return np.loadtxt(path, delimiter=",", dtype=float)


def plot_grid(ax, data, title, cmap_name):
    masked = np.ma.masked_where(data < 0, data)
    cmap = plt.get_cmap(cmap_name).copy()
    cmap.set_bad(color="#374151")  # 선반(#)은 짙은 회색

    im = ax.imshow(masked, cmap=cmap, interpolation="nearest")
    ax.set_title(title, fontsize=12, fontweight="bold", pad=10)
    ax.set_xticks(range(data.shape[1]))
    ax.set_yticks(range(data.shape[0]))
    ax.tick_params(labelsize=7)

    # 각 칸에 숫자 표시 (0보다 큰 경우)
    vmax = data.max() if data.max() > 0 else 1
    for r in range(data.shape[0]):
        for c in range(data.shape[1]):
            val = int(data[r, c])
            if val > 0:
                txt_color = "white" if val > vmax * 0.55 else "black"
                ax.text(c, r, str(val), ha="center", va="center", color=txt_color, fontsize=7, fontweight="bold")

    plt.colorbar(im, ax=ax, fraction=0.046, pad=0.04)


def main():
    traffic = load_csv("traffic_map.csv")
    waits = load_csv("wait_map.csv")

    fig, axes = plt.subplots(1, 2, figsize=(11, 5))
    fig.patch.set_facecolor("#ffffff")

    plot_grid(axes[0], traffic, "8-Robot Traffic Density (Visits)", "YlOrRd")
    plot_grid(axes[1], waits, "Bottleneck Wait Hotspots (Waits)", "Reds")

    plt.tight_layout()
    plt.savefig("heatmap.png", dpi=150)
    print("heatmap.png 저장 완료!")


if __name__ == "__main__":
    main()
