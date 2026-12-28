import os
os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd


def main():
    df = pd.read_csv("summary.csv")
    print(df.to_string(index=False))

    fig, axes = plt.subplots(1, 2, figsize=(10, 4.2))
    fig.patch.set_facecolor("#ffffff")

    methods = df["method"].tolist()
    colors = ["#ef4444", "#2563eb"]

    # 1) 충돌 횟수 비교
    ax1 = axes[0]
    bars1 = ax1.bar(methods, df["conflicts"], color=colors, width=0.5)
    ax1.set_title("Collision Count (Lower is Better)", fontsize=12, fontweight="bold", pad=10)
    ax1.set_ylabel("Collisions")
    ax1.set_ylim(0, max(df["conflicts"].max() + 1, 2))
    ax1.grid(axis="y", linestyle="--", alpha=0.4)
    for bar, val in zip(bars1, df["conflicts"]):
        ax1.text(bar.get_x() + bar.get_width() / 2, val + 0.08, f"{int(val)}",
                 ha="center", va="bottom", fontweight="bold")

    # 2) 로봇별 이동 스텝 비교
    ax2 = axes[1]
    robots = ["Robot A", "Robot B", "Robot C"]
    naive_steps = [df.loc[0, "steps_a"], df.loc[0, "steps_b"], df.loc[0, "steps_c"]]
    safe_steps = [df.loc[1, "steps_a"], df.loc[1, "steps_b"], df.loc[1, "steps_c"]]

    x = range(len(robots))
    w = 0.35
    b1 = ax2.bar([i - w / 2 for i in x], naive_steps, width=w, label="Naive A* (Collision)", color="#ef4444", alpha=0.85)
    b2 = ax2.bar([i + w / 2 for i in x], safe_steps, width=w, label="Time-Space A* (Safe)", color="#2563eb")
    ax2.set_title("Steps per Robot", fontsize=12, fontweight="bold", pad=10)
    ax2.set_xticks(list(x))
    ax2.set_xticklabels(robots)
    ax2.set_ylabel("Steps")
    ax2.set_ylim(0, max(max(naive_steps), max(safe_steps)) + 4)
    ax2.grid(axis="y", linestyle="--", alpha=0.4)
    ax2.legend(fontsize=9)

    for bars in (b1, b2):
        for bar in bars:
            val = bar.get_height()
            ax2.text(bar.get_x() + bar.get_width() / 2, val + 0.25, f"{int(val)}",
                     ha="center", va="bottom", fontsize=9)

    plt.tight_layout()
    plt.savefig("benchmark.png", dpi=150)
    print("benchmark.png 저장 완료!")


if __name__ == "__main__":
    main()
