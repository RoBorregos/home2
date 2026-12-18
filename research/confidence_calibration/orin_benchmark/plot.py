import json
import sys
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

d = json.load(open(sys.argv[1]))
S, rows = d["summary"], [r for r in d["rows"] if r.get("extracted")]
TXT, TXT2, GRID = "#1f1f1f", "#6b6b6b", "#e6e6e6"
C = ["#257de0", "#f47230", "#00b894", "#f2a600"]
plt.rcParams.update(
    {
        "font.size": 10,
        "text.color": TXT,
        "axes.labelcolor": TXT2,
        "xtick.color": TXT2,
        "ytick.color": TXT2,
        "axes.edgecolor": GRID,
    }
)

fig, (ax, ax2) = plt.subplots(
    1, 2, figsize=(13.5, 5.2), gridspec_kw={"width_ratios": [1.7, 1]}
)
labels = {
    "always_confirm": "Always confirm",
    "legacy_0.7 (main)": "Current (main) 0.7/0.7",
    "legacy_0.7 + fix": "0.7/0.7 + normalization fix",
    "three_way tau=0.52/0.5": "Three-way τ 0.52/0.50",
    "three_way tau=0.9/0.3 (default)": "Three-way τ 0.90/0.30 (default)",
}
names = list(labels)[::-1]
parts = []
for n in names:
    p = S["policies"][n]
    parts.append(
        [
            p["accept"] - p["wrong_accepted"],
            p["wrong_accepted"],
            p["confirm"],
            p["repeat"],
        ]
    )
parts = np.array(parts) * 100
segs = [
    "Accepted, correct",
    "Accepted, WRONG (−40)",
    "“Did you say X?” (non-essential)",
    "“Could you repeat?” (free)",
]
left = np.zeros(len(names))
for j in range(4):
    ax.barh(
        range(len(names)),
        parts[:, j],
        left=left,
        height=0.6,
        color=C[j],
        edgecolor="white",
        linewidth=2,
        label=segs[j],
    )
    for i, v in enumerate(parts[:, j]):
        if v >= 6:
            ax.text(
                left[i] + v / 2,
                i,
                f"{v:.0f}%",
                ha="center",
                va="center",
                color="white",
                fontsize=9,
                fontweight="bold",
            )
    left += parts[:, j]
for i, n in enumerate(names):
    ax.text(
        101,
        i,
        f"{S['policies'][n]['points_per_attempt']:+.1f} pts",
        va="center",
        color=TXT,
        fontsize=9,
    )
ax.text(101, len(names) - 0.35, "HRIC pts/attempt", color=TXT2, fontsize=8)
ax.set_yticks(range(len(names)), [labels[n] for n in names])
ax.set_xlim(0, 112)
ax.set_xticks([0, 25, 50, 75, 100], ["0%", "25%", "50%", "75%", "100%"])
ax.set_xlabel("share of attempts")
ax.legend(
    loc="upper center", bbox_to_anchor=(0.45, -0.12), ncol=2, frameon=False, fontsize=9
)
for s in ("top", "right", "left"):
    ax.spines[s].set_visible(False)
ax.set_title("Decision per attempt", loc="left", fontweight="bold")

y = np.array([r["correct"] for r in rows])
for key, lab, col in (
    ("legacy_conf", "Current avg word confidence", C[0]),
    ("p", "Calibrated model p(correct)", C[1]),
):
    s = np.array(
        [r["features"]["legacy_conf"] if key == "legacy_conf" else r["p"] for r in rows]
    )
    th = np.r_[np.inf, np.sort(np.unique(s))[::-1]]
    tpr = [((s >= t) & y).sum() / y.sum() for t in th]
    fpr = [((s >= t) & ~y).sum() / (~y).sum() for t in th]
    ax2.plot(fpr, tpr, color=col, lw=2, label=f"{lab}  (AUROC {S['auroc'][key]:.2f})")
ax2.plot([0, 1], [0, 1], color=GRID, lw=1, ls="--")
ax2.set_xlabel("false accept rate")
ax2.set_ylabel("true accept rate")
ax2.grid(color=GRID, lw=0.6)
ax2.set_axisbelow(True)
for s in ("top", "right"):
    ax2.spines[s].set_visible(False)
ax2.legend(loc="lower right", frameon=False, fontsize=9)
ax2.set_title("Does the score predict a right value?", loc="left", fontweight="bold")

fig.suptitle(
    f"#1384 benchmark on Jetson AGX Orin — robot Whisper distil-large-v3 (fp16, GPU), "
    f"{S['n_utterances']} Kokoro utterances, 12 voices (6 accented), noise/reverb/distance",
    x=0.01,
    ha="left",
    fontsize=11,
    color=TXT,
)
fig.text(
    0.01,
    0.005,
    f"Synthetic (TTS) speech; extraction LLM emulated by rules; single attempt per utterance. "
    f"Extraction error rate {S['extraction_error_rate'] * 100:.0f}%. STT latency {S['stt_latency_mean_s']:.2f}s mean / "
    f"{S['stt_latency_p95_s']:.2f}s p95. Model and τ 0.52/0.50 fitted on an earlier edge-tts proxy, not on this data.",
    fontsize=8,
    color=TXT2,
)
fig.tight_layout(rect=(0, 0.03, 1, 0.95))
fig.savefig(sys.argv[2], dpi=150, facecolor="white")
