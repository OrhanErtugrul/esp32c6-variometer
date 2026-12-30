"""
Variometer flight-log analysis
Usage :  python vario_analysis.py VARIO_001.CSV
Output:  VARIO_001.png (3-panel plot) + a summary on the console
"""
import sys
import numpy as np
import matplotlib.pyplot as plt

def main(path):
    d = np.genfromtxt(path, delimiter=",", names=True)
    t = (d["t_ms"] - d["t_ms"][0]) / 1000.0
    baro, h, v, acc, bias = d["baro_m"], d["kalman_m"], d["kalman_v"], d["acc_up"], d["acc_bias"]
    # Shift the barometer altitude to the Kalman zero (the Kalman altitude may have been re-zeroed with BOOT)
    baro_rel = baro - np.median(baro - h)

    # Naive method: direct derivative of the barometer altitude
    dt = np.diff(t)
    v_naive = np.diff(baro) / np.where(dt > 0, dt, np.nan)
    rate = 1.0 / np.median(dt)

    # Still segments: Kalman velocity stays small for at least one second
    win = max(int(rate), 1)
    still = np.convolve(np.abs(v) < 0.15, np.ones(win) / win, mode="same") > 0.99

    print(f"File            : {path}")
    print(f"Duration        : {t[-1]:.1f} s, {len(t)} samples, ~{rate:.1f} Hz")
    print(f"Altitude        : min {h.min():+.2f} m, max {h.max():+.2f} m")
    print(f"Velocity (KF)   : min {v.min():+.2f} m/s, max {v.max():+.2f} m/s")
    if still.sum() > win:
        sv = still[1:]
        print(f"At rest         : Kalman velocity noise {v[still].std():.3f} m/s | "
              f"raw baro derivative noise {np.nanstd(v_naive[sv]):.2f} m/s  "
              f"(-> {np.nanstd(v_naive[sv]) / v[still].std():.0f}x improvement)")
    print(f"Accel bias      : start {bias[0]:+.3f}, end {bias[-1]:+.3f} m/s^2")

    fig, ax = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    ax[0].plot(t, baro_rel, color="#9bb7e0", lw=0.8, label="Barometer (raw)")
    ax[0].plot(t, h, color="#c0392b", lw=1.6, label="Kalman")
    ax[0].set_ylabel("Altitude (m)")
    ax[0].legend(loc="upper left")

    ax[1].plot(t[1:], v_naive, color="#cccccc", lw=0.6, label="Raw baro derivative")
    ax[1].plot(t, v, color="#27ae60", lw=1.6, label="Kalman velocity")
    lim = max(3.0, 1.3 * np.abs(v).max())
    ax[1].set_ylim(-lim, lim)
    ax[1].set_ylabel("Vertical speed (m/s)")
    ax[1].legend(loc="upper left")

    ax[2].plot(t, acc, color="#8e44ad", lw=0.8, label="Vertical accel (world frame)")
    ax[2].plot(t, bias, color="#e67e22", lw=1.6, label="Kalman accel-bias estimate")
    ax[2].set_ylabel("Accel (m/s²)")
    ax[2].set_xlabel("Time (s)")
    ax[2].legend(loc="upper left")
    for a in ax:
        a.grid(alpha=0.3)
    fig.suptitle(f"Variometer log - {path}")
    fig.tight_layout()
    out = path.rsplit(".", 1)[0] + ".png"
    fig.savefig(out, dpi=130)
    print(f"Plot            : {out}")
    if "--no-show" not in sys.argv:
        plt.show()

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python vario_analysis.py VARIO_001.CSV")
        sys.exit(1)
    main(sys.argv[1])
