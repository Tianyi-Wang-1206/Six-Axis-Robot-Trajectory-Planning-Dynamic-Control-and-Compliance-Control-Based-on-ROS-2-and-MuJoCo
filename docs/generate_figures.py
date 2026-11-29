#!/usr/bin/env python3
"""Reproduce the technical document's vector plots; no ROS processes are started.

Friction parameters are read from the production header. The prescribed-motion
examples compare constitutive models, not measured robot trajectories. The
planning examples illustrate the equations using explicitly stated parameters.
"""

from pathlib import Path
import os
import re

os.environ.setdefault("MPLCONFIGDIR", "/tmp/six-axis-robot-matplotlib")
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(__file__).resolve().parent / "figures"
BLUE, ORANGE, GRAY = "#17638d", "#c75a18", "#73808c"
plt.rcParams.update({
    "font.family": "DejaVu Serif", "mathtext.fontset": "dejavuserif",
    "font.size": 9, "axes.titlesize": 10, "axes.labelsize": 9,
    "legend.fontsize": 8, "xtick.labelsize": 8, "ytick.labelsize": 8,
    "pdf.fonttype": 42, "ps.fonttype": 42,
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.alpha": .20, "grid.linewidth": .5,
    "lines.linewidth": 1.6,
})


def parameters():
    headers = list(ROOT.glob("src/*hardware/include/*hardware/lugre_friction.hpp"))
    if len(headers) != 1:
        raise RuntimeError("Expected one production LuGre parameter header")
    match = re.search(r'\{"joint1",\s*\{([^}]+)\}', headers[0].read_text())
    if match is None:
        raise RuntimeError("Joint 1 parameters not found")
    return tuple(float(v.strip()) for v in match.group(1).split(","))


def save(fig, name):
    fig.savefig(OUT / (name + ".pdf"), metadata={
        "Title": name.replace("_", " "), "Author": "Six-axis robot project",
        "Subject": "Implementation-based mathematical illustration",
        "CreationDate": None, "ModDate": None,
    })
    plt.close(fig)


def friction_figures():
    fc, fs, vs, sigma0, sigma1, fv = parameters()

    def reduced(v):
        return fv * v + fc * np.tanh(300 * v)

    def steady(v):
        return (fc + (fs - fc) * np.exp(-(v / vs) ** 2)) * np.sign(v) + fv * v

    fig, axes = plt.subplots(1, 2, figsize=(6.3, 2.9), layout="constrained")
    for sign in [-1, 1]:
        v = sign * np.linspace(1e-6, .15, 2000)
        axes[0].plot(v, steady(v), color=BLUE,
                     label="LuGre sliding" if sign == 1 else None)
    v = np.linspace(-.15, .15, 3001)
    axes[0].plot(v, reduced(v), "--", color=ORANGE, label="Reduced")
    axes[0].scatter([0, 0], [-fs, fs], s=24, facecolor="white", edgecolor=BLUE, zorder=5)
    axes[0].set(xlabel="Velocity [rad/s]", ylabel="Friction torque [Nm]",
                title="(a) Sliding branches", xlim=(-.15, .15))
    axes[0].legend(loc="upper left", framealpha=.95, fontsize=7.5)
    v = np.linspace(.008, .12, 2000)
    axes[1].plot(v, steady(v), color=BLUE)
    axes[1].plot(v, reduced(v), "--", color=ORANGE)
    axes[1].axvspan(.08, .12, color=GRAY, alpha=.13)
    axes[1].text(.1, 1.76, "ID speed\nregion", ha="center", va="top", fontsize=8)
    axes[1].set(xlabel="Positive velocity [rad/s]", ylabel="Friction torque [Nm]",
                title="(b) Stribeck region", xlim=(.008, .12), ylim=(1.45, 1.8))
    save(fig, "friction_steady_comparison")

    h = 1e-4
    t = np.arange(20001) * h
    v = np.zeros_like(t)
    first = (t > 0) & (t < .5)
    second = (t > 1) & (t < 1.5)
    v[first] = .1 * np.sin(2 * np.pi * t[first])
    v[second] = -.1 * np.sin(2 * np.pi * (t[second] - 1))
    z, tau = 0.0, np.empty_like(t)
    for k, speed in enumerate(v):
        g = fc + (fs - fc) * np.exp(-(speed / vs) ** 2)
        rate = sigma0 * abs(speed) / g
        zdot = speed - rate * z
        tau[k] = sigma0 * z + sigma1 * zdot + fv * speed
        if speed != 0:
            zinf = np.copysign(g / sigma0, speed)
            z += (zinf - z) * (-np.expm1(-rate * h))
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(6.3, 4.25),
                             height_ratios=[1, 1.65], layout="constrained")
    axes[0].plot(t, v, color=GRAY)
    axes[0].set(ylabel="Velocity [rad/s]", title="Prescribed motion with two standstill intervals")
    axes[1].plot(t, tau, color=BLUE, label="Dynamic LuGre")
    axes[1].plot(t, reduced(v), "--", color=ORANGE, label="Memoryless reduced model")
    axes[1].set(xlabel="Time [s]", ylabel="Friction torque [Nm]", xlim=(0, 2))
    axes[1].legend(loc="lower left", framealpha=.95)
    for ax in axes:
        ax.axvspan(.5, 1, color=GRAY, alpha=.12)
        ax.axvspan(1.5, 2, color=GRAY, alpha=.12)
    axes[1].annotate("Bristle torque retained at zero velocity", xy=(.8, tau[8000]),
                     xytext=(1.18, 1.75), fontsize=8, ha="center",
                     arrowprops={"arrowstyle": "->", "color": BLUE})
    save(fig, "friction_memory_comparison")


def scurve_figure():
    # An illustrative seven-phase motion, deliberately below physical joint caps.
    distance, vmax, amax, jmax = .6, .6, 2., 20.
    tj = amax / jmax
    ta = tj + vmax / amax
    tv = (distance - vmax * ta) / vmax
    durations = [tj, ta - 2*tj, tj, tv, tj, ta - 2*tj, tj]
    jerks = [jmax, 0., -jmax, 0., -jmax, 0., jmax]
    edges = np.r_[0., np.cumsum(durations)]
    times, states, jvalues = [], [], []
    q = v = a = 0.
    for start, duration, jerk in zip(edges[:-1], durations, jerks):
        local = np.linspace(0, duration, 150, endpoint=False)
        states.append(np.array([q + v*local + .5*a*local**2 + jerk*local**3/6,
                                v + a*local + .5*jerk*local**2,
                                a + jerk*local]))
        times.append(start + local)
        jvalues.append(np.full_like(local, jerk))
        q, v, a = (q + v*duration + .5*a*duration**2 + jerk*duration**3/6,
                   v + a*duration + .5*jerk*duration**2, a + jerk*duration)
    t = np.r_[np.concatenate(times), edges[-1]]
    state = np.column_stack([np.concatenate(states, axis=1), [q, v, a]])
    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(6.3, 5.8), layout="constrained")
    for ax, y, label in zip(axes[:3], state, ["Position [rad]", "Velocity [rad/s]", "Acceleration [rad/s²]"]):
        ax.plot(t, y, color=BLUE)
        ax.set_ylabel(label)
    axes[3].step(t, np.r_[np.concatenate(jvalues), 0.], where="post", color=ORANGE)
    axes[3].set(xlabel="Time [s]", ylabel="Jerk [rad/s³]", xlim=(0, edges[-1]))
    for ax in axes:
        for edge in edges[1:-1]:
            ax.axvline(edge, color=GRAY, alpha=.4, linewidth=.6, linestyle=":")
    for k in range(7):
        axes[0].text((edges[k]+edges[k+1])/2, .64, str(k+1), ha="center", fontsize=8)
    axes[0].set_ylim(-.02, .7)
    axes[0].set_title("Seven jerk phases; continuous position, velocity, and acceleration")
    save(fig, "s_curve_phases")


def pause_figure():
    x = np.linspace(0, 1, 1001)
    sigma = 1 - (35*x**4 - 84*x**5 + 70*x**6 - 20*x**7)
    advance = x - 7*x**5 + 14*x**6 - 10*x**7 + 2.5*x**8
    fig, axes = plt.subplots(1, 2, figsize=(6.3, 2.8), layout="constrained")
    axes[0].plot(x, sigma, color=BLUE)
    axes[0].set(xlabel=r"Normalized pause time $s=t/T_d$", ylabel=r"Reference clock rate $\sigma$",
                title="(a) Smooth clock slowdown", xlim=(0, 1), ylim=(-.03, 1.03))
    axes[1].plot(x, advance, color=BLUE, label="Paused clock")
    axes[1].plot(x, x, "--", color=GRAY, label="Unchanged clock")
    axes[1].scatter([1], [.5], color=ORANGE, zorder=4)
    axes[1].set(xlabel=r"Normalized pause time $s=t/T_d$", ylabel=r"Consumed reference time $\Delta\tau/T_d$",
                title="(b) Half the original time consumed", xlim=(0, 1), ylim=(0, 1.04))
    axes[1].legend(loc="upper left")
    save(fig, "pause_time_scaling")


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    friction_figures()
    scurve_figure()
    pause_figure()
    print("Generated four vector figures in", OUT)
