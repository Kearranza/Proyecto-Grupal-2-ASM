# Genera las figuras del paper a partir de los datos medidos (requiere matplotlib)
import csv
import json
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

RAIZ = Path(__file__).resolve().parent.parent
DATOS = RAIZ / "datos"
FIG = RAIZ / "docs" / "figuras"
FINALES = "finales_1130_0229.csv"

plt.rcParams.update({"font.size": 8, "font.family": "serif", "axes.grid": True, "grid.alpha": 0.3,
                     "lines.linewidth": 0.9, "legend.fontsize": 7, "savefig.bbox": "tight"})


def leer(ruta):
    with open(ruta) as f:
        filas = list(csv.DictReader(f))
    return {k: [float(r[k]) for r in filas] for k in filas[0]}


def mapa():
    fig, ax = plt.subplots(figsize=(3.4, 2.0))
    for pwm, col in ((150, "C0"), (200, "C3")):
        c = json.loads((DATOS / f"calibracion_pwm{pwm}.json").read_text())
        u = [m[0] for m in c["mapa"] if m[0] >= 660]
        w = [m[1] for m in c["mapa"] if m[0] >= 660]
        ax.plot(u, w, ".-", ms=2, color=col, label=f"PWM {pwm}")
        ax.axvline(c["u_contacto"], color=col, ls=":", lw=0.8)
    ax.set_xlabel(r"$u$ servo ($\mu$s)")
    ax.set_ylabel(r"$\omega$ (rpm)")
    ax.legend(loc="lower left")
    fig.savefig(FIG / "mapa.pdf")


def escalon():
    fig, ax = plt.subplots(figsize=(3.4, 1.9))
    for k in (1, 2, 3):
        d = leer(DATOS / "tarea2" / f"escalon{k}.csv")
        ax.plot(d["t_s"], d["rpm"], lw=0.6, alpha=0.8, label=f"Ensayo {k}")
    K, L, tau, w0 = -1.461, 0.14, 0.047, 273.5
    import math
    t = [i * 0.01 for i in range(701)]
    y = [w0 + (K * 20 * (1 - math.exp(-(ti - 1 - L) / tau)) if ti >= 1 + L else 0) for ti in t]
    ax.plot(t, y, "k--", lw=1.2, label="Modelo FOPDT")
    ax.set_xlabel("t (s)")
    ax.set_ylabel(r"$\omega$ (rpm)")
    ax.legend(ncol=2, loc="lower left")
    fig.savefig(FIG / "escalon.pdf")


def ajuste():
    casos = [("kp0.02_ki0.0_kd0.0_b5_1.csv", "P ($K_p$=0.02)"),
             ("kp0.02_ki0.3_kd0.0_b5_1.csv", "PI (0.02, 0.3)"),
             ("kp0.04_ki0.6_kd0.0_b5_1.csv", "PI (0.04, 0.6)"),
             ("kp0.04_ki0.3_kd0.001_b5_1.csv", "PID (0.04, 0.3, 0.001)")]
    fig, ax = plt.subplots(figsize=(3.4, 2.1))
    ref = None
    for archivo, nombre in casos:
        d = leer(DATOS / "ajuste" / archivo)
        ax.plot(d["t_s"], d["rpm_f"], label=nombre)
        ref = d
    ax.plot(ref["t_s"], ref["ref"], "k--", lw=1.2, label="Referencia")
    ax.set_xlim(-0.5, 6)
    ax.set_xlabel("t (s)")
    ax.set_ylabel(r"$\omega$ (rpm)")
    ax.legend(ncol=2, loc="lower left", fontsize=6)
    fig.savefig(FIG / "ajuste.pdf")


def finales():
    res = list(csv.DictReader(open(DATOS / "finales" / FINALES)))
    fig, ejes = plt.subplots(2, 2, figsize=(7.0, 3.2), sharex=True, gridspec_kw={"height_ratios": [2.2, 1]})
    for j, pwm in enumerate(("150", "200")):
        aw, au = ejes[0, j], ejes[1, j]
        for r in res:
            if r["pwm"] != pwm:
                continue
            d = leer(DATOS / "finales" / r["archivo"])
            col = "C1" if r["modo"] == "abierto" else "C0"
            et = "Lazo abierto" if r["modo"] == "abierto" else "PID"
            prim = r["rep"] == "1"
            aw.plot(d["t_s"], d["rpm_f"], color=col, alpha=0.75, label=et if prim else None)
            au.plot(d["t_s"], d["u_us"], color=col, alpha=0.75)
        aw.plot(d["t_s"], d["ref"], "k--", lw=1.2, label="Referencia")
        aw.set_title(f"PWM {pwm}")
        aw.set_ylabel(r"$\omega$ (rpm)")
        au.set_ylabel(r"$u$ ($\mu$s)")
        au.set_xlabel("t (s)")
        au.set_xlim(-0.5, 6)
        au.set_ylim(680, 760)
        if j == 0:
            aw.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(FIG / "finales.pdf")


def extras():
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.0, 1.9))
    for archivo, nombre, col in (("abierto_pert_2.csv", "Lazo abierto", "C1"), ("pid_pert_2.csv", "PID", "C0")):
        d = leer(DATOS / "extras" / "perturbacion" / archivo)
        a1.plot(d["t_s"], d["rpm_f"], color=col, label=nombre)
    a1.plot(d["t_s"], d["ref"], "k--", lw=1.2, label="Referencia")
    a1.axvline(4.0, color="gray", ls=":", lw=0.8)
    a1.set_title("Perturbación: +40 de PWM en t = 4 s")
    for archivo, nombre, col in (("sin_abs_1.csv", "Sin antibloqueo", "C3"), ("con_abs_1.csv", "Con antibloqueo", "C2")):
        d = leer(DATOS / "extras" / "abs" / archivo)
        a2.plot(d["t_s"], d["rpm_f"], color=col, label=nombre)
    a2.set_title("Frenado brusco a lazo abierto")
    for ax in (a1, a2):
        ax.set_xlabel("t (s)")
        ax.set_ylabel(r"$\omega$ (rpm)")
        ax.legend(loc="upper right", fontsize=6)
    fig.tight_layout()
    fig.savefig(FIG / "extras.pdf")


def tabla():
    res = list(csv.DictReader(open(DATOS / "finales" / FINALES)))
    filas = []
    for pwm in ("150", "200"):
        for modo in ("abierto", "pid"):
            sub = [r for r in res if r["pwm"] == pwm and r["modo"] == modo]
            def ms(k):
                v = [float(r[k]) for r in sub]
                m = sum(v) / len(v)
                s = (sum((x - m) ** 2 for x in v) / (len(v) - 1)) ** 0.5
                return m, s
            filas.append((pwm, modo, ms("IAE"), ms("RMSE"), ms("error_final"), ms("osc_std"), ms("sat_pct")))
    for f in filas:
        print(f[0], f[1], *[f"{m:.1f}±{s:.1f}" for m, s in f[2:]])


if __name__ == "__main__":
    FIG.mkdir(parents=True, exist_ok=True)
    mapa()
    escalon()
    ajuste()
    finales()
    extras()
    tabla()
    print(f"figuras -> {FIG}")
