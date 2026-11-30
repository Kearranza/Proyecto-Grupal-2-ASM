# Identificacion semiautomatica: calibra, aplica escalones, ajusta un modelo FOPDT y lo valida con datos nuevos
import argparse
import json
import time
from datetime import datetime
from pathlib import Path
import numpy as np
from banco import Banco
from calibrar import calibrar

DATOS = Path(__file__).resolve().parent.parent / "datos" / "identificacion"


def capturar(b, u1, u2):
    b.enviar(f"u{u1}")
    time.sleep(4)
    b.ser.reset_input_buffer()
    b.enviar(f"e{u2}")
    filas = b.bloque()
    d = np.array([[float(x) for x in l.split(",")] for l in filas[1:]])
    return d[:, 0], d[:, 1], d[:, 2]


def simular(t, du, k, L, tau, ts):
    # respuesta de G(s) = k e^{-Ls}/(tau s + 1) discretizada con ZOH a la entrada du
    a = np.exp(-ts / tau)
    n = int(round(L / ts))
    y = np.zeros(len(t))
    for i in range(1, len(t)):
        ue = du[i - 1 - n] if i - 1 - n >= 0 else 0.0
        y[i] = a * y[i - 1] + k * (1 - a) * ue
    return y


def ajustar(ensayos, ts):
    # busca L y tau en una malla; para cada par, K sale por minimos cuadrados en forma cerrada
    mejor = None
    for L in np.arange(0, 0.42, ts):
        for tau in np.arange(0.01, 0.6, 0.005):
            num = den = 0.0
            for t, du, dy in ensayos:
                s = simular(t, du, 1.0, L, tau, ts)
                num += s @ dy
                den += s @ s
            k = num / den if den > 0 else 0.0
            err = sum(np.sum((dy - simular(t, du, k, L, tau, ts)) ** 2) for t, du, dy in ensayos)
            if mejor is None or err < mejor[0]:
                mejor = (err, k, L, tau)
    return mejor[1:]


def ajuste_pct(y, yh):
    return 100 * (1 - np.linalg.norm(y - yh) / np.linalg.norm(y - y.mean()))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("puerto")
    p.add_argument("--pwm", type=int, default=150)
    p.add_argument("--du", type=int, default=15, help="tamano del escalon en us")
    p.add_argument("--antes", type=int, default=5, help="u inicial relativo al contacto")
    a = p.parse_args()

    carpeta = DATOS / datetime.now().strftime("%m%d_%H%M")
    carpeta.mkdir(parents=True, exist_ok=True)
    b = Banco(a.puerto)
    cal = calibrar(b, a.pwm)
    u1 = cal["u_contacto"] + a.antes
    u2 = u1 + a.du
    print(f"contacto u={cal['u_contacto']}  escalon {u1} -> {u2}")

    ensayos = []
    for r in range(1, 4):
        t, u, w = capturar(b, u1, u2)
        np.savetxt(carpeta / f"escalon_{r}.csv", np.column_stack([t, u, w]), delimiter=",",
                   header="t_s,u_us,rpm", comments="", fmt="%.3f")
        pre = t < 1.0
        ensayos.append((t, u - u[pre].mean(), w - w[pre].mean()))
        print(f"  ensayo {r}: caida de {w[t > 3].mean() - w[pre].mean():.1f} rpm")
    b.cerrar()

    ts = float(np.median(np.diff(ensayos[0][0])))
    k, L, tau = ajustar(ensayos[:2], ts)
    fits = [ajuste_pct(dy, simular(t, du, k, L, tau, ts)) for t, du, dy in ensayos]
    modelo = {"pwm": a.pwm, "u1": u1, "u2": u2, "K": k, "L": L, "tau": tau, "Ts": ts,
              "fit_estimacion": fits[:2], "fit_validacion": fits[2]}
    (carpeta / "modelo.json").write_text(json.dumps(modelo, indent=2))
    print(f"G(s) = {k:.3f} e^(-{L:.2f}s) / ({tau:.3f}s + 1)   [rpm/us]")
    print(f"ajuste estimacion = {fits[0]:.1f} %, {fits[1]:.1f} %   validacion (ensayo 3) = {fits[2]:.1f} %")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(6, 3))
        for i, (t, du, dy) in enumerate(ensayos, 1):
            ax.plot(t, dy, lw=0.7, label=f"Ensayo {i}" + (" (validacion)" if i == 3 else ""))
        ax.plot(ensayos[2][0], simular(ensayos[2][0], ensayos[2][1], k, L, tau, ts), "k--", label="Modelo")
        ax.set_xlabel("t (s)")
        ax.set_ylabel(r"$\Delta\omega$ (rpm)")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7)
        fig.savefig(carpeta / "identificacion.pdf", bbox_inches="tight")
    except ImportError:
        pass
    print(f"resultados -> {carpeta}")
