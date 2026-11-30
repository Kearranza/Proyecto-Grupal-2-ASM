# Experimentos de los puntos extra: muestreo, programacion de ganancias, perturbacion y antibloqueo
import argparse
import csv
import time
from datetime import datetime
from pathlib import Path
from banco import Banco
from calibrar import calibrar, u_para
from experimento import correr, metricas

DATOS = Path(__file__).resolve().parent.parent / "datos" / "extras"


def limites(cal):
    return (round(cal["u_contacto"] - 10), round(cal["u_mitad"] + (cal["u_mitad"] - cal["u_contacto"]) / 2))


def metricas_abs(filas, w0):
    t = [float(f["t_s"]) for f in filas]
    w = [float(f["rpm"]) for f in filas]
    lib = [int(f["abs"]) for f in filas]
    act = [i for i in range(len(t)) if t[i] >= 0]
    bloqueo = 0.15 * w0
    eventos = sum(1 for i in act[1:] if lib[i] == 1 and lib[i - 1] == 0)
    return {"w_min": min(w[i] for i in act),
            "pct_bloqueado": sum(1 for i in act if w[i] < bloqueo) / len(act) * 100,
            "w_media": sum(w[i] for i in act) / len(act),
            "eventos_abs": eventos,
            "pct_liberado": sum(lib[i] for i in act) / len(act) * 100}


def guardar(carpeta, nombre, filas):
    with open(carpeta / nombre, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=filas[0].keys())
        w.writeheader()
        w.writerows(filas)


def correr_casos(b, carpeta, casos, rep, comun, resumen, calcular):
    # casos: lista de (nombre, comandos de ajuste, comando de la maniobra); se alternan en cada repeticion
    wr = None
    with open(resumen, "w", newline="") as fr:
        for r in range(1, rep + 1):
            for nombre, ajustes, cmd in casos:
                for c in comun + ajustes:
                    b.enviar(c)
                time.sleep(3)
                filas = correr(b, cmd)
                if "fac" not in filas[0]:
                    raise RuntimeError("el Arduino tiene un firmware viejo: subir firmware/banco/banco.ino y repetir")
                archivo = f"{nombre}_{r}.csv"
                guardar(carpeta, archivo, filas)
                m = calcular(nombre, filas)
                fila = {"caso": nombre, "rep": r, "archivo": archivo,
                        **{k: (round(v, 3) if isinstance(v, float) else v) for k, v in m.items()}}
                if wr is None:
                    wr = csv.DictWriter(fr, fieldnames=fila.keys())
                    wr.writeheader()
                wr.writerow(fila)
                fr.flush()
                print(f"  {archivo}: " + "  ".join(f"{k}={v:.1f}" if isinstance(v, float) else f"{k}={v}"
                                                  for k, v in m.items() if v is not None))


def fmt(m):
    return {k: v for k, v in m.items() if k in ("IAE", "RMSE", "osc_std", "error_final", "sat_pct", "w_final")}


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("puerto")
    p.add_argument("prueba", choices=["muestreo", "ganancias", "perturbacion", "abs"])
    p.add_argument("--rep", type=int, default=3)
    p.add_argument("--fraccion", type=float, default=0.58)
    a = p.parse_args()

    carpeta = DATOS / a.prueba
    carpeta.mkdir(parents=True, exist_ok=True)
    resumen = carpeta / f"resumen_{datetime.now().strftime('%m%d_%H%M')}.csv"
    b = Banco(a.puerto)
    base = ["kp0.04", "ki0.3", "kd0.001", "b5", "d3", "l200", "r3000", "h3000", "t20", "z0", "n0", "v0", "j0"]

    if a.prueba == "muestreo":
        # Ts = 20 y 40 ms, integral rectangular (Euler) y trapezoidal (Tustin)
        cal = calibrar(b, 150)
        wfin = round(a.fraccion * cal["w0"])
        casos = [("ts20_euler", ["t20", "z0"], f"p{wfin}"), ("ts20_tustin", ["t20", "z1"], f"p{wfin}"),
                 ("ts40_euler", ["t40", "z0"], f"p{wfin}"), ("ts40_tustin", ["t40", "z1"], f"p{wfin}")]
        correr_casos(b, carpeta, casos, a.rep, base, resumen, lambda n, f: fmt(metricas(f, limites(cal))))

    elif a.prueba == "ganancias":
        # ganancias fijas contra programadas segun la pendiente local del freno, a las dos velocidades
        for pwm in (150, 200):
            cal = calibrar(b, pwm)
            wfin = round(a.fraccion * cal["w0"])
            b.enviar(f"m{pwm}")
            time.sleep(4)
            casos = [(f"fijas_pwm{pwm}", ["j0"], f"p{wfin}"), (f"programadas_pwm{pwm}", ["j1"], f"p{wfin}")]
            correr_casos(b, carpeta, casos, a.rep, base, carpeta / f"{resumen.stem}_pwm{pwm}.csv",
                         lambda n, f: fmt(metricas(f, limites(cal))))

    elif a.prueba == "perturbacion":
        # escalon de +40 en el PWM del motor 1 s despues de terminar la rampa, con PID y con accion fija
        cal = calibrar(b, 150)
        wfin = round(a.fraccion * cal["w0"])
        ufijo = u_para(cal, wfin)
        comun = base + ["h4000", "v40", "y4000"]
        casos = [("abierto_pert", [], f"a{ufijo}"), ("pid_pert", [], f"p{wfin}")]
        correr_casos(b, carpeta, casos, a.rep, comun, resumen,
                     lambda n, f: fmt(metricas(f, limites(cal) if n.startswith("pid") else None)))

    else:
        # frenado brusco a lazo abierto (accion que bloquea el disco) sin y con la logica antibloqueo
        cal = calibrar(b, 150)
        ufuerte = cal["u_mitad"] + (cal["u_mitad"] - cal["u_contacto"])
        print(f"accion de frenado brusco u={ufuerte}")
        comun = base + ["d0", "r1000", "h3000"]
        casos = [("sin_abs", ["n0"], f"a{ufuerte}"), ("con_abs", ["n1"], f"a{ufuerte}")]
        correr_casos(b, carpeta, casos, a.rep, comun, resumen, lambda n, f: metricas_abs(f, cal["w0"]))

    b.cerrar()
    print(f"resultados -> {carpeta}")
