# Corre maniobras de frenado (PID o accion fija), guarda los CSV y calcula metricas de desempeno
import argparse
import csv
import math
import time
from datetime import datetime
from pathlib import Path
from banco import Banco
from calibrar import calibrar, cargar

DATOS = Path(__file__).resolve().parent.parent / "datos"


def metricas(filas, lim=None, banda=0.05):
    t = [float(f["t_s"]) for f in filas]
    ref = [float(f["ref"]) for f in filas]
    w = [float(f["rpm"]) for f in filas]
    u = [int(f["u_us"]) for f in filas]
    e = [float(f["e"]) for f in filas]
    act = [i for i in range(len(t)) if t[i] >= 0]
    dt = t[1] - t[0]
    iae = sum(abs(e[i]) for i in act) * dt
    rmse = math.sqrt(sum(e[i] ** 2 for i in act) / len(act))
    wfin = ref[-1]
    # tiempo de frenado: desde t=0 hasta entrar y quedarse en la banda del valor final
    t_fren = None
    for i in act:
        if all(abs(w[j] - wfin) <= banda * wfin for j in range(i, len(w))):
            t_fren = t[i]
            break
    ult = [i for i in act if t[i] >= t[-1] - 2.0]
    media = sum(w[i] for i in ult) / len(ult)
    osc = math.sqrt(sum((w[i] - media) ** 2 for i in ult) / len(ult))
    # saturacion: muestras en las que la accion quedo en un limite del controlador
    sat = sum(1 for i in act if lim and u[i] in lim) / len(act) * 100
    return {"IAE": iae, "RMSE": rmse, "t_frenado": t_fren, "osc_std": osc,
            "w_final": media, "error_final": media - wfin, "sat_pct": sat}


def correr(b, cmd):
    b.ser.reset_input_buffer()
    b.enviar(cmd)
    lineas = b.bloque()
    return list(csv.DictReader(lineas))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("puerto")
    p.add_argument("--pwm", type=int, default=150)
    p.add_argument("--modo", choices=["pid", "abierto"], default="pid")
    p.add_argument("--wfin", type=float, default=160)
    p.add_argument("--ufijo", type=int, help="accion fija (lazo abierto); por defecto la prealimentacion de wfin")
    p.add_argument("--rampa", type=int, default=3000)
    p.add_argument("--sosten", type=int, default=3000)
    p.add_argument("--kp", type=float)
    p.add_argument("--ki", type=float)
    p.add_argument("--kd", type=float)
    p.add_argument("--banda", type=float, help="banda muerta del integral en rpm")
    p.add_argument("--adelanto", type=int, help="adelanto de la prealimentacion en ms")
    p.add_argument("--dither", type=float, help="amplitud del dither del servo en us")
    p.add_argument("--ff", type=int, choices=[0, 1])
    p.add_argument("--tustin", type=int, choices=[0, 1])
    p.add_argument("--ts", type=int)
    p.add_argument("--rep", type=int, default=3)
    p.add_argument("--calibrar", action="store_true", help="recalibrar en vez de usar la calibracion guardada")
    p.add_argument("--nombre", default="")
    a = p.parse_args()

    b = Banco(a.puerto)
    cal = calibrar(b, a.pwm) if a.calibrar else cargar(b, a.pwm)
    for k, cmd in [("kp", "kp"), ("ki", "ki"), ("kd", "kd")]:
        if getattr(a, k) is not None:
            b.enviar(f"{cmd}{getattr(a, k)}")
    if a.dither is not None:
        b.enviar(f"d{a.dither}")
    if a.adelanto is not None:
        b.enviar(f"l{a.adelanto}")
    if a.banda is not None:
        b.enviar(f"b{a.banda}")
    if a.ff is not None:
        b.enviar(f"g{a.ff}")
    if a.tustin is not None:
        b.enviar(f"z{a.tustin}")
    if a.ts is not None:
        b.enviar(f"t{a.ts}")
    b.enviar(f"r{a.rampa}")
    b.enviar(f"h{a.sosten}")

    if a.modo == "pid":
        cmd = f"p{int(a.wfin)}"
    else:
        pend = (cal["u_mitad"] - cal["u_contacto"]) / (cal["w0"] - cal["w_mitad"])
        ufijo = a.ufijo or round(cal["u_contacto"] + (cal["w0"] - a.wfin) * pend)
        cmd = f"a{ufijo}"

    sello = datetime.now().strftime("%m%d_%H%M")
    base = f"{a.modo}_pwm{a.pwm}_w{int(a.wfin)}{'_' + a.nombre if a.nombre else ''}_{sello}"
    if a.dither:
        base += f"_d{a.dither:g}"
    carpeta = DATOS / "experimentos"
    carpeta.mkdir(parents=True, exist_ok=True)
    resumen = carpeta / "resumen.csv"
    nuevo = not resumen.exists()

    with open(resumen, "a", newline="") as fr:
        wr = None
        for r in range(1, a.rep + 1):
            time.sleep(3)
            filas = correr(b, cmd)
            ruta = carpeta / f"{base}_{r}.csv"
            with open(ruta, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=filas[0].keys())
                w.writeheader()
                w.writerows(filas)
            lim = None
            if a.modo == "pid":
                lim = (round(cal["u_contacto"] - 10), round(cal["u_mitad"] + (cal["u_mitad"] - cal["u_contacto"]) / 2))
            m = metricas(filas, lim)
            fila = {"archivo": ruta.name, "modo": a.modo, "pwm": a.pwm, "wfin": a.wfin, "cmd": cmd,
                    "kp": a.kp, "ki": a.ki, "kd": a.kd, **{k: (round(v, 3) if v is not None else "") for k, v in m.items()}}
            if wr is None:
                wr = csv.DictWriter(fr, fieldnames=fila.keys())
                if nuevo:
                    wr.writeheader()
            wr.writerow(fila)
            print(f"{ruta.name}: IAE={m['IAE']:.1f}  RMSE={m['RMSE']:.1f}  t_fren={m['t_frenado']}  "
                  f"osc={m['osc_std']:.1f}  sat={m['sat_pct']:.0f}%")
    b.cerrar()
