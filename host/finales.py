# Experimentos finales: 2 velocidades iniciales x (lazo abierto, PID) x repeticiones, con calibracion por velocidad
import argparse
import csv
import time
from datetime import datetime
from pathlib import Path
from banco import Banco
from calibrar import calibrar
from experimento import correr, metricas

DATOS = Path(__file__).resolve().parent.parent / "datos" / "finales"

p = argparse.ArgumentParser()
p.add_argument("puerto")
p.add_argument("--pwms", default="150,200")
p.add_argument("--fraccion", type=float, default=0.58, help="velocidad final como fraccion de la velocidad libre")
p.add_argument("--rep", type=int, default=3)
p.add_argument("--dither", type=float, default=3)
a = p.parse_args()

DATOS.mkdir(parents=True, exist_ok=True)
sello = datetime.now().strftime("%m%d_%H%M")
resumen = DATOS / f"finales_{sello}.csv"
b = Banco(a.puerto)
b.enviar(f"d{a.dither}")

with open(resumen, "w", newline="") as fr:
    wr = None
    for pwm in map(int, a.pwms.split(",")):
        cal = calibrar(b, pwm)
        wfin = round(a.fraccion * cal["w0"])
        pend = (cal["u_mitad"] - cal["u_contacto"]) / (cal["w0"] - cal["w_mitad"])
        ufijo = round(cal["u_contacto"] + (cal["w0"] - wfin) * pend)
        lim = (round(cal["u_contacto"] - 10), round(cal["u_mitad"] + (cal["u_mitad"] - cal["u_contacto"]) / 2))
        print(f"PWM {pwm}: w0={cal['w0']:.0f} rpm  wfin={wfin} rpm  accion fija u={ufijo}")
        b.enviar(f"m{pwm}")
        time.sleep(4)
        # se alternan las condiciones para que el desgaste del freno afecte a ambas por igual
        for r in range(1, a.rep + 1):
            for modo, cmd in (("abierto", f"a{ufijo}"), ("pid", f"p{wfin}")):
                time.sleep(3)
                filas = correr(b, cmd)
                nombre = f"{modo}_pwm{pwm}_w{wfin}_{r}.csv"
                with open(DATOS / nombre, "w", newline="") as f:
                    w = csv.DictWriter(f, fieldnames=filas[0].keys())
                    w.writeheader()
                    w.writerows(filas)
                m = metricas(filas, lim if modo == "pid" else None)
                fila = {"modo": modo, "pwm": pwm, "w0": cal["w0"], "wfin": wfin, "rep": r, "archivo": nombre,
                        **{k: (round(v, 3) if v is not None else "") for k, v in m.items()}}
                if wr is None:
                    wr = csv.DictWriter(fr, fieldnames=fila.keys())
                    wr.writeheader()
                wr.writerow(fila)
                fr.flush()
                print(f"  {nombre}: IAE={m['IAE']:.1f}  RMSE={m['RMSE']:.1f}  t_fren={m['t_frenado']}  "
                      f"osc={m['osc_std']:.1f}  e_final={m['error_final']:.1f}  sat={m['sat_pct']:.0f}%")
b.cerrar()
print(f"resumen -> {resumen}")
