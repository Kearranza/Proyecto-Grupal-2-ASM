# Barrido de ganancias del PID en una sola sesion: corre cada configuracion y resume sus metricas
import argparse
import csv
import time
from datetime import datetime
from pathlib import Path
from banco import Banco
from calibrar import cargar
from experimento import correr, metricas

DATOS = Path(__file__).resolve().parent.parent / "datos" / "ajuste"

# (kp, ki, kd, banda del integral en rpm)
CONFIGS = [
    (0.02, 0.0, 0.0, 5),
    (0.04, 0.0, 0.0, 5),
    (0.02, 0.3, 0.0, 5),
    (0.04, 0.3, 0.0, 5),
    (0.02, 0.6, 0.0, 5),
    (0.04, 0.6, 0.0, 5),
    (0.04, 0.3, 0.001, 5),
    (0.04, 0.3, 0.003, 5),
]

p = argparse.ArgumentParser()
p.add_argument("puerto")
p.add_argument("--pwm", type=int, default=150)
p.add_argument("--wfin", type=float, default=160)
p.add_argument("--rep", type=int, default=1)
a = p.parse_args()

DATOS.mkdir(parents=True, exist_ok=True)
sello = datetime.now().strftime("%m%d_%H%M")
resumen = DATOS / f"ajuste_{sello}.csv"
b = Banco(a.puerto)
cal = cargar(b, a.pwm)
lim = (round(cal["u_contacto"] - 10), round(cal["u_mitad"] + (cal["u_mitad"] - cal["u_contacto"]) / 2))

with open(resumen, "w", newline="") as fr:
    wr = None
    for kp, ki, kd, banda in CONFIGS:
        for cmd in (f"kp{kp}", f"ki{ki}", f"kd{kd}", f"b{banda}"):
            b.enviar(cmd)
        for r in range(1, a.rep + 1):
            time.sleep(3)
            filas = correr(b, f"p{int(a.wfin)}")
            nombre = f"kp{kp}_ki{ki}_kd{kd}_b{banda}_{r}.csv"
            with open(DATOS / nombre, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=filas[0].keys())
                w.writeheader()
                w.writerows(filas)
            m = metricas(filas, lim)
            fila = {"kp": kp, "ki": ki, "kd": kd, "banda": banda, "rep": r,
                    **{k: (round(v, 3) if v is not None else "") for k, v in m.items()}}
            if wr is None:
                wr = csv.DictWriter(fr, fieldnames=fila.keys())
                wr.writeheader()
            wr.writerow(fila)
            fr.flush()
            print(f"kp={kp} ki={ki} kd={kd}: IAE={m['IAE']:.1f}  RMSE={m['RMSE']:.1f}  "
                  f"osc={m['osc_std']:.1f}  e_final={m['error_final']:.1f}  sat={m['sat_pct']:.0f}%")
b.cerrar()
print(f"resumen -> {resumen}")
