# Calibra el freno: punto de contacto, punto de media velocidad y mapa estatico u -> w
import json
import sys
import time
from pathlib import Path
from banco import Banco

DATOS = Path(__file__).resolve().parent.parent / "datos"


def ruta_cal(pwm):
    return DATOS / f"calibracion_pwm{pwm}.json"


def tabla(cal, n=12):
    # mapa suavizado y monotono (w decreciente con u) muestreado en n niveles de velocidad
    mapa = [m for m in cal["mapa"] if m[0] >= cal["u_contacto"] - 4]
    us = [m[0] for m in mapa]
    ws = [sum(m[1] for m in mapa[max(0, i - 2):i + 3]) / len(mapa[max(0, i - 2):i + 3]) for i in range(len(mapa))]
    for i in range(1, len(ws)):
        ws[i] = min(ws[i], ws[i - 1])
    puntos = [(int(us[0]), ws[0])]
    for k in range(1, n):
        objetivo = ws[0] + (ws[-1] - ws[0]) * k / (n - 1)
        # el ultimo nivel puede quedar apenas por debajo de ws[-1] por redondeo; en ese caso se usa el ultimo punto
        i = next((j for j in range(len(ws)) if ws[j] <= objetivo + 1e-6), len(ws) - 1)
        if int(us[i]) > puntos[-1][0] and ws[i] < puntos[-1][1]:
            puntos.append((int(us[i]), ws[i]))
    return puntos


def enviar_tabla(b, cal):
    for u, w in tabla(cal):
        b.enviar(f"w{u},{w:.1f}", pausa=0.05)


def u_para(cal, wfin):
    # accion fija de lazo abierto: el primer u del mapa cuya velocidad queda en o por debajo de wfin
    for u, w in tabla(cal, n=40):
        if w <= wfin:
            return u
    return cal["u_mitad"]


def calibrar(b, pwm, espera=6):
    b.enviar(f"m{pwm}")
    time.sleep(espera)
    b.ser.reset_input_buffer()
    b.enviar("c")
    fin, lineas = b.esperar("CAL_")
    while fin.startswith("CAL_W0") or fin.startswith("CAL_INICIO"):
        fin, mas = b.esperar("CAL_")
        lineas += mas
    if fin.startswith("CAL_ERROR"):
        raise RuntimeError(f"el disco no gira (w0={fin.split(',')[1]} rpm): revisar la fuente de 12 V y el interruptor")
    mapa = [tuple(map(float, l.split(",")[1:])) for l in lineas if l.startswith("MAP,")]
    _, u0, w0, um, wm = fin.split(",")
    if int(u0) == 0:
        raise RuntimeError("el freno nunca toco el disco: revisar la alimentacion del servo y su posicion")
    cal = {"pwm": pwm, "u_contacto": int(u0), "w0": float(w0), "u_mitad": int(um), "w_mitad": float(wm), "mapa": mapa}
    DATOS.mkdir(exist_ok=True)
    ruta_cal(pwm).write_text(json.dumps(cal, indent=2))
    enviar_tabla(b, cal)
    return cal


def cargar(b, pwm, espera=6):
    # usa la calibracion guardada; el motor queda encendido
    cal = json.loads(ruta_cal(pwm).read_text())
    b.enviar(f"m{pwm}")
    b.enviar(f"q{cal['u_contacto']},{cal['w0']},{cal['u_mitad']},{cal['w_mitad']}")
    enviar_tabla(b, cal)
    time.sleep(espera)
    return cal


if __name__ == "__main__":
    # uso: python calibrar.py COM9 [pwm]
    puerto = sys.argv[1]
    pwm = int(sys.argv[2]) if len(sys.argv) > 2 else 150
    b = Banco(puerto)
    cal = calibrar(b, pwm)
    b.cerrar()
    print(f"contacto u={cal['u_contacto']}  w0={cal['w0']:.1f} rpm  mitad u={cal['u_mitad']} "
          f"({cal['w_mitad']:.1f} rpm)  {len(cal['mapa'])} puntos -> {ruta_cal(pwm).name}")
