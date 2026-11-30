# Analisis en Z del lazo cerrado: planta FOPDT con ZOH, PID discreto del firmware, polos, ceros y margenes
import cmath
import math
import numpy as np

TS = 0.02
TAU, L = 0.047, 0.14
KP, KI, KD = 0.04, 0.3, 0.001


def analizar(k):
    a = math.exp(-TS / TAU)
    d = round(L / TS)
    # planta P(z) = k(1-a) z^-1 / (1 - a z^-1) * z^-d, con signo positivo (e = w - ref)
    num_p = np.array([k * (1 - a)])
    den_p = np.polymul([1, -a], [1] + [0] * d)
    # PID del firmware: integral rectangular K_i T z/(z-1) y derivada hacia atras K_d (z-1)/(T z)
    num_c = np.polyadd(np.polyadd(KP * np.polymul([1, -1], [1, 0]), KI * TS * np.array([1, 0, 0])),
                       (KD / TS) * np.polymul([1, -1], [1, -1]))
    den_c = np.polymul([1, -1], [1, 0])
    num_l = np.polymul(num_c, num_p)
    den_l = np.polymul(den_c, den_p)
    den_t = np.polyadd(den_l, np.pad(num_l, (len(den_l) - len(num_l), 0)))
    polos = np.roots(den_t)
    ceros_c = np.roots(num_c)

    # margenes a partir de la respuesta en frecuencia del lazo abierto
    w = np.logspace(-1, math.log10(math.pi / TS), 4000)
    z = np.exp(1j * w * TS)
    lz = np.polyval(num_l, z) / np.polyval(den_l, z)
    mag, fase = np.abs(lz), np.unwrap(np.angle(lz))
    i_c = np.argmin(np.abs(mag - 1))
    mf = math.degrees(fase[i_c]) + 180
    i_g = np.argmin(np.abs(fase + math.pi))
    mg = -20 * math.log10(mag[i_g])
    return a, d, polos, ceros_c, mf, w[i_c], mg, w[i_g]


for k in (2.8, 3.6):
    a, d, polos, ceros, mf, wc, mg, wg = analizar(k)
    print(f"K = {k} rpm/us   polo de la planta z = {a:.3f}   retardo = {d} muestras")
    print(f"  ceros del PID: {np.round(ceros, 3)}   polos del PID: 1, 0")
    print(f"  |polo| maximo del lazo cerrado = {max(abs(polos)):.3f}")
    dom = sorted(polos, key=lambda p: -abs(p))[:2]
    print(f"  polos dominantes = {np.round(dom, 3)}")
    print(f"  margen de fase = {mf:.1f} grados a {wc:.2f} rad/s   margen de ganancia = {mg:.1f} dB a {wg:.1f} rad/s")
