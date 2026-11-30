# Proyecto Grupal 2 ASM: banco de frenado con PID digital

## Estructura
- `firmware/banco/banco.ino`: firmware del Arduino UNO.
- `host/`: scripts de Python para calibrar y capturar datos (requiere `pip install pyserial`).
- `matlab/`: identificación del modelo.
- `datos/`: CSV y calibraciones.
- `docs/paper/paper.tex`: paper en formato IEEE (compilar en Overleaf con `IEEEtran`).
- `docs/figuras/`: figuras del paper, generadas con `python host/graficas.py` (requiere `pip install matplotlib`).
- `host/analisis_z.py`: polos, ceros y márgenes del lazo cerrado en Z (requiere `numpy`).

## Conexiones
| Arduino | Conecta a |
|---|---|
| D2 | OUT del sensor KY-033 |
| D5 | ENA del L298 |
| D7 / D8 | IN1 / IN2 del L298 |
| D9 | Señal del servo |

## Comandos seriales (115200, fin de línea `\n`)
| Comando | Acción |
|---|---|
| `m<pwm>` | PWM del motor (0–220) |
| `u<us>` | Pulso del servo en µs |
| `c` | Calibra el freno (motor encendido): imprime `CAL_W0`, `MAP,u,w` y `CAL_FIN,u_contacto,w0,u_mitad,w_mitad` |
| `q<u0>,<w0>,<um>,<wm>` | Carga una calibración guardada (borra la tabla) |
| `w<u>,<rpm>` | Agrega un punto a la tabla de prealimentación (los scripts la envían solos) |
| `p<rpm>` | Maniobra con PID: 1 s suelto, rampa hasta `rpm` y sostenimiento |
| `a<us>` | Maniobra a lazo abierto con acción fija `us` |
| `r<ms>` / `h<ms>` | Duración de la rampa / del sostenimiento (3000 / 3000) |
| `kp<x>` `ki<x>` `kd<x>` | Ganancias del PID (0.04 / 0.3 / 0.001) |
| `b<rpm>` | Banda muerta del integral (5 rpm) |
| `l<ms>` | Adelanto de la prealimentación (200 ms) |
| `d<us>` | Amplitud del dither del servo (3 µs; 0 = apagado) |
| `g<0/1>` | Prealimentación desactivada / activada |
| `z<0/1>` | Integral por Euler / Tustin |
| `e<us>` | Escalón del servo: 1 s antes, 6 s después; imprime CSV entre `INICIO` y `FIN` |
| `t<ms>` | Periodo de muestreo (por defecto 20 ms) |
| `f<alfa%>` | Coeficiente del filtro IIR de velocidad (por defecto 30) |
| `x` | Detiene motor y libera el freno |

## Uso
```
python host/calibrar.py COM9 150
python host/capturar.py COM9 --pwm 150 --du 20 --rep 3
python host/experimento.py COM9 --pwm 150 --modo pid --wfin 160 --rep 3
python host/experimento.py COM9 --pwm 150 --modo abierto --wfin 160 --rep 3
```
```
python host/finales.py COM9            # 2 velocidades x (lazo abierto, PID) x 3 repeticiones
python host/ajuste.py COM9             # barrido de ganancias
```
`experimento.py` guarda cada corrida en `datos/experimentos/` y agrega sus métricas (IAE, RMSE, tiempo de frenado, oscilación, % de saturación) a `datos/experimentos/resumen.csv`.
