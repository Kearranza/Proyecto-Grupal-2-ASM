// Banco de frenado: medicion, calibracion del freno, pruebas a lazo abierto y PID digital por serial
#include <Servo.h>

const byte PIN_SENSOR = 2, PIN_ENA = 5, PIN_IN1 = 7, PIN_IN2 = 8, PIN_SERVO = 9;
const int VENTANAS = 24;
const unsigned long DEB_US = 1500;
const int PWM_MAX = 220;
const int U_LIBRE = 544, U_MAX = 1200;
const int U_CAL_INICIO = 560, U_CAL_PASO = 1;

Servo freno;

volatile byte estado = LOW;
volatile unsigned long tCambio = 0, tUltimo = 0, sumaDt = 0;
volatile unsigned int nDt = 0;
float rpm = 0, rpmF = 0, rpmFPrev = 0, alfa = 0.3;

unsigned long tsMs = 20, tSig = 0, tick = 0;
int pwm = 0, uServo = U_LIBRE;

enum Modo
{
  REPOSO,
  CALIBRAR,
  ESCALON,
  MANIOBRA
};
Modo modo = REPOSO;
unsigned long tickModo = 0;

// calibracion
int uContacto = 0, uMitad = 0;
float w0 = 0, wMax = 0, wMitad = 0, sumaW = 0;
int nW = 0, faseCal = 0, nBajo = 0;

// tabla de prealimentacion u -> w (u creciente, w decreciente), cargada desde el PC
const int NTAB = 16;
int tabU[NTAB];
float tabW[NTAB];
int nTab = 0;

// escalon
int uAntes = U_LIBRE, uDespues = U_LIBRE;
unsigned long ticksPre = 0, ticksPost = 0;

// maniobra de frenado: referencia en rampa desde la velocidad inicial hasta wFin
float kp = 0.04, ki = 0.3, kd = 0.001, bandaI = 5;
bool lazoCerrado = true, conFF = true, tustin = false;
unsigned long rampaMs = 3000, sostenMs = 3000, adelantoMs = 200;
float wFin = 160, wIni = 0, integral = 0, ePrev = 0, uFijo = 0, dither = 3;
float uMinCtl = 0, uMaxCtl = 0;

// antibloqueo: libera el freno si la velocidad cae bajo una fraccion de la inicial o desacelera demasiado rapido
bool absOn = false, liberando = false;
float absFrac = 0.3, absDecel = -800;
unsigned long absLibMs = 120, tickFinLib = 0;
int eventosAbs = 0;

// perturbacion: escalon en el PWM del motor durante el sostenimiento
int pertPwm = 0, pwmBase = 0;
unsigned long pertMs = 4000;

// programacion de ganancias segun la pendiente local del mapa del freno
bool sched = false;
float factor = 1;

// acepta un cambio solo si paso DEB_US desde el anterior; acumula el periodo entre ventanas
void actualizar(byte nivel, unsigned long t)
{
  if (nivel != estado && t - tCambio > DEB_US)
  {
    estado = nivel;
    tCambio = t;
    if (nivel == HIGH)
    {
      if (tUltimo != 0)
      {
        sumaDt += t - tUltimo;
        nDt++;
      }
      tUltimo = t;
    }
  }
}

void isrSensor() { actualizar(digitalRead(PIN_SENSOR), micros()); }

void resincronizar()
{
  noInterrupts();
  actualizar(digitalRead(PIN_SENSOR), micros());
  interrupts();
}

// velocidad por periodo promedio desde la ultima muestra, 0 si no pasa una ventana en 300 ms
void medir()
{
  noInterrupts();
  unsigned long s = sumaDt, tu = tUltimo;
  unsigned int n = nDt;
  sumaDt = 0;
  nDt = 0;
  bool parado = (n == 0 && micros() - tu > 300000UL);
  if (parado)
    tUltimo = 0;
  interrupts();
  if (n > 0)
    rpm = 60.0e6 * n / (VENTANAS * (float)s);
  else if (parado)
    rpm = 0;
  rpmFPrev = rpmF;
  rpmF = alfa * rpm + (1 - alfa) * rpmF;
}

void ponerMotor(int p)
{
  pwm = constrain(p, 0, PWM_MAX);
  analogWrite(PIN_ENA, pwm);
}

void ponerServo(int us)
{
  uServo = constrain(us, U_LIBRE, U_MAX);
  freno.writeMicroseconds(uServo);
}

void detener()
{
  ponerMotor(0);
  ponerServo(U_LIBRE);
  modo = REPOSO;
  Serial.println(F("# detenido"));
}

void imprimirCal()
{
  Serial.print(F("CAL_FIN,"));
  Serial.print(uContacto);
  Serial.print(',');
  Serial.print(wMax, 1);
  Serial.print(',');
  Serial.print(uMitad);
  Serial.print(',');
  Serial.println(wMitad, 1);
}

// mide w0 con el freno suelto (3 s) y luego sube u hasta que la velocidad cae 3 % (contacto) y luego al 50 %
void pasoCalibrar()
{
  unsigned long k = tick - tickModo;
  unsigned long kVentana = 300 / tsMs;
  if (faseCal == 0)
  {
    if (k >= 2000 / tsMs)
    {
      sumaW += rpm;
      nW++;
    }
    if (k >= 3000 / tsMs)
    {
      w0 = sumaW / nW;
      if (w0 < 30)
      {
        Serial.print(F("CAL_ERROR,"));
        Serial.println(w0, 1);
        ponerServo(U_LIBRE);
        modo = REPOSO;
        return;
      }
      wMax = w0;
      ponerServo(U_CAL_INICIO);
      sumaW = 0;
      nW = 0;
      faseCal = 1;
      tickModo = tick;
      Serial.print(F("CAL_W0,"));
      Serial.println(w0, 1);
    }
    return;
  }
  if (k > kVentana / 3)
  {
    sumaW += rpm;
    nW++;
  }
  if (k >= kVentana)
  {
    float w = sumaW / nW;
    Serial.print(F("MAP,"));
    Serial.print(uServo);
    Serial.print(',');
    Serial.println(w, 1);
    // la referencia es la mayor velocidad vista antes del contacto, por si el motor seguia acelerando
    // el contacto se confirma con 3 ventanas seguidas por debajo del 97 %, para no confundirlo con ruido
    if (uContacto == 0 && w > wMax)
      wMax = w;
    if (uContacto == 0)
    {
      nBajo = (w < 0.97 * wMax) ? nBajo + 1 : 0;
      if (nBajo == 3)
        uContacto = uServo - 2 * U_CAL_PASO;
    }
    if (w < 0.5 * wMax || uServo >= U_MAX)
    {
      uMitad = uServo;
      wMitad = w;
      imprimirCal();
      ponerServo(U_LIBRE);
      modo = REPOSO;
      return;
    }
    ponerServo(uServo + U_CAL_PASO);
    sumaW = 0;
    nW = 0;
    tickModo = tick;
  }
}

void pasoEscalon()
{
  unsigned long k = tick - tickModo;
  if (k == ticksPre)
    ponerServo(uDespues);
  Serial.print(k * tsMs / 1000.0, 3);
  Serial.print(',');
  Serial.print(uServo);
  Serial.print(',');
  Serial.print(rpm, 1);
  Serial.print(',');
  Serial.println(rpmF, 1);
  if (k >= ticksPre + ticksPost)
  {
    ponerServo(uAntes);
    modo = REPOSO;
    Serial.println(F("FIN"));
  }
}

// prealimentacion: interpola la tabla del mapa de calibracion; sin tabla usa la recta contacto-mitad
float uPrealim(float ref)
{
  if (nTab >= 2)
  {
    if (ref >= tabW[0])
      return tabU[0];
    for (int i = 0; i < nTab - 1; i++)
    {
      if (ref >= tabW[i + 1])
        return tabU[i] + (tabW[i] - ref) * (tabU[i + 1] - tabU[i]) / (tabW[i] - tabW[i + 1]);
    }
    return tabU[nTab - 1];
  }
  float pend = (uMitad - uContacto) / (wMax - wMitad);
  return uContacto + (wMax - ref) * pend;
}

// pendiente local del freno (rpm/us) en la tabla de prealimentacion, para la velocidad ref
float pendLocal(float ref)
{
  for (int i = 0; i < nTab - 1; i++)
  {
    if (ref >= tabW[i + 1] && ref <= tabW[i])
      return (tabW[i] - tabW[i + 1]) / (float)max(1, tabU[i + 1] - tabU[i]);
  }
  return (wMax - wMitad) / (uMitad - uContacto);
}

float referencia(float t)
{
  if (t <= 0)
    return wIni;
  float tr = rampaMs / 1000.0;
  if (t >= tr)
    return wFin;
  return wIni + (wFin - wIni) * t / tr;
}

// 1 s con el freno suelto, rampa de referencia y sostenimiento; lazo cerrado (PID) o accion fija
void pasoManiobra()
{
  unsigned long k = tick - tickModo;
  unsigned long kPre = 1000 / tsMs;
  float ts = tsMs / 1000.0;
  float t = (float)k * ts - 1.0;
  float ref = wIni, e = 0, u = U_LIBRE;

  if (k < kPre)
  {
    sumaW += rpm;
    nW++;
    ponerServo(U_LIBRE);
  }
  else
  {
    if (k == kPre)
    {
      wIni = sumaW / nW;
      integral = 0;
      ePrev = 0;
      liberando = false;
      eventosAbs = 0;
    }
    ref = referencia(t);
    e = rpm - ref;
    if (pertPwm != 0 && t * 1000 >= pertMs && pwm == pwmBase)
      ponerMotor(pwmBase + pertPwm);
    factor = 1;
    if (sched && nTab >= 2)
    {
      float kNom = (wMax - wMitad) / (uMitad - uContacto);
      factor = constrain(kNom / pendLocal(referencia(t + adelantoMs / 1000.0)), 0.4f, 2.5f);
    }
    if (lazoCerrado)
    {
      // la prealimentacion usa la referencia adelantada para compensar el retardo del servo y del contacto
      float uff = conFF ? uPrealim(referencia(t + adelantoMs / 1000.0)) : uContacto;
      float d = factor * kd * (rpmF - rpmFPrev) / ts;
      // banda muerta del integral: evita el ciclo limite que provoca la zona muerta del servo
      float eI = (fabs(e) > bandaI) ? (tustin ? (e + ePrev) / 2 : e) : 0;
      float iNueva = integral + factor * ki * ts * eI;
      u = uff + factor * kp * e + iNueva + d;
      // anti-windup: el integral solo avanza si la salida no queda saturada
      if (u > uMaxCtl)
        u = uMaxCtl;
      else if (u < uMinCtl)
        u = uMinCtl;
      else
        integral = iNueva;
    }
    else
    {
      u = uFijo;
    }
    if (absOn)
    {
      float dwdt = (rpmF - rpmFPrev) / ts;
      if (liberando && tick >= tickFinLib)
        liberando = false;
      if (!liberando && (rpm < absFrac * wIni || dwdt < absDecel))
      {
        liberando = true;
        tickFinLib = tick + absLibMs / tsMs;
        eventosAbs++;
      }
      if (liberando)
      {
        u = uContacto - 10;
        integral = 0;
      }
    }
    // dither: oscilacion pequena alrededor de u para que el servo no se quede pegado en su zona muerta
    if (dither > 0)
      u += (tick % 2) ? dither : -dither;
    ponerServo((int)(u + 0.5));
    ePrev = e;
  }

  Serial.print(t, 3);
  Serial.print(',');
  Serial.print(ref, 1);
  Serial.print(',');
  Serial.print(rpm, 1);
  Serial.print(',');
  Serial.print(rpmF, 1);
  Serial.print(',');
  Serial.print(uServo);
  Serial.print(',');
  Serial.print(e, 1);
  Serial.print(',');
  Serial.print(liberando ? 1 : 0);
  Serial.print(',');
  Serial.println(factor, 2);

  if (k >= kPre + (rampaMs + sostenMs) / tsMs)
  {
    ponerServo(U_LIBRE);
    ponerMotor(pwmBase);
    if (absOn)
    {
      Serial.print(F("# eventos ABS: "));
      Serial.println(eventosAbs);
    }
    modo = REPOSO;
    Serial.println(F("FIN"));
  }
}

void iniciarManiobra(bool cerrado, float valor)
{
  if (uContacto == 0 || uMitad <= uContacto)
  {
    Serial.println(F("# calibrar primero (c o q)"));
    return;
  }
  if (pwm == 0)
  {
    Serial.println(F("# encender el motor primero"));
    return;
  }
  lazoCerrado = cerrado;
  if (cerrado)
    wFin = valor;
  else
    uFijo = valor;
  uMinCtl = uContacto - 10;
  uMaxCtl = uMitad + (uMitad - uContacto) / 2;
  sumaW = 0;
  nW = 0;
  pwmBase = pwm;
  modo = MANIOBRA;
  tickModo = tick;
  Serial.println(F("INICIO"));
  Serial.println(F("t_s,ref,rpm,rpm_f,u_us,e,abs,fac"));
}

void ejecutar(String cmd)
{
  cmd.trim();
  cmd.toLowerCase();
  cmd.replace(" ", "");
  if (cmd.length() == 0)
    return;
  char c = cmd[0];
  String resto = cmd.substring(1);
  int v = resto.toInt();
  if (c == 'x')
  {
    detener();
    return;
  }
  if (modo != REPOSO)
  {
    Serial.println(F("# ocupado, usar x para detener"));
    return;
  }
  if (c == 'm')
    ponerMotor(v);
  else if (c == 'u')
    ponerServo(v);
  else if (c == 't')
    tsMs = constrain(v, 5, 200);
  else if (c == 'f')
    alfa = constrain(v, 1, 100) / 100.0;
  else if (c == 'r')
    rampaMs = v;
  else if (c == 'h')
    sostenMs = v;
  else if (c == 'z')
    tustin = (v == 1);
  else if (c == 'g')
    conFF = (v == 1);
  else if (c == 'b')
    bandaI = resto.toFloat();
  else if (c == 'l')
    adelantoMs = v;
  else if (c == 'd')
    dither = resto.toFloat();
  else if (c == 'n')
    absOn = (v == 1);
  else if (c == 'v')
    pertPwm = v;
  else if (c == 'y')
    pertMs = v;
  else if (c == 'j')
    sched = (v == 1);
  else if (c == 'k')
  {
    float val = cmd.substring(2).toFloat();
    if (cmd[1] == 'p')
      kp = val;
    else if (cmd[1] == 'i')
      ki = val;
    else if (cmd[1] == 'd')
      kd = val;
    Serial.print(F("# kp="));
    Serial.print(kp, 4);
    Serial.print(F(" ki="));
    Serial.print(ki, 4);
    Serial.print(F(" kd="));
    Serial.println(kd, 4);
  }
  else if (c == 'q')
  {
    // carga una calibracion guardada: q<uContacto>,<wMax>,<uMitad>,<wMitad>
    int i1 = resto.indexOf(','), i2 = resto.indexOf(',', i1 + 1), i3 = resto.indexOf(',', i2 + 1);
    uContacto = resto.substring(0, i1).toInt();
    wMax = resto.substring(i1 + 1, i2).toFloat();
    uMitad = resto.substring(i2 + 1, i3).toInt();
    wMitad = resto.substring(i3 + 1).toFloat();
    nTab = 0;
    imprimirCal();
  }
  else if (c == 'w')
  {
    // agrega un punto a la tabla de prealimentacion: w<u>,<rpm>
    int i1 = resto.indexOf(',');
    if (nTab < NTAB)
    {
      tabU[nTab] = resto.substring(0, i1).toInt();
      tabW[nTab] = resto.substring(i1 + 1).toFloat();
      nTab++;
    }
  }
  else if (c == 'c')
  {
    if (pwm == 0)
    {
      Serial.println(F("# encender el motor antes de calibrar"));
      return;
    }
    uContacto = 0;
    uMitad = 0;
    faseCal = 0;
    sumaW = 0;
    nW = 0;
    nBajo = 0;
    nTab = 0;
    ponerServo(U_LIBRE);
    modo = CALIBRAR;
    tickModo = tick;
    Serial.println(F("CAL_INICIO"));
  }
  else if (c == 'e')
  {
    uAntes = uServo;
    uDespues = v;
    ticksPre = 1000 / tsMs;
    ticksPost = 6000 / tsMs;
    modo = ESCALON;
    tickModo = tick;
    Serial.println(F("INICIO"));
    Serial.println(F("t_s,u_us,rpm,rpm_f"));
  }
  else if (c == 'p')
    iniciarManiobra(true, v);
  else if (c == 'a')
    iniciarManiobra(false, v);
}

void setup()
{
  Serial.begin(115200);
  Serial.setTimeout(100);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, LOW);
  ponerMotor(0);
  freno.attach(PIN_SERVO);
  ponerServo(U_LIBRE);
  pinMode(PIN_SENSOR, INPUT);
  estado = digitalRead(PIN_SENSOR);
  attachInterrupt(digitalPinToInterrupt(PIN_SENSOR), isrSensor, CHANGE);
  tSig = millis() + tsMs;
  Serial.println(F("# banco listo"));
}

void loop()
{
  if (Serial.available())
    ejecutar(Serial.readStringUntil('\n'));
  resincronizar();

  if ((long)(millis() - tSig) < 0)
    return;
  tSig += tsMs;
  tick++;
  medir();

  if (modo == CALIBRAR)
    pasoCalibrar();
  else if (modo == ESCALON)
    pasoEscalon();
  else if (modo == MANIOBRA)
    pasoManiobra();
  else if (tick % (500 / tsMs) == 0)
  {
    Serial.print(F("# pwm="));
    Serial.print(pwm);
    Serial.print(F(" u="));
    Serial.print(uServo);
    Serial.print(F(" rpm="));
    Serial.println(rpmF, 1);
  }
}
