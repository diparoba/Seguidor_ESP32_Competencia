// Sketch dual-core - Opción A
// Core1: control tiempo real (sensores + PD + motores)
// Core0: Bluetooth, comandos, Preferences, botón

#include <Arduino.h>
#include <BluetoothSerial.h>
#include <Preferences.h>

// =======================
// Config / Pines
// =======================
Preferences prefs;
BluetoothSerial SerialBT;

// Sensores ADC
const int sensorespin[8] = {34, 35, 32, 33, 25, 26, 27, 14};

// Motores
const int MB1 = 18;
const int MB2 = 19;
const int pwmB = 21; // motor izquierdo

const int MA1 = 17;
const int MA2 = 5;
const int pwmA = 16; // motor derecho

// Botón arranque (INPUT_PULLUP)
const int botonPin = 23;

// =======================
// Parámetros (compartidos)
// =======================
volatile float kp = 0.85f;
volatile float kd = 1.2f;
volatile int maxPWM = 2000;

// Flags / comunicación simple
volatile bool carroCorriendo = false;        // control start/stop
volatile bool requestCalibrate = false;      // pedido de calibración (BT)
volatile bool calibrationAvailable = false;  // indica que calibración terminó (Core1 -> Core0)
volatile bool requestDeleteCal = false;      // pedido borrar calibración de memoria
volatile bool requestSaveConfig = false;     // pedido para guardar kp/kd/pwm en prefs
volatile bool requestSaveCalToFlash = false; // pedir guardar calibration arrays en prefs

// =======================
// Variables internas (protegidas por mutex)
// =======================
int minsArr[8];
int maxsArr[8];
int ponderados[8];
int digitalVal[8];
int sensoresRaw[8];
int EMAvals[8];

int aux = 0;
int error_anterior = 0;

// Mutex para proteger arrays y variables compartidas entre tareas
SemaphoreHandle_t xMutex = NULL;

// Parámetros de filtrado/histéresis
const int SAMPLES_ADC = 3;
const int HYSTERESIS = 40;
const float EMA_ALPHA = 0.4f;

// Telemetría
unsigned long lastSend = 0;
int intervaloBT = 50;

// =======================
// Utilidades ADC y filtros
// =======================
int readAnalogAvg(int pin)
{
  long acc = 0;
  for (int i = 0; i < SAMPLES_ADC; i++)
  {
    acc += analogRead(pin);
    delayMicroseconds(30);
  }
  return (int)(acc / SAMPLES_ADC);
}

void initCalibrationArraysLocked()
{
  // debe llamarse con mutex tomado
  for (int i = 0; i < 8; i++)
  {
    minsArr[i] = 4095;
    maxsArr[i] = 0;
    ponderados[i] = 2048;
    digitalVal[i] = 0;
    EMAvals[i] = 0;
  }
}

// =======================
// PERSISTENCIA (solo usada en TaskBT / Core0)
// =======================
bool existeCalibracionEnMemoria()
{
  prefs.begin("calib", true);
  bool ok = prefs.getBool("cal_ok", false);
  prefs.end();
  return ok;
}

void guardarCalibracionEnMemoria()
{
  // toma mutex antes de llamar si necesitas leer arrays coherentes
  prefs.begin("calib", false);
  prefs.putBytes("mins", minsArr, sizeof(minsArr));
  prefs.putBytes("maxs", maxsArr, sizeof(maxsArr));
  prefs.putBool("cal_ok", true);
  prefs.end();
}

void borrarCalibracionEnMemoria()
{
  prefs.begin("calib", false);
  prefs.remove("mins");
  prefs.remove("maxs");
  prefs.putBool("cal_ok", false);
  prefs.end();
}

void cargarCalibracionDesdeMemoriaLocked()
{
  // Debe llamarse con mutex
  prefs.begin("calib", true);
  bool ok = prefs.getBool("cal_ok", false);
  if (ok)
  {
    prefs.getBytes("mins", minsArr, sizeof(minsArr));
    prefs.getBytes("maxs", maxsArr, sizeof(maxsArr));
    for (int i = 0; i < 8; i++)
    {
      // sanity checks
      if (minsArr[i] < 0)
        minsArr[i] = 0;
      if (maxsArr[i] > 4095)
        maxsArr[i] = 4095;
      ponderados[i] = (minsArr[i] + maxsArr[i]) / 2;
    }
  }
  prefs.end();
}

void guardarValoresConfigEnMemoria()
{
  prefs.begin("config", false);
  prefs.putFloat("kp", kp);
  prefs.putFloat("kd", kd);
  prefs.putInt("pwm", maxPWM);
  prefs.end();
}

void cargarValoresConfigDesdeMemoria()
{
  prefs.begin("config", true);
  kp = prefs.getFloat("kp", kp);
  kd = prefs.getFloat("kd", kd);
  maxPWM = prefs.getInt("pwm", maxPWM);
  prefs.end();
}

// =======================
// Motores
// =======================
void velIzq(int value)
{
  if (value >= 0)
  {
    digitalWrite(MA1, HIGH);
    digitalWrite(MA2, LOW);
  }
  else
  {
    digitalWrite(MA1, LOW);
    digitalWrite(MA2, HIGH);
    value = -value;
  }
  if (value > maxPWM)
    value = maxPWM;
  ledcWrite(0, value);
}

void velDer(int value)
{
  if (value >= 0)
  {
    digitalWrite(MB1, HIGH);
    digitalWrite(MB2, LOW);
  }
  else
  {
    digitalWrite(MB1, LOW);
    digitalWrite(MB2, HIGH);
    value = -value;
  }
  if (value > maxPWM)
    value = maxPWM;
  ledcWrite(1, value);
}

void velMotor(int izq, int der)
{
  velIzq(izq);
  velDer(der);
}

// =======================
// Funciones de sensor y control (ejecutadas en Core1 TaskControl)
// =======================
void calibracionPasoLocked()
{
  // Mutex debe estar tomado antes de llamar
  for (int i = 0; i < 8; i++)
  {
    int v = readAnalogAvg(sensorespin[i]);
    if (v < minsArr[i])
      minsArr[i] = v;
    if (v > maxsArr[i])
      maxsArr[i] = v;
  }
  for (int i = 0; i < 8; i++)
  {
    ponderados[i] = (minsArr[i] + maxsArr[i]) / 2;
  }
}

void calibrarSensoresLocked()
{
  // Llamada con mutex tomado o tomarlo aquí
  // Hago iteraciones rápidas; se recomienda hacer esto con el robot moviéndose
  for (int i = 0; i < 8; i++)
  {
    minsArr[i] = 4095;
    maxsArr[i] = 0;
  }
  const int iter = 120;
  for (int t = 0; t < iter; t++)
  {
    calibracionPasoLocked();
    delay(25);
  }
  // sanity
  for (int i = 0; i < 8; i++)
  {
    if (minsArr[i] >= maxsArr[i])
    {
      int mid = (minsArr[i] + maxsArr[i]) / 2;
      minsArr[i] = max(0, mid - 100);
      maxsArr[i] = min(4095, mid + 100);
      ponderados[i] = (minsArr[i] + maxsArr[i]) / 2;
    }
  }
}

// histéresis y EMA (se llama en loop de control)
void leerSensoresConHisteresisLocked()
{
  for (int i = 0; i < 8; i++)
  {
    int raw = readAnalogAvg(sensorespin[i]);
    sensoresRaw[i] = raw;
    // EMA (almacenar en entero)
    if (EMAvals[i] == 0)
      EMAvals[i] = raw;
    else
      EMAvals[i] = (int)(EMA_ALPHA * raw + (1.0f - EMA_ALPHA) * EMAvals[i]);

    int lectura = EMAvals[i];
    int umbralAlto = ponderados[i] + HYSTERESIS;
    int umbralBajo = ponderados[i] - HYSTERESIS;

    if (digitalVal[i] == 0)
    {
      if (lectura >= umbralAlto)
        digitalVal[i] = 1;
    }
    else
    {
      if (lectura <= umbralBajo)
        digitalVal[i] = 0;
    }
  }

  // actualizar aux (último lado)
  if (digitalVal[0] == 1)
    aux = 1;
  else if (digitalVal[7] == 1)
    aux = 0;
}

int ubicacionLocked()
{
  long suma = 0, ponderado = 0;
  for (int i = 0; i < 8; i++)
  {
    suma += digitalVal[i];
    ponderado += (digitalVal[i] * 1000 * i);
  }
  if (suma == 0)
  {
    // devolvemos extremo según aux
    return aux == 0 ? 7000 : 0;
  }
  return (int)(ponderado / suma);
}

// =======================
// Task: Control (Core 1) - sensores + PD + motores
// =======================
void TaskControl(void *pvParameters)
{
  (void)pvParameters;
  // Afinar prioridad y volver al núcleo 1
  // Inicializar arrays protegidos por mutex
  if (xSemaphoreTake(xMutex, portMAX_DELAY) == pdTRUE)
  {
    initCalibrationArraysLocked();
    // intentar cargar calibración si existe (TaskBT puede poblarla antes)
    xSemaphoreGive(xMutex);
  }

  for (;;)
  {
    // Si se solicitó calibración, ejecutarla aquí (Core1 tiene acceso real a ADC)
    if (requestCalibrate)
    {
      // bloquear arrays mientras calibramos
      if (xSemaphoreTake(xMutex, portMAX_DELAY) == pdTRUE)
      {
        calibrarSensoresLocked();
        xSemaphoreGive(xMutex);
      }
      // Notificar que calibración está lista para guardarse en flash por TaskBT
      calibrationAvailable = true;
      requestCalibrate = false; // reset request
    }

    if (carroCorriendo)
    {
      // leer sensores y calcular PD (usar mutex para leer ponderados y actualizar digitalVal)
      if (xSemaphoreTake(xMutex, (TickType_t)10) == pdTRUE)
      {
        leerSensoresConHisteresisLocked();
        int pos = ubicacionLocked();
        xSemaphoreGive(xMutex);

        int err = pos - 3500; // posición 0..7000 centrada en 3500
        // PD en float; leer kp/kd atómicas (volatile)
        float kp_loc = kp;
        float kd_loc = kd;
        float Pterm = kp_loc * (float)err;
        float Dterm = kd_loc * (float)(err - error_anterior);
        float PDf = Pterm + Dterm;
        error_anterior = err;

        // limitar PDf a ±maxPWM
        int maxP = maxPWM; // lectura atómica
        if (PDf > maxP)
          PDf = maxP;
        if (PDf < -maxP)
          PDf = -maxP;
        int PD = (int)PDf;

        // aplicar mezcla PWM
        if (PD < 0)
          velMotor(maxP, maxP + PD);
        else
          velMotor(maxP - PD, maxP);

        // telemetría simple: enviar via SerialBT si disponible (TaskBT se encarga de enviar, pero SerialBT es thread-safe)
        if (millis() - lastSend >= (unsigned long)intervaloBT)
        {
          lastSend = millis();
          // Formato: *P<error>,<PD>
          if (SerialBT.hasClient())
          {
            SerialBT.print("*P");
            SerialBT.print(err);
            SerialBT.print(",");
            SerialBT.println(PD);
          }
        }
      }
      else
      {
        // no se pudo tomar mutex (infrecuente), esperamos breve
        delayMicroseconds(50);
      }
    }
    else
    {
      // si no corre, detener motores
      velMotor(0, 0);
      delay(2);
    }

    // pequeña pausa para alta frecuencia (ajusta si necesitas ciclo más rápido)
    delay(1);
  }
}

// =======================
// Task: Bluetooth + comandos + prefs + botón (Core 0)
// =======================
void TaskBT(void *pvParameters)
{
  (void)pvParameters;

  // Inicializaciones propias del Core0
  SerialBT.begin("SeguidorKDE");

  // cargar valores config
  cargarValoresConfigDesdeMemoria();

  // Cargar calibración si existe (proteger con mutex)
  if (xSemaphoreTake(xMutex, portMAX_DELAY) == pdTRUE)
  {
    if (existeCalibracionEnMemoria())
    {
      cargarCalibracionDesdeMemoriaLocked();
    }
    else
    {
      initCalibrationArraysLocked();
    }
    xSemaphoreGive(xMutex);
  }

  // setup pines y PWM
  pinMode(MA1, OUTPUT);
  pinMode(MA2, OUTPUT);
  pinMode(MB1, OUTPUT);
  pinMode(MB2, OUTPUT);

  ledcSetup(0, 1000, 12);
  ledcAttachPin(pwmA, 0);

  ledcSetup(1, 1000, 12);
  ledcAttachPin(pwmB, 1);

  // boton con pullup
  pinMode(botonPin, INPUT_PULLUP);
  int lastBtnState = HIGH;
  unsigned long lastDebounce = 0;
  const unsigned long debounceDelay = 50;

  // Mensaje inicial
  SerialBT.println("Bluetooth listo. C=Calibrar, I=Iniciar, S=Detener, X=Borrar Cal, P/p D/d V/v G=Guardar config");

  for (;;)
  {
    // --- manejo botón (polling con debounce) ---
    int reading = digitalRead(botonPin);
    if (reading != lastBtnState)
    {
      lastDebounce = millis();
    }
    if ((millis() - lastDebounce) > debounceDelay)
    {
      // estado estable
      static int stableState = HIGH;
      if (reading != stableState)
      {
        stableState = reading;
        if (stableState == LOW)
        {
          // flanco de pulsación
          carroCorriendo = !carroCorriendo;
          if (carroCorriendo)
            SerialBT.println("Seguidor iniciado (boton).");
          else
          {
            SerialBT.println("Seguidor detenido (boton).");
            // detener motores de inmediato
            if (xSemaphoreTake(xMutex, (TickType_t)10) == pdTRUE)
            {
              velMotor(0, 0);
              xSemaphoreGive(xMutex);
            }
            else
            {
              velMotor(0, 0);
            }
          }
        }
      }
    }
    lastBtnState = reading;

    // --- leer BT (comandos) ---
    if (SerialBT.available())
    {
      char cmd = SerialBT.read();
      switch (cmd)
      {
      case 'C': // solicitar calibración (Core1 la realizará)
        if (!carroCorriendo)
        {
          requestCalibrate = true;
          SerialBT.println("Solicitada calibracion. Movimente el robot por la pista mientras espera...");
        }
        else
        {
          SerialBT.println("Detenga el robot (S) antes de calibrar.");
        }
        break;

      case 'I':
        // Solo iniciar si hay calibración válida
        if (existeCalibracionEnMemoria())
        {
          carroCorriendo = true;
          SerialBT.println("Seguidor iniciado (BT).");
        }
        else
        {
          SerialBT.println("No hay calibracion en memoria. Use C para calibrar primero.");
        }
        break;

      case 'S':
        carroCorriendo = false;
        // Detener motores
        if (xSemaphoreTake(xMutex, (TickType_t)10) == pdTRUE)
        {
          velMotor(0, 0);
          xSemaphoreGive(xMutex);
        }
        else
          velMotor(0, 0);
        SerialBT.println("Seguidor detenido (BT).");
        break;

      case 'X': // borrar calibración persistente
        borrarCalibracionEnMemoria();
        // reiniciar arrays en memoria compartida
        if (xSemaphoreTake(xMutex, portMAX_DELAY) == pdTRUE)
        {
          initCalibrationArraysLocked();
          xSemaphoreGive(xMutex);
        }
        SerialBT.println("Calibracion borrada de memoria. Ejecute 'C' para recalibrar.");
        break;

      // Ajuste KP
      case 'P':
        kp += 0.1f;
        requestSaveConfig = true;
        SerialBT.print("*K");
        SerialBT.print(kp);
        SerialBT.println("*");
        break;
      case 'p':
        kp -= 0.1f;
        if (kp < 0)
          kp = 0;
        requestSaveConfig = true;
        SerialBT.print("*K");
        SerialBT.print(kp);
        SerialBT.println("*");
        break;
      case 'U':
        kp += 0.01f;
        requestSaveConfig = true;
        SerialBT.print("*K");
        SerialBT.print(kp);
        SerialBT.println("*");
        break;
      case 'u':
        kp -= 0.01f;
        if (kp < 0)
          kp = 0;
        requestSaveConfig = true;
        SerialBT.print("*K");
        SerialBT.print(kp);
        SerialBT.println("*");
        break;

      // Ajuste KD
      case 'D':
        kd += 0.1f;
        requestSaveConfig = true;
        SerialBT.print("*D");
        SerialBT.print(kd);
        SerialBT.println("*");
        break;
      case 'd':
        kd -= 0.1f;
        if (kd < 0)
          kd = 0;
        requestSaveConfig = true;
        SerialBT.print("*D");
        SerialBT.print(kd);
        SerialBT.println("*");
        break;
      case 'R':
        kd += 0.01f;
        requestSaveConfig = true;
        SerialBT.print("*D");
        SerialBT.print(kd);
        SerialBT.println("*");
        break;
      case 'r':
        kd -= 0.01f;
        if (kd < 0)
          kd = 0;
        requestSaveConfig = true;
        SerialBT.print("*D");
        SerialBT.print(kd);
        SerialBT.println("*");
        break;

      // Ajuste PWM
      case 'V':
        maxPWM += 50;
        if (maxPWM > 4095)
          maxPWM = 4095;
        requestSaveConfig = true;
        SerialBT.print("*V");
        SerialBT.print(maxPWM);
        SerialBT.println("*");
        break;
      case 'v':
        maxPWM -= 50;
        if (maxPWM < 0)
          maxPWM = 0;
        requestSaveConfig = true;
        SerialBT.print("*V");
        SerialBT.print(maxPWM);
        SerialBT.println("*");
        break;
      // Mostrar todos los valores KP/KD/PWM y estado de calibración
      case 'M': // mostrar config
        SerialBT.print("*K");
        SerialBT.println(kp);
        SerialBT.print("*D");
        SerialBT.println(kd);
        SerialBT.print("*V");
        SerialBT.println(maxPWM);
        if (existeCalibracionEnMemoria())
          SerialBT.println("*Calib: OK");
        else
          SerialBT.println("*Calib: NO");
        break;

      case 'G': // guardar config manual
        requestSaveConfig = true;
        SerialBT.println("Guardando configuracion...");
        break;
      default:
        // ignorar otros caracteres
        break;
      }
    }

    // --- Acciones solicitadas desde Core1 o por BT ---
    if (calibrationAvailable)
    {
      // Core1 ya actualizó minsArr/maxsArr/ponderados; guardarlas en flash
      if (xSemaphoreTake(xMutex, portMAX_DELAY) == pdTRUE)
      {
        guardarCalibracionEnMemoria();
        xSemaphoreGive(xMutex);
      }
      calibrationAvailable = false;
      SerialBT.println("Calibracion lista y guardada en memoria.");
    }

    if (requestSaveConfig)
    {
      guardarValoresConfigEnMemoria();
      requestSaveConfig = false;
      SerialBT.println("KP/KD/PWM guardados.");
    }

    if (requestDeleteCal)
    {
      borrarCalibracionEnMemoria();
      requestDeleteCal = false;
      SerialBT.println("Calibracion borrada (requestDeleteCal).");
    }

    // Pequeña espera en TaskBT
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// =======================
// Setup principal: crear mutex y tareas, asignar núcleos
// =======================
void setup()
{
  Serial.begin(115200);
  // crear mutex
  xMutex = xSemaphoreCreateMutex();

  // inicializar pines motores y PWM aquí para evitar race
  pinMode(MA1, OUTPUT);
  pinMode(MA2, OUTPUT);
  pinMode(MB1, OUTPUT);
  pinMode(MB2, OUTPUT);
  ledcSetup(0, 1000, 12);
  ledcAttachPin(pwmA, 0);
  ledcSetup(1, 1000, 12);
  ledcAttachPin(pwmB, 1);

  // iniciar Bluetooth en Core0 Task (lo hacemos en TaskBT)
  // crear tarea de control (Core1)
  xTaskCreatePinnedToCore(
      TaskControl,   // función de la tarea
      "TaskControl", // nombre
      4096,          // stack (bytes)
      NULL,          // parámetros
      2,             // prioridad
      NULL,          // handle
      1              // core 1
  );

  // crear tarea BT (Core0)
  xTaskCreatePinnedToCore(
      TaskBT,
      "TaskBT",
      4096,
      NULL,
      1,
      NULL,
      0);

  // Note: no usamos loop() para lógica; tareas FreeRTOS se encargan
}

// loop vacío porque usamos FreeRTOS tasks
void loop()
{
  delay(1000);
}
