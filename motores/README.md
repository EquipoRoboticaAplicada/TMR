# ⚡ Control de Tracción, Identificación, Sintonización PID y Sensores — `motores/`

[![Volver al Repositorio](https://img.shields.io/badge/⬅%20TMR-README_Principal-152238?style=flat-square)](../README.md)
![MCU](https://img.shields.io/badge/MCU-3%C3%97_ESP32_(Arduino_3.x)-E7352C?style=flat-square&logo=espressif&logoColor=white)
![Control](https://img.shields.io/badge/Control-PID_2_Grados_(ITAE%2FIAE)_%2B_NVS-3776AB?style=flat-square)
![Serial](https://img.shields.io/badge/Serial-USB_115200_baud-FF7F00?style=flat-square)

Subsistema embebido y herramientas de laboratorio para los **6 motores DC con encoder** (dos ESP32 de tracción: `ESP_L` y `ESP_R` con 3 puentes **IBT-2** cada uno) y el **nodo de sensores y brazo** (`ESP Sensores` con IMU **LSM303DLH**, celda de carga **HX711** y 4 servomotores). Incluye además la suite en Python para identificación en lazo abierto, análisis de linealidad y sintonización PID óptima discreta.

> [!NOTE]
> **Evolución desde la rama `main`:** En `main`, los firmwares de tracción estaban en `motores_der/motores_der.ino` y `motores_izq/motores_izq.ino`, y la fusión sensorial en `Fusion_bascula_IMU_V3.ino`. En `jetson`, se creó la carpeta `motores/` consolidando `motores_der/`, `motores_izq/`, `debug/` (incl. `motor_control_3x_ramp_opcionB`), `Sensores/Fusion_bascula_IMU_V3..V5` y la referencia analítica [`../requerimientos_tecnicos_motores.m`](../requerimientos_tecnicos_motores.m); posteriormente, en `jetson_mqtt_test`, se añadieron `der/`, `izq/`, la identificación por escalón (`der_escalon/`, `izq_escalon/`), el PID dual `REF`/`PERT` con NVS (`der_sintonizacion/`, `izq_sintonizacion/`) y la suite `sintonizador/`. Las carpetas locales `motores_der/` y `motores_izq/` están vacías en `HEAD` como remanentes históricos.

---

## 🏗️ Arquitectura Embebida y Flujo de Sintonización

```mermaid
flowchart LR
    subgraph MAT["📐 Dimensionamiento"]
        M["requerimientos_tecnicos_motores.m\n23 kg · 6 ruedas 0.17 m · 45 deg · FS 2.5"]
    end

    subgraph LAB["🧪 Identificación y Sintonía (PC / Laptop)"]
        ESC["der_escalon / izq_escalon\nEscalera PWM lazo abierto (TS = 10 ms)"]
        CSV["prueba_csv/motor0..2.txt\nLogs t (s), PWM, RPM"]
        LIN["rango_lineal.py\nRecta lineal + Zona Muerta (ZM)"]
        SINT["sintonizador/sintonizador.py\nSolver ITAE/IAE + ganancias.json"]
    end

    subgraph PROD["⚡ Hardware ESP32 (115200 baud)"]
        ESPL["ESP_L (izq / izq_sintonizacion)\n3x IBT-2 + Encoders x4 (L0, L1, L2)"]
        ESPR["ESP_R (der / der_sintonizacion)\n3x IBT-2 + Encoders x4 (R0, R1, R2)"]
        ESPS["ESP Sensores (Fusion_bascula_IMU_V5)\nLSM303DLH (I2C) + HX711 + 4 Servos"]
    end

    subgraph JET["🧠 Jetson Orin Nano"]
        CON["jetson/connect.py\nS<rpm> · B0 · ESP_L/R · sensores"]
    end

    M -.->|"Parámetros físicos"| ESPL
    M -.->|"Parámetros físicos"| ESPR
    ESC --> CSV --> LIN --> SINT
    SINT <-->|"OUT CSV · PID/ZM/GUARDAR (NVS)"| ESPL
    SINT <-->|"OUT CSV · PID/ZM/GUARDAR (NVS)"| ESPR
    CON <-->|"USB Serial 115200"| ESPL
    CON <-->|"USB Serial 115200"| ESPR
    CON <-->|"USB Serial 115200"| ESPS
```

---

## 📂 Estructura de Archivos y Carpetas

| Archivo / Carpeta | Rol Técnico |
| :--- | :--- |
| **[`der/der.ino`](der/der.ino)** · **[`izq/izq.ino`](izq/izq.ino)** | Firmware base de tracción (`ESP_R` / `ESP_L`). Lazo PID paralelo por motor (`Kp=0.5, Ki=1.0, Kd=0.0`, `SAMPLE_TIME=100 ms`), decodificación en cuadratura x4 y trama `ESP_L/R,seq,rpm0,v0,rpm1,v1,rpm2,v2`. |
| **[`der_sintonizacion/der_sintonizacion.ino`](der_sintonizacion/der_sintonizacion.ino)** · **[`izq_sintonizacion/izq_sintonizacion.ino`](izq_sintonizacion/izq_sintonizacion.ino)** | Firmware avanzado compatible con `connect.py` (`OUT ESP`) y con `sintonizador.py` (`OUT CSV`). PID ideal ISA con dos juegos (`REF` / `PERT`) mezclados por rampa, compensación de zona muerta (`ZM`), watchdog (`WD`), medición por tiempo entre flancos y persistencia en NVS (`Preferences`). |
| **[`der_escalon/der_escalon.ino`](der_escalon/der_escalon.ino)** · **[`izq_escalon/izq_escalon.ino`](izq_escalon/izq_escalon.ino)** | Sketches de identificación en lazo abierto (`TS_MS = 10 ms`, secuencia por defecto `25..250..25` PWM cada `5000 ms`, `T_PREVIO_MS = 1000 ms`). Salida tabulada `t[s]\tPWM\tRPM`. |
| **[`der_escalon/rango_lineal.py`](der_escalon/rango_lineal.py)** | Script CLI sin dependencias externas que calcula la curva estática de los `.txt` en [`der_escalon/prueba_csv/`](der_escalon/prueba_csv/) (`motor0.txt`, `motor1.txt`, `motor2.txt`), encuentra el tramo más ancho de linealidad (`--tol 1%`), estima la zona muerta (`ZM`) y sugiere el escalón para Control Station. |
| **[`sintonizador/`](sintonizador/)** | Suite Tkinter + Matplotlib: [`sintonizador.py`](sintonizador/sintonizador.py) (GUI), [`sintonia.py`](sintonizador/sintonia.py) (simulador discreto de lazo + optimizador ITAE/IAE con margen de ganancia mínimo), [`enlace.py`](sintonizador/enlace.py) (detección USB, latido `0.15 s` y watchdog `500 ms`), [`experimento.py`](sintonizador/experimento.py) (perfiles `PWM` y `SP`, exportación `.csv`/`.json`/`.txt`) y [`ganancias.json`](sintonizador/ganancias.json). |
| **[`Sensores/`](Sensores/)** | Evolución del firmware de percepción/manipulación: [`Fusion_bascula_IMU_V3.ino`](Sensores/Fusion_bascula_IMU_V3.ino), [`Fusion_bascula_IMU_V3/`](Sensores/Fusion_bascula_IMU_V3/Fusion_bascula_IMU_V3.ino), [`Fusion_bascula_IMU_V4/`](Sensores/Fusion_bascula_IMU_V4/Fusion_bascula_IMU_V4.ino) y la versión activa **[`Fusion_bascula_IMU_V5/Fusion_bascula_IMU_V5.ino`](Sensores/Fusion_bascula_IMU_V5/Fusion_bascula_IMU_V5.ino)**. |
| **[`../requerimientos_tecnicos_motores.m`](../requerimientos_tecnicos_motores.m)** | Cálculo MATLAB de requerimientos de torque, potencia, corriente, relación de reducción y validación de motorreductor candidato. |

---

## 📌 Pinout Verificado y Parámetros Hardware

### 1. Tracción (`ESP_R` y `ESP_L` — 3× IBT-2 + Encoders Cuadratura ×4)
- **Parámetros comunes:** `PWM_FREQ = 20000 Hz`, `PWM_RES = 8 bits` (`0..255`), `GEAR_RATIO = 262`, `PULSES_PER_REV = 16` (`PULSES_PER_OUTPUT_REV = 4192` cuentas/rev salida), `WHEEL_DIAM_M = 0.17 m` (`WHEEL_CIRC_M ≈ 0.53407 m`).
- **`R_EN` y `L_EN`** de cada IBT-2 se configuran como salidas digitales en `HIGH` después de inicializar el PWM en `0`.

| Lado / Firmware | Motor | `IN1 (RPWM)` | `IN2 (LPWM)` | `ENC_A` | `ENC_B` | `R_EN` | `L_EN` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Derecho (`der/`, `der_escalon/`, `der_sintonizacion/`)** | `0` | `14` | `13` | `5` | `4` | `22` | `21` |
| **Derecho** | `1` | `27` | `26` | `17` | `16` | `33` | `32` |
| **Derecho** | `2` | `23` | `25` | `19` | `18` | `2` | `15` |
| **Izquierdo (`izq/`, `izq_escalon/`, `izq_sintonizacion/`)** | `0` | `13` | `14` | `4` | `5` | `21` | `22` |
| **Izquierdo** | `1` | `26` | `27` | `16` | `17` | `32` | `33` |
| **Izquierdo** | `2` | `25` | `23` | `18` | `19` | `15` | `2` |

### 2. Nodo de Sensores y Brazo (`Sensores/Fusion_bascula_IMU_V5/Fusion_bascula_IMU_V5.ino`)
- **Bus I2C (`100 kHz`):** `SDA_PIN = 21`, `SCL_PIN = 22` → Acelerómetro + Magnetómetro **LSM303DLH** (`Adafruit_LSM303_Accel_Unified` + `Adafruit_LSM303DLH_Mag_Unified`, calibración hard/soft iron: `MAG_MIN_X=-69.73, MAG_MAX_X=65.27, MAG_MIN_Y=-59.09, MAG_MAX_Y=55.82, offsetZ=-55.32`). Permite compilación sin IMU con `#define IMU_DESCONECTADO`.
- **Celda de Carga (`HX711`):** `DT = 26`, `SCK = 25`, `calibration_factor = 687`, zona muerta de ruido `< 0.5`.
- **Servomotores (`ESP32Servo`, `50 Hz`, `500..2500 µs`):** `servo1` = GPIO `33` (reposo `180°`), `servo2` = GPIO `32` (reposo `0°`), `servoGripper` = GPIO `14` (abierto `135°`, cerrado `175°`), `servoBox` = GPIO `27` (cerrado `20°`, abierto `110°`).
- **Trama Serial (`115200 baud`, cada `100 ms`):**
  `sensores,<pitch>,<heading>,<velocity>,<terrain>,<peso>` *(6 campos esperados por [`jetson/connect.py`](../jetson/connect.py); en `V4` se imprimían 7 campos incluyendo `headingRaw`)*.
  - `terrain`: `"UP"` (`pitch > 5°`), `"DOWN"` (`pitch < -5°`), `"FLAT"` (entre `-5°` y `5°`), con offset `+2.7°` aplicado a `pitch`.
- **Comandos entrantes:** `B0` (baja brazo a `20°`, cierra gripper a `175°`, sube a `180°`, abre a `135°` y ejecuta `leerPesoDirecto()`) y `BOPEN` (abre `servoBox` a `110°` por `5000 ms` y regresa a `20°`).

---

## 🎛️ Sintonización PID Dual y Modelos FOPDT (`sintonizador/`)

El firmware `der_sintonizacion` / `izq_sintonizacion` implementa un PID ideal discreto con filtro derivativo de primer orden y dos juegos de ganancias por motor:
$$u(t) = K_p \left[ e(t) + \frac{1}{T_i}\int e(\tau)\,d\tau + T_d \frac{de(t)}{dt} \right]$$
- **`REF` (ITAE):** actúa con peso `alfa = 100%` cuando `|SP - spAncla| > BANDA`.
- **`PERT` (IAE):** cuando `|e| <= BANDA`, `alfa` decrece linealmente en `TMEZ` ms hasta `0%`, dejando regulando a `PERT` de forma *bumpless*.
- **Persistencia NVS:** namespace `"pid_tuning"`, clave `"cfg"` (`CFG_VERSION = 0x50494403`). Los comandos seriales principales incluyen `S<rpm>`, `SP m <rpm>`, `PID J m Kp Ti Td [N]`, `MAN m <pwm>`, `AUTO m`, `ZM m <pwm>`, `UMAX`, `BANDA`, `TMEZ`, `TS`, `DMODE E|PV`, `WD`, `OUT ESP|PLOT|CSV|OFF`, `EST`, `CFG`, `STOP`/`X`, `GUARDAR`, `CARGAR`, `FABRICA`.

### Valores Verificados en [`sintonizador/ganancias.json`](sintonizador/ganancias.json)
Configuración global: `UMAX = 255.0`, `TS = 50 ms`, `BANDA = 0.2 rpm`, `TMEZ = 500 ms`, `DMODE = "E"`.

| Motor | Modelo `G(s) = K·e^(-θs)/(τs + 1)` | `ZM` | `REF` (`Kp / Ti / Td / N`) | `PERT` (`Kp / Ti / Td / N`) |
| :---: | :--- | :---: | :--- | :--- |
| **`L0`** | `K=0.1466`, `τ=0.0343 s`, `θ=0.0801 s` | `0.0` | `1.747 / 0.0519 / 0.0 / 10.0` | `2.316 / 0.0641 / 0.0 / 10.0` |
| **`L1`** | `K=0.1480`, `τ=0.0313 s`, `θ=0.0866 s` | `0.0` | `1.760 / 0.0541 / 0.0 / 10.0` | `2.215 / 0.0634 / 0.0 / 10.0` |
| **`L2`** | `K=0.1464`, `τ=0.0272 s`, `θ=0.0721 s` | `0.0` | `1.547 / 0.0434 / 0.0 / 10.0` | `2.259 / 0.0548 / 0.0 / 10.0` |
| **`R0`** | `K=0.1421`, `τ=0.0184 s`, `θ=0.0007 s` | `0.0` | `1.732 / 0.0177 / 0.0 / 10.0` | `7.026 / 0.0564 / 0.0 / 10.0` |
| **`R1`** | `K=0.1469`, `τ=0.0247 s`, `θ=0.0000 s` | `0.0` | `1.938 / 0.0207 / 0.0 / 10.0` | `4.148 / 0.0346 / 0.0 / 10.0` |
| **`R2`** | `K=0.1547`, `τ=0.0209 s`, `θ=0.0000 s` | `0.0` | `1.761 / 0.0198 / 0.0 / 10.0` | `3.037 / 0.0269 / 0.0 / 10.0` |

---

## ▶️ Dependencias y Comandos de Ejecución

### Dependencias
- **Arduino IDE / PlatformIO (ESP32 core 3.x):** librerías `Preferences` (integrada en ESP32), `Wire`, `Adafruit_Sensor`, `Adafruit_LSM303DLH_Mag`, `Adafruit_LSM303_Accel`, `HX711`, `ESP32Servo`.
- **Python 3.10+ (herramientas PC):** `pyserial`, `numpy`, `matplotlib`, `tkinter` (incluido en Python estándar). `rango_lineal.py` solo usa biblioteca estándar.

### Comandos Exactos
```bash
# 1. Analizar linealidad y estimar zona muerta desde logs de der_escalon/prueba_csv/
cd motores/der_escalon
python rango_lineal.py
python rango_lineal.py prueba_csv/motor0.txt --tol 2

# 2. Abrir suite gráfica de sintonización PID (requiere der_sintonizacion / izq_sintonizacion en los ESP32)
cd ../sintonizador
python sintonizador.py
python sintonizador.py --puertos COM5 COM7 --ganancias ganancias.json
```

---

## 🔗 Navegación Relacionada
- **Cómputo a Bordo Jetson (`connect.py`):** [`../jetson/README.md`](../jetson/README.md)
- **Estación Web NASA OpenMCT:** [`../HMI/README.md`](../HMI/README.md)
- **Mapeo 2D de Odometría Directa (`odo_no_rasp.py`):** [`../Mapa%202D/README.md`](../Mapa%202D/README.md)
