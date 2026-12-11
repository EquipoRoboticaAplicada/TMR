# 📄 Resumen Ejecutivo de Portafolio y Currículum — Proyecto TMR (Rover Lunar 6WD)

[![Volver al README Principal](https://img.shields.io/badge/⬅%20TMR-README_Principal-152238?style=flat-square)](README.md)

Documento de síntesis técnica para portafolio de ingeniería y CV basado exclusivamente en la implementación verificada en la rama activa **`jetson_mqtt_test`** y en el historial completo del repositorio **TMR**.

---

## 🎯 Perfil Técnico del Proyecto

- **Objetivo:** Diseño, control embebido, percepción y teleoperación de un rover lunar móvil **6WD tipo rocker-bogie** con arquitectura distribuida en 3 niveles (*Estación Base Web* ⇄ *NVIDIA Jetson Orin Nano* ⇄ *3× ESP32*).
- **Evolución Arquitectónica (`main` → `jetson` → `jetson_mqtt_test`):** Migración progresiva desde una plataforma **Raspberry Pi 5** con HTTP/Flask (`main`), pasando por la transición de cómputo a bordo hacia **NVIDIA Jetson Orin Nano** y unificación de firmwares (`jetson`), hasta una arquitectura desacoplada basada en **MQTT** con estación de control **NASA OpenMCT** y sintonización PID óptima (`jetson_mqtt_test`).

---

## 🛠️ Stack Tecnológico Real

| Categoría | Tecnologías y Herramientas Verificadas en el Repositorio |
| :--- | :--- |
| **Cómputo y Microcontroladores** | NVIDIA Jetson Orin Nano, 3× ESP32 (Arduino core 3.x), Raspberry Pi 5 *(etapa `main`)* |
| **Control y Actuación** | 6× Motorreductores DC (`reducción 262:1`, encoders en cuadratura `16 PPR` → `4,192 cuentas/rev`), 6× Puentes H **IBT-2** (`PWM 20 kHz / 8 bits`), 4× Servomotores (`50 Hz`, `500–2500 µs`) |
| **Sensores y Visión** | Cámara estereoscópica **Stereolabs ZED** (`pyzed.sl`, VGA `15 FPS`, mapa de profundidad `0.2–20.0 m`), IMU **LSM303DLH** (I2C `100 kHz`), Celda de carga **HX711** |
| **Lenguajes y Frameworks** | Python 3.10+ (`pyserial`, `paho-mqtt`, `opencv-python`, `numpy`, `pygame`, `matplotlib`, `tkinter`, `PyQt5`), C/C++ (Arduino/ESP32 + `Preferences` NVS), JavaScript/Node.js (`Express 5`, `ws`, `aedes`, `mqtt`), HTML5/Canvas, MATLAB |
| **Comunicaciones y HMI** | **MQTT** (`:1883`, QoS 0/1, Last Will), **NASA OpenMCT `4.3.0-rc1`**, WebSockets (`:8080`), UART/USB Serial (`115200 baud`) |
| **Teoría de Control y Modelado** | Identificación en lazo abierto **FOPDT**, optimización **PID ISA 2 grados (ITAE / IAE)**, compensación de zona muerta, odometría diferencial con filtro complementario, análisis dinámico rocker-bogie en MATLAB |

---

## 🧩 Retos de Ingeniería Resueltos (Cuantificados)

1. **Control Independiente de Tracción 6×6 en Tiempo Real (`motores/`):**
   - Implementación en dos ESP32 (`ESP_L` y `ESP_R`) de decodificación en cuadratura `4×` mediante interrupciones (`IRAM_ATTR`) a `4,192` cuentas/rev de salida y accionamiento de 6 puentes IBT-2 a `20 kHz` (`115200 baud`): firmware base `der`/`izq` con PID paralelo a `100 ms` (`10 Hz`) y firmware sintonizable `*_sintonizacion` operando con lazo a `TS = 50 ms` (`20 Hz` en `sintonizador/ganancias.json`, frente a `TS_DEFECTO = 100 ms` de fábrica) y watchdog serial de `500 ms` (`sintonizador/enlace.py`).
2. **Identificación de Planta FOPDT y Auto-Sintonización PID Dual (`motores/sintonizador/`):**
   - Desarrollo de sketches de escalón en lazo abierto (`25–250 PWM` cada `5,000 ms`, muestreo `10 ms`), análisis automático de rango lineal y zona muerta (`rango_lineal.py`), y suite Python (`sintonizador.py` / `sintonia.py`) que ajusta modelos $G(s) = \frac{K e^{-\theta s}}{\tau s + 1}$ por motor (`K = 0.1421–0.1547 rpm/PWM`, `τ = 0.0184–0.0343 s` registrados en `ganancias.json`).
   - Cálculo y carga por serial de dos juegos de ganancias por motor (**`REF` ITAE** para seguimiento de referencia y **`PERT` IAE** para rechazo de perturbaciones) con mezcla *bumpless* en `TMEZ = 500 ms`, `BANDA = 0.2 rpm` y persistencia en memoria no volátil **NVS** (`Preferences`).
3. **Telemetría Desacoplada vía MQTT y Centro de Control NASA OpenMCT (`HMI/rover_mct/` + `jetson/server.py`):**
   - Sustitución de Flask/HTTP por un bus MQTT (`:1883`) con **Aedes** y `paho-mqtt`, diferenciando canales de baja latencia (`rover/teleop` en `QoS 0` con descarte por número de secuencia) frente a comandos críticos y estado de conexión (`rover/commands`, `rover/status` LWT en `QoS 1` con retención).
   - Puente Node.js (`Express 5` + `ws` en `:8080`) que alimenta **15 canales** en **NASA OpenMCT** con vista personalizada `"Plano 2D"` en Canvas (`35 px/m`, estela de `1,000` puntos) y reinicio remoto de pose (`POST /api/reset-pose`).
4. **Odometría Diferencial de 6 Ruedas a 50 Hz y Navegación Autónoma (`jetson/odo.py`, `jetson/command.py`):**
   - Integración por punto medio a `50 Hz` (`track_width_m = 0.80 m`) promediando los 3 motores por lado (`0.33 / 0.33 / 0.34`), fusionada con rumbo magnético LSM303DLH calibrado (hard/soft-iron + filtro EMA `α = 0.15`) para seguimiento de waypoints (`DIST_TOLERANCE = 0.20 m`, `ANGLE_TOLERANCE = 0.15 rad`).
5. **Visión Estereoscópica ZED y Manipulación Autónoma Verificada por Peso (`jetson/vision_zed.py`, `jetson/util.py`, `motores/Sensores/`):**
   - Captura thread-safe de color y mapa de profundidad (`VGA 640×480 @ 15 FPS`, rango `0.2–20.0 m`), seguimiento visual con transición progresiva a centrado diferencial *Skid-Steer* (`4–8 RPM`, banda muerta `0.08`, validación de `5` frames consecutivos) y disparo de rutina de brazo (`B0`) con confirmación de carga en **HX711**.
6. **Arbitraje Seguro de Control y Teleoperación Baja Latencia (`jetson/util.py`, `jetson/teleop.py`):**
   - Árbitro único de escritura serial (`SenderJetson`) con prioridad estricta `Manual (25 RPM max, watchdog 0.45 s) > Visión (10 RPM) > Ruta (10 RPM)` y cliente de teleoperación para **DualSense (PS5)** y teclado con limitador de rampa (`150 RPM/s`) y modos `--sim`, `--local` y `--diag`.

---

<!--
## 📝 Bullets Listos para Currículum (CV)

### 🇲🇽 Versión en Español

- **Arquitectura Robótica Distribuida & Comunicaciones:** Diseñé e integré la arquitectura en 3 niveles de un rover lunar 6WD (**NASA OpenMCT / Node.js** ⇄ **MQTT** ⇄ **NVIDIA Jetson Orin Nano** ⇄ **3× ESP32**), migrando el sistema de HTTP/Flask a **MQTT** (`:1883`) con QoS diferenciado, Last Will (`rover/status`) y puente WebSocket en tiempo real hacia **15 canales** de telemetría en OpenMCT.
- **Control Embebido & Sintonización PID FOPDT:** Implementé control en lazo cerrado para **6 motores DC con encoders en cuadratura 4×** (`4,192 cuentas/rev`, `20 kHz` PWM en ESP32: `100 ms` / `10 Hz` en `der`/`izq`, y `TS = 50 ms` / `20 Hz` con watchdog `500 ms` en `*_sintonizacion`), desarrollando una suite Python de identificación **FOPDT** y optimización **PID ISA dual (ITAE/IAE)** con mezcla *bumpless* y persistencia en **NVS**.
- **Navegación Autónoma, Odometría & Visión Estéreo:** Desarrollé la estimación de pose diferencial de 6 ruedas a **50 Hz** (`L = 0.80 m`) y el seguimiento de trayectoria con fusión IMU/odometría (`0.20 m` / `0.15 rad` de tolerancia), integrados con visión estereoscópica **Stereolabs ZED** (HSV + profundidad) y centrado *Skid-Steer* para recolección automatizada con brazo y confirmación por celda de carga **HX711**.
- **Teleoperación & Validación Hardware-in-the-Loop:** Construí el cliente de teleoperación **DualSense (PS5) / teclado** con limitador de aceleración (`150 RPM/s`), arbitraje jerárquico con watchdog de `0.45 s` y simuladores locales (`connect_sim.py`, `rover_viz.py`) para pruebas sin hardware completo.

### 🇺🇸 English Version

- **Distributed Robotics Architecture & Telemetry:** Architected a 3-tier **6WD lunar rover** platform (**NASA OpenMCT / Node.js** ⇄ **MQTT** ⇄ **NVIDIA Jetson Orin Nano** ⇄ **3× ESP32**), migrating legacy HTTP/Flask links to an **MQTT** pub/sub bus (`:1883`) with QoS separation, LWT fault detection, and a WebSocket bridge streaming **15 live telemetry channels** into a custom 2D Canvas OpenMCT mission console.
- **Embedded Motor Control & FOPDT PID Tuning:** Built real-time closed-loop traction firmware across dual ESP32 nodes (**6× DC motors**, `4×` quadrature encoders at `4,192 counts/rev`, `20 kHz` PWM: `100 ms` / `10 Hz` base PID in `der`/`izq`, and `TS = 50 ms` / `20 Hz` tunable mode vs. `100 ms` factory default with `500 ms` serial watchdog in `*_sintonizacion`), paired with a Python **FOPDT** system-identification and **2-DOF ISA PID (ITAE/IAE)** auto-tuning suite (`ganancias.json`, `enlace.py`) with bumpless transfer and **NVS** flash persistence.
- **Sensor Fusion, Odometry & Stereo Vision:** Engineered **50 Hz** 6-wheel differential odometry (`0.80 m` track width) and waypoint tracking (`0.20 m` / `0.15 rad` tolerances) coupled with **Stereolabs ZED** depth-assisted HSV object tracking, *Skid-Steer* visual centering, and **HX711** load-cell-verified robotic arm sampling.
- **Low-Latency Teleoperation & Simulation Tooling:** Implemented a **PS5 DualSense / keyboard** teleoperation client featuring slew-rate limiting (`150 RPM/s`), hierarchical command arbitration (`Manual > Vision > Route` with `0.45 s` safety watchdog), and software-in-the-loop simulation harnesses for offline validation.
-->

## 🔗 Documentación Detallada por Módulo
- [`README.md`](README.md) — Portada, guía de ramas (`jetson_mqtt_test`, `jetson`, `main`), arquitectura y arranque rápido.
- [`jetson/README.md`](jetson/README.md) — Cómputo a bordo, ZED, odometría, navegación, MQTT y teleoperación.
- [`motores/README.md`](motores/README.md) — Firmwares ESP32, pinout, fusión IMU/HX711 y sintonizador PID FOPDT.
- [`HMI/README.md`](HMI/README.md) — Estación base NASA OpenMCT, broker Aedes y servidor Express/WebSocket.
- [`Wifi/README.md`](Wifi/README.md) — Receptor MQTT Python, interfaz PyQt5 y calibración HSV.
- [`Mapa 2D/README.md`](Mapa%202D/README.md) — Mapeo 2D de odometría directa por USB.
- [`requerimientos_tecnicos_motores.m`](requerimientos_tecnicos_motores.m) — Script MATLAB de dimensionamiento rocker-bogie 6WD.
