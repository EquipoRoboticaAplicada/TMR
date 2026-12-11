# 🌕 TMR — Rover Lunar 6WD Autónomo y Teleoperado (Jetson Orin Nano, ESP32, MQTT & NASA OpenMCT)

![Jetson Orin Nano](https://img.shields.io/badge/SBC-NVIDIA_Jetson_Orin_Nano-76B900?style=for-the-badge&logo=nvidia&logoColor=white)
![ESP32 / Arduino](https://img.shields.io/badge/MCU-3%C3%97_ESP32_%2F_Arduino-E7352C?style=for-the-badge&logo=espressif&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?style=for-the-badge&logo=python&logoColor=white)
![MQTT](https://img.shields.io/badge/Protocolo-MQTT_%3A1883_(Aedes_%2B_paho)-660066?style=for-the-badge&logo=mqtt&logoColor=white)
![NASA OpenMCT](https://img.shields.io/badge/HMI-NASA_OpenMCT_4.3.0-0B3D91?style=for-the-badge&logo=nasa&logoColor=white)
![ZED / OpenCV](https://img.shields.io/badge/Visi%C3%B3n-Stereolabs_ZED_%2B_OpenCV-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white)
![MATLAB](https://img.shields.io/badge/An%C3%A1lisis-MATLAB_Rocker--Bogie-0076A8?style=for-the-badge)

> [!IMPORTANT]
> **Aviso para quien entra por primera vez al repositorio en GitHub:** la rama principal por defecto (`main`) conserva únicamente la etapa inicial con **Raspberry Pi 5**. Para revisar el código vigente, el centro de control **NASA OpenMCT**, la arquitectura **MQTT** y el trabajo más reciente del equipo, cambia a la rama activa **`jetson_mqtt_test`** (`git checkout jetson_mqtt_test`).

Sistema robótico móvil **6WD tipo rocker-bogie** con arquitectura distribuida en **3 niveles** (*Estación Base Web NASA OpenMCT / Teleop* ⇄ *Broker MQTT* ⇄ *NVIDIA Jetson Orin Nano* ⇄ *3× ESP32*). Integra control de tracción en lazo cerrado para **6 motores DC con encoders en cuadratura 4×**, identificación experimental de planta **FOPDT** con sintonización PID dual (**ITAE / IAE**) almacenada en NVS, fusión sensorial **IMU + celda de carga HX711** con brazo manipulador de **4 servomotores**, odometría diferencial a **50 Hz** con filtro complementario, visión estereoscópica **Stereolabs ZED** con seguimiento diferencial *Skid-Steer* y telemetría en tiempo real vía **MQTT** hacia **NASA OpenMCT**.

---

## 🌿 Guía de Ramas del Repositorio

El historial de **440 commits** del proyecto refleja tres etapas claras de hardware y comunicaciones. Si navegas por GitHub por primera vez, utiliza esta guía para ubicarte:

| Rama | Estado | Rango de Fechas | Commits | Arquitectura y Cambios Clave |
| :--- | :--- | :--- | :---: | :--- |
| **`jetson_mqtt_test`** ⭐ | **Rama activa recomendada** | `2026-06-12` – `2026-11-21` | 430 acum. (`77` vs `jetson`) | **Cambio del protocolo de comunicación a MQTT** (`paho-mqtt` + broker **Aedes**), despliegue del centro de control web **NASA OpenMCT** ([`HMI/rover_mct/`](HMI/README.md)), `requirements.txt`, teleoperación DualSense/WASD ([`jetson/teleop.py`](jetson/README.md)), suite de sintonización PID [`motores/sintonizador/`](motores/README.md), mejoras de visión ZED, centrado diferencial *Skid-Steer* y seguimiento autónomo `follow_path`. |
| **`jetson`** | Histórica (Migración SBC) | `2026-03-31` – `2026-08-22` | 355 acum. (`204` vs `main`) | **Migración del proyecto al hardware de una NVIDIA Jetson Orin Nano** cuando fue adquirida: traslada `rasp/` a [`jetson/`](jetson/README.md), mueve la visión ZED y odometría a bordo, consolida los firmwares y herramientas de tracción/sensores en [`motores/`](motores/README.md), añade HMI PyQt ([`Wifi/HMI/`](Wifi/README.md)) y el modelado [`requerimientos_tecnicos_motores.m`](requerimientos_tecnicos_motores.m). |
| **`main`** | Histórica (Etapa RPi 5) | `2025-12-27` – `2026-04-12` | 152 (`131` no-merge) | **Etapa trabajada con una Raspberry Pi 5** y comunicación HTTP/Flask: carpetas `rasp/`, `motores_der/`, `motores_izq/`, [`Wifi/`](Wifi/README.md), [`Mapa 2D/`](Mapa%202D/README.md) y el primer firmware `Fusion_bascula_IMU_V3.ino`. *(Las carpetas vacías `rasp/`, `motores_der/` y `motores_izq/` en `jetson_mqtt_test` son remanentes sin archivos rastreados de esta etapa.)* |

---

## 🏗️ Arquitectura del Sistema (`jetson_mqtt_test`)

```mermaid
flowchart LR
    subgraph BASE["Estación Base y Broker MQTT"]
        OPENMCT["NASA OpenMCT 4.3.0\n(HMI/rover_mct/public/index.html)"]
        NODE["Express 5 + WS :8080\n(HMI/rover_mct/server.js)"]
        BROKER["Broker Aedes MQTT :1883\n(HMI/rover_mct/broker.js)"]
        TELEOP["Teleop DualSense / WASD\n(jetson/teleop.py)"]
        WIFI["HMI PyQt5 / Pygame\n(Wifi/HMI/HMI.py y map.py)"]
    end

    subgraph JETSON["Cómputo a Bordo: NVIDIA Jetson Orin Nano (jetson/)"]
        ZED["ZEDShared + VisionZED\n(vision_zed.py · VGA 15 FPS)"]
        IMG["ImgProcessorJetson\n(util.py · Skid-Steer + Brazo)"]
        ODO["RoverOdometry\n(odo.py · 50 Hz · L=0.80 m)"]
        CMD["Route_Command\n(command.py · follow_path)"]
        SND["SenderJetson\n(Manual > Visión > Ruta)"]
        SRV["Cliente MQTT Jetson_Rover\n(server.py · 10 Hz)"]
        CON["Gestor Serial ESP\n(connect.py · 115200 baud)"]
    end

    subgraph MCU["Microcontroladores ESP32 (motores/)"]
        ESPL["ESP_L: 3x IBT-2 + Encoders x4\n(motores/izq/ y izq_sintonizacion/)"]
        ESPR["ESP_R: 3x IBT-2 + Encoders x4\n(motores/der/ y der_sintonizacion/)"]
        ESPS["ESP Sensores: LSM303DLH + HX711 + 4 Servos\n(Fusion_bascula_IMU_V5.ino)"]
    end

    OPENMCT <-->|"WebSocket :8080 / REST"| NODE
    NODE <-->|"MQTT :1883"| BROKER
    TELEOP -->|"rover/teleop (QoS 0)\nrover/commands (QoS 1)"| BROKER
    BROKER -->|"rover/odometry, sensors, telemetry"| WIFI
    BROKER <-->|"MQTT :1883 (LWT rover/status)"| SRV

    ZED --> IMG
    IMG -->|"send_vision() / act_arm()"| SND
    ODO --> CMD
    CMD -->|"send_route()"| SND
    SRV -->|"send_manual() / emergency_stop()"| SND
    ODO -->|"Pose 10 Hz"| SRV
    CON -->|"Telemetría 10 Hz"| SRV
    CON -->|"Heading IMU"| CMD
    SND -->|"Comandos S(rpm) / B0"| CON

    CON <-->|"USB Serial 115200"| ESPL
    CON <-->|"USB Serial 115200"| ESPR
    CON <-->|"USB Serial 115200"| ESPS
```

---

## ⚙️ Subsistemas y Capacidades Técnicas Verificadas

| Subsistema | Hardware / Tecnologías | Capacidades Verificadas en Código | Documentación |
| :--- | :--- | :--- | :--- |
| **Cómputo a Bordo (`jetson/`)** | NVIDIA Jetson Orin Nano, Stereolabs ZED, `pyserial`, `paho-mqtt`, OpenCV | Odometría diferencial `50 Hz` (`L = 0.80 m`, promedio ponderado `0.33/0.33/0.34`), `Route_Command.follow_path` (`DIST_TOLERANCE = 0.20 m`, `ANGLE_TOLERANCE = 0.15 rad`, filtro complementario `cf_alpha = 1.0`), visión ZED (`VGA 15 FPS`, `0.2–20.0 m`, rotación `180°`), centrado *Skid-Steer* (`4–8 RPM`, banda muerta `0.08`, `5` frames centrados) y arbitraje `Manual (25 RPM, watchdog 0.45 s) > Visión (10 RPM) > Ruta (10 RPM)`. | [`jetson/README.md`](jetson/README.md) |
| **Tracción, PID y Sensores (`motores/`)** | 3× ESP32, 6× IBT-2 (`20 kHz` 8-bit PWM), encoders `4,192` cuentas/rev (`16 PPR × 262`), LSM303DLH, HX711, 4× servos | Firmwares base `der`/`izq` (PID paralelo `Kp=0.5, Ki=1.0, Kd=0.0`, `SAMPLE_TIME = 100 ms` / `10 Hz`) y firmwares `der_sintonizacion`/`izq_sintonizacion` con PID ideal ISA de 2 grados (`REF` ITAE / `PERT` IAE) mezclados en `TMEZ = 500 ms` (`TS = 50 ms` / `20 Hz`, `BANDA = 0.2 rpm`, watchdog y persistencia NVS `pid_tuning/cfg`). Suite `sintonizador/` con modelos FOPDT (`K = 0.1421–0.1547 rpm/PWM`, `τ = 0.0184–0.0343 s` en `ganancias.json`) y nodo `Fusion_bascula_IMU_V5.ino` (EMA `α = 0.15`, `B0` / `BOPEN`). | [`motores/README.md`](motores/README.md) |
| **Estación Base Web (`HMI/rover_mct/`)** | NASA OpenMCT `4.3.0-rc1`, Node.js, Express 5, `ws`, Aedes MQTT | Broker MQTT local en `:1883` (`broker.js`) + servidor HTTP/WS en `:8080` (`server.js`). Diccionario de **15 canales** (`rover.spacecraft:rover`), vista personalizada `"Plano 2D"` (`700×600`, `35 px/m`, estela `1,000` pts), layouts `Centro de Control.json` / `Vista RPM.json` y botón `POST /api/reset-pose`. | [`HMI/README.md`](HMI/README.md) |
| **Estación Python y Calibración (`Wifi/`)** | Python, `paho-mqtt`, PyQt5, Pygame, OpenCV | Cliente `Receiver` (`HMI_Base_Station`, `:1883`, watchdog `2.0 s`), visualizador Pygame `1200×1000` (`50 px/m`), GUI PyQt5 de 3 pestañas (`10 Hz`, trayectoria + heatmap de `pitch ±40°` + tablas) y calibrador HSV para webcam (`calibracion.py`). | [`Wifi/README.md`](Wifi/README.md) |
| **Odometría Directa USB (`Mapa 2D/`)** | Laptop/PC + 2× ESP32 por USB (`115200 baud`), Pygame | Visualizador independiente (`odo_no_rasp.py` + `mapeo_trayectoria.py`) sin Jetson ni broker MQTT: escaneo serial (`handshake 3.0 s`), integración diferencial (`L = 0.80 m`) y renderizado `60 FPS` con reinicio de pose (`R`). | [`Mapa 2D/README.md`](Mapa%202D/README.md) |
| **Dimensionamiento MATLAB** | MATLAB | Cálculo analítico rocker-bogie 6 ruedas (`23 kg`, pendiente `45°`, rueda `Ø 0.17 m`, `Crr = 0.20`, `v = 0.30 m/s`, `14.8 V`, `FS = 2.5`) y validación del motorreductor candidato `JGB37-3530-56.25K`. | [`requerimientos_tecnicos_motores.m`](requerimientos_tecnicos_motores.m) |

---

## 🗺️ Mapa Navegable de Carpetas y Archivos

| Ruta | Descripción del Contenido | Enlace |
| :--- | :--- | :--- |
| **`jetson/`** | Cómputo a bordo (Jetson Orin Nano): orquestador `main.py`, enlaces USB `connect.py`, odometría `odo.py`, navegación `command.py`, visión ZED, MQTT `server.py`, teleoperación `teleop.py` y `test_scripts/`. | [`jetson/README.md`](jetson/README.md) |
| **`motores/`** | Firmwares ESP32 de tracción (`der/`, `izq/`), identificación en lazo abierto (`der_escalon/`, `izq_escalon/`, `rango_lineal.py`), PID dual NVS (`der_sintonizacion/`, `izq_sintonizacion/`), suite `sintonizador/` y fusión `Sensores/Fusion_bascula_IMU_V5/`. | [`motores/README.md`](motores/README.md) |
| **`HMI/`** | Estación base web `HMI/rover_mct/` basada en NASA OpenMCT, Express 5, WebSocket, broker MQTT Aedes y script de diagnóstico `check_net.sh`. | [`HMI/README.md`](HMI/README.md) |
| **`Wifi/`** | Receptor MQTT Python (`receiver.py`), visualizador Pygame (`map.py`), interfaz PyQt5 (`HMI/HMI.py`) y calibración HSV (`calibracion.py`). | [`Wifi/README.md`](Wifi/README.md) |
| **`Mapa 2D/`** | Herramienta directa USB-a-PC de odometría diferencial (`odo_no_rasp.py`) y graficación 2D (`mapeo_trayectoria.py`). | [`Mapa 2D/README.md`](Mapa%202D/README.md) |
| **`CV_SUMMARY.md`** | Resumen ejecutivo de portafolio e ingeniería con stack real, retos resueltos y bullets bilingües (ES/EN) para currículum. | [`CV_SUMMARY.md`](CV_SUMMARY.md) |
| **`requirements.txt`** | Lista de 70 paquetes Python exportada del entorno de trabajo (`pyserial==3.5`, `numpy==2.4.6`, `matplotlib==3.10.8`, `scipy==1.16.2`, `PyQt6==6.11.0`, etc.). | [`requirements.txt`](requirements.txt) |
| **`requerimientos_tecnicos_motores.m`** | Script MATLAB de dimensionamiento mecánico/eléctrico de tracción para el chasis rocker-bogie 6WD. | [`requerimientos_tecnicos_motores.m`](requerimientos_tecnicos_motores.m) |

> [!NOTE]
> Las carpetas vacías `rasp/`, `motores_der/` y `motores_izq/` visibles en disco son remanentes históricos de la rama `main` y no contienen archivos rastreados en `jetson_mqtt_test`.

---

## 🕰️ Evolución Cronológica e Hitos de Ingeniería (440 Commits)

- **2025-12-27 (`e1061c9`) — Arranque en `main`:** Primeras pruebas de encoders (`rpm_encoder.ino`, `test_encoder.ino`) y detección de color/momentos invariantes.
- **2026-01-17 (`5433bc0`, `a410097`) — Enlace WiFi e IBT-2:** Primer cliente/servidor WiFi (`Wifi/main_pc.py`, `raspi_server.py`) y transición de puentes H hacia IBT-2.
- **2026-02-02 – 2026-03-01 (`2ca37d5`, `a938771`, `fbf358d`) — Nodos `rasp/` y `Mapa 2D/`:** Estructuración del servidor en Raspberry Pi 5, calibración JSON HSV y primera versión de `Mapa 2D/mapeo_trayectoria.py` + `odo_no_rasp.py` (6 ruedas).
- **2026-03-12 – 2026-03-30 (`bf3e5fa`, `16fa957`) — Navegación y ZED Inicial:** Lógica inicial de navegación autónoma y primer acoplamiento de cámara estereoscópica ZED.
- **2026-03-31 (`4b21340`, `51872ff`, `e0c50ab`) — Migración a Jetson Orin Nano (`jetson`):** Se renombra `rasp/` a `jetson/` y se ejecutan a bordo la visión ZED y la odometría.
- **2026-04-12 – 2026-04-17 (`3cdb044`, `683e185`, `99da287`) — Fusión Sensorial y HMI PyQt:** Filtro complementario de orientación (`command.py`), fusión báscula HX711 + IMU LSM303 (`V3` → `V5`), control de brazo en ESP32 y creación de `Wifi/HMI/`.
- **2026-06-11 (`6445e50`) — Dimensionamiento Rocker-Bogie:** Incorporación de `requerimientos_tecnicos_motores.m` y consolidación del algoritmo genérico de 3 motores por lado.
- **2026-06-12 – 2026-08-22 (`df6b26a`, `d903f6c`, `2d66e02`) — Transición a MQTT (`jetson_mqtt_test`):** Reemplazo de Flask/HTTP por arquitectura pub/sub MQTT en `jetson/server.py`, `Wifi/receiver.py` y `Wifi/HMI/HMI.py`, junto con `requirements.txt`.
- **2026-09-05 – 2026-10-24 (`f02768d`, `8cedb4e`) — Tracción Unificada y NASA OpenMCT:** Consolidación de firmwares `motores/der/der.ino` e `izq/izq.ino` y despliegue de la estación base web `HMI/rover_mct/` (Aedes + Express + OpenMCT).
- **2026-11-07 – 2026-11-14 (`dda2164`, `9ad0b08`, `79d465c`, `e4aa6d1`, `8504a57`) — Sintonización FOPDT/PID y Teleop DualSense:** Suite `motores/sintonizador/` (ITAE/IAE + NVS + watchdog `500 ms`), pruebas escalón `25–250` PWM, scripts `jetson/test_scripts/` y teleoperación `jetson/teleop.py`.
- **2026-11-21 (`bdbf7e0`) — Ajuste Final de Campo:** Restauración de centrado diferencial *Skid-Steer* en `ImgProcessorJetson` y ajuste de tolerancias `follow_path` (`0.20 m`, `0.15 rad`).

---

## 🚀 Instalación e Inicio Rápido (`jetson_mqtt_test`)

### 1. Clonar en la Rama Activa y Preparar Entorno Python
```bash
git clone -b jetson_mqtt_test https://github.com/EquipoRoboticaAplicada/TMR.git
cd TMR
pip install -r requirements.txt
# Paquetes usados por módulos específicos no listados en requirements.txt:
pip install paho-mqtt opencv-python pygame
# En la Jetson Orin Nano, instalar además el SDK Stereolabs ZED (pyzed.sl).
```

### 2. Estación Base Web NASA OpenMCT + Broker MQTT (`HMI/rover_mct/`)
```bash
cd HMI/rover_mct
npm install

# Terminal 1: Broker MQTT Aedes en puerto :1883
npm run broker

# Terminal 2: Servidor web OpenMCT + WebSocket en puerto :8080
npm run hmi
# (O apuntando a un broker remoto: node server.js mqtt://<IP_BROKER>:1883 8080)
```
Abre `http://localhost:8080` en el navegador. Para validar conectividad en Linux/macOS:
```bash
./check_net.sh <IP_BROKER> 1883 8080
```

### 3. Cómputo a Bordo en Jetson Orin Nano (`jetson/`)
Verifica `LAPTOP_BROKER_IP` dentro de `jetson/main.py` (actualmente `"172.32.166.50"`):
```bash
cd jetson
python3 calibracion.py   # Calibración HSV + exposición/WB de ZED -> config/colors.json
python3 main.py          # Arranque completo (ESP32 + ZED + Odometría + Ruta + MQTT)
```

### 4. Teleoperación DualSense / Teclado (`jetson/teleop.py`)
```bash
cd jetson
python3 teleop.py --broker <IP_BROKER> --port 1883 --max-rpm 20 --mode arcade_triggers
# Modos sin hardware completo:
python3 teleop.py --sim    # Simulación local con SimulatedESP y RoverViz
python3 teleop.py --local  # Conexión USB directa a los ESP32
```

### 5. Identificación y Sintonización PID (`motores/`)
```bash
cd motores/der_escalon && python rango_lineal.py
cd ../sintonizador && python sintonizador.py
```

---

## 👥 Equipo y Colaboradores

Distribución verificada sobre los **440 commits** del historial del repositorio (`main`, `jetson`, `jetson_mqtt_test`):

| Colaborador | Commits | Áreas de Contribución Verificadas |
| :--- | :---: | :--- |
| **David D.** | 228 | Arquitectura core en `jetson/` (`connect.py`, `odo.py`, `command.py`), firmwares ESP32 (`der/`, `izq/`, `der_sintonizacion/`, `izq_sintonizacion/`, `der_escalon/`), suite `motores/sintonizador/`, `requerimientos_tecnicos_motores.m` y `test_follow_path_laptop.py`. |
| **LivingCheerios** | 91 | Visión por computadora y cámara ZED (`calibracion.py`, `vision_zed.py`), `Route_Command` inicial, `util.py`, ejecución multi-hilo y depuración de integración. |
| **TPO-FRAN** | 41 | Odometría de 6 ruedas, integración de brazo y HMI, ajuste de parámetros de sintonización, recepción UART y centrado diferencial *Skid-Steer* + tolerancias de `follow_path`. |
| **vrdtska** | 36 | Migración de arquitectura a MQTT, estación de control web NASA OpenMCT (`HMI/rover_mct/`), teleoperación DualSense/WASD (`teleop.py`), modo simulación (`connect_sim.py`, `test_laptop_*`) y `requirements.txt`. |
| **isapelle** | 21 | Enlace WiFi inicial, empaquetado de datos y evolución del firmware de fusión sensorial `Fusion_bascula_IMU_V3.ino` → `V5.ino` (HX711 + LSM303DLH). |
| **ERAudem** | 13 | Estructura inicial de `rasp/`, `Mapa 2D/mapeo_trayectoria.py` v1.0, servidor inicial y primera versión de `Fusion_bascula_IMU_V3.ino`. |
| **JosueBerdealZ** | 10 | Cálculo preliminar de profundidad ZED, transformaciones de rotación y configuración de balance de blancos / calibración de cámara ZED. |
