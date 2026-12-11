# 🧠 Nodo de Cómputo a Bordo (NVIDIA Jetson Orin Nano) — `jetson/`

[![Volver al Repositorio](https://img.shields.io/badge/⬅%20TMR-README_Principal-152238?style=flat-square)](../README.md)
![Hardware](https://img.shields.io/badge/SBC-NVIDIA_Jetson_Orin_Nano-76B900?style=flat-square&logo=nvidia&logoColor=white)
![Visión](https://img.shields.io/badge/Visión-Stereolabs_ZED_%2B_OpenCV-5C3EE8?style=flat-square&logo=opencv&logoColor=white)
![Protocolo](https://img.shields.io/badge/Telemetría-MQTT_%3A1883_%7C_UART_115200-3776AB?style=flat-square)

Módulo central de cómputo a bordo del rover lunar 6WD ejecutado en la **NVIDIA Jetson Orin Nano**. Integra el enlace serial con los tres microcontroladores ESP32 (`ESP_L`, `ESP_R` y `sensores`), la estimación de pose por odometría diferencial (`50 Hz`), la visión estéreo con cámara **Stereolabs ZED**, el seguimiento autónomo de trayectoria con fusión IMU, el control teleoperado con **DualSense (PS5)** y el cliente **MQTT** hacia la estación de control.

> [!NOTE]
> **Evolución desde la rama `main`:** En `main`, el cómputo a bordo residía en `rasp/` sobre Raspberry Pi 5 (`main.py`, `connect.py`, `server.py`, `video_stream.py`, `zed.py`, `calibracion.py`) usando servidor HTTP/Flask. Al migrar el hardware a NVIDIA Jetson Orin Nano (rama `jetson`), el código se trasladó a `jetson/` incorporando `odo.py`, `command.py`, `util.py`, `vision_zed.py` y `local_debug.py`; posteriormente, en `jetson_mqtt_test`, se reemplazó Flask por mensajería **MQTT** (`paho-mqtt`) y se añadieron `teleop.py` y `test_scripts/`. La carpeta local `rasp/` permanece vacía como remanente histórico sin archivos rastreados en `HEAD`.

---

## 🏗️ Arquitectura y Flujo de Datos

```mermaid
flowchart TB
    subgraph BASE["💻 Estación Base / Broker MQTT (:1883)"]
        BRK["Broker MQTT Aedes (:1883)"]
        HMI["HMI OpenMCT / Teleop Remoto"]
    end

    subgraph JETSON["🧠 jetson/ (NVIDIA Jetson Orin Nano)"]
        ZED["ZEDShared (vision_zed.py)\nVGA 15 FPS · Rotación 180° + Depth"]
        VIS["VisionZED (vision_zed.py)\nHSV + Morfología + Profundidad"]
        TRK["ImgProcessorJetson (util.py)\nAcercamiento + Centrado + Brazo"]
        CMD["Route_Command (command.py)\nfollow_path + Filtro Complementario"]
        ODO["RoverOdometry (odo.py)\n50 Hz · Trocha L = 0.80 m"]
        SND["SenderJetson (util.py)\nÁrbitro: Manual > Visión > Ruta"]
        SRV["MQTT Client (server.py)\nClient ID: Jetson_Rover"]
        ESP["ESP (connect.py)\nUART 115200 baud · 3 puertos"]
    end

    subgraph MCU["⚡ Microcontroladores ESP32"]
        ESPL["ESP_L (Tracción Izquierda · 3 motores)"]
        ESPR["ESP_R (Tracción Derecha · 3 motores)"]
        ESPS["ESP Sensores (LSM303DLH + HX711 + Brazo)"]
    end

    ZED --> VIS
    VIS --> TRK
    TRK -->|"vision_override / send_vision()"| SND
    TRK -->|"act_arm() / wait_for_peso_change()"| ESP
    ODO --> CMD
    ESP -->|"get_sensor_state() (heading)"| CMD
    CMD -->|"send_route()"| SND

    SRV <-->|"rover/teleop (QoS 0)\nrover/commands (QoS 1)"| BRK
    BRK <--> HMI
    SRV -->|"send_manual() / emergency_stop()"| SND
    ODO -->|"pose, velocity (10 Hz)"| SRV
    ESP -->|"rover_state, rover_sensors (10 Hz)"| SRV
    SRV -->|"rover/odometry, sensors, telemetry, status"| BRK

    SND -->|"S<rpm> (+ adelante / - reversa)"| ESP
    ESP <-->|"USB Serial 115200"| ESPL
    ESP <-->|"USB Serial 115200"| ESPR
    ESP <-->|"USB Serial 115200 · B0"| ESPS
```

---

## 📂 Módulos del Subsistema

| Archivo / Carpeta | Responsabilidad |
| :--- | :--- |
| **[`main.py`](main.py)** | Orquestador principal. Conecta los ESP32 (`ESP`), inicializa `ZEDShared` (espera `3.0 s` de estabilización), `RoverOdometry`, `VisionZED`, `SenderJetson`, `ImgProcessorJetson`, `Route_Command`, lanza el hilo MQTT (`server.run`) apuntando a `LAPTOP_BROKER_IP`, ejecuta `follow_path()` y opcionalmente abre `local_debug.run_debug()` (`DRAW_LOCAL = True`). |
| **[`connect.py`](connect.py)** | Clase `ESP`. Escanea `/dev/ttyUSB*` y `/dev/ttyACM*` (o puertos `COM` en Windows) a `115200` baud (timeout de identificación `6.0 s`), clasifica `ESP_L`, `ESP_R` y `sensores`, parsea telemetría en hilos dedicados y expone `send_uart()`, `act_arm()` (`B0\n`) y `wait_for_peso_change()`. |
| **[`odo.py`](odo.py)** | Clase `RoverOdometry`. Hilo a `50 Hz` (`track_width_m = 0.80 m`) que integra `(x, y, theta)` por punto medio usando el promedio ponderado de los 3 motores por lado (`0.33, 0.33, 0.34`). |
| **[`command.py`](command.py)** | Clase `Route_Command`. Seguimiento autónomo de waypoints (`follow_path`) con filtro complementario configurable (`cf_alpha`, default `1.0`), pausa/reanudación (`Standby`) y tolerancias `DIST_TOLERANCE = 0.20 m`, `ANGLE_TOLERANCE = 0.15 rad`. |
| **[`util.py`](util.py)** | Contiene `ImgProcessorJetson` (máquina de estados de detección, acercamiento diferencial, centrado fino y activación del brazo) y `SenderJetson` (único escritor serial con arbitraje de prioridades y watchdog manual de `0.45 s`). |
| **[`server.py`](server.py)** | Cliente MQTT `Jetson_Rover` (`paho-mqtt` v2). Publica telemetría a `10 Hz`, gestiona Last Will en `rover/status`, recibe setpoints en `rover/teleop` y ejecuta acciones de estado en `rover/commands`. |
| **[`vision_zed.py`](vision_zed.py)** | Clases `ZEDShared` (captura BGRA→BGR rotada `180°` + mapa de profundidad con vecindario mediana `radius=2`) y `VisionZED` (segmentación HSV, morfología 5×5, selección de objetivo por área y medición de distancia). |
| **[`calibracion.py`](calibracion.py)** | Herramienta interactiva OpenCV para fijar exposición/ganancia/WB de la ZED y calibrar rangos HSV circulares (`red`, `blue`, `green`) guardándolos atómicamente en [`config/colors.json`](config/colors.json). |
| **[`teleop.py`](teleop.py)** | Cliente de teleoperación para **DualSense (PS5)** y teclado (`W/A/S/D` o flechas) con modos remoto MQTT, local USB (`--local`), simulación (`--sim`) y diagnóstico (`--diag`). Incluye `SlewRateLimiter` (`150 RPM/s`) y filtro delta + heartbeat (`0.15 s`). |
| **[`local_debug.py`](local_debug.py)** | Ventana OpenCV `"DEBUG ZED"` (`672×376`) con retícula de centrado, distancia, área y HUD de odometría (`ESC`/`q` para salir, `r` para resetear pose). |
| **[`video_stream.py`](video_stream.py)** | Generador MJPEG heredado (`TARGET_FPS = 8`, calidad JPEG `40`) sobre `ZEDShared.get_frame_copy()`. |
| **[`config/colors.json`](config/colors.json)** | Calibración activa formato `v2` (ajustes fijos de cámara + rangos HSV + estadísticas de muestreo). |
| **[`test_scripts/`](test_scripts/)** | Suite de scripts de prueba y simulación (`connect_sim.py`, `rover_viz.py`, `test_base_station.py`, `test_follow_path_laptop.py`, `test_laptop_peer_main.py`, `test_laptop_self_main.py`). |

---

## 🔌 Protocolo Serial USB (`connect.py` — `115200 baud`)

Al invocar `ESP.connect()`, se abren los puertos disponibles (`rtscts=False, dsrdtr=False`) y se espera hasta `6.0 s` la cabecera de identificación:

| Dispositivo | Cabecera de Identificación | Trama Entrante (ESP → Jetson) | Comandos Salientes (Jetson → ESP) |
| :--- | :--- | :--- | :--- |
| **`ESP_L` / `ESP_R`** | `"ESP_L"` / `"ESP_R"` | `ESP_L/R,<seq>,<rpm0>,<v0>[,<rpm1>,<v1>[,<rpm2>,<v2>]]` *(4 a 8 campos)* | `S<valor>\n` *(RPM con signo: `+` adelante, `-` reversa)* |
| **`sensores`** | `"sensores"` | `sensores,<pitch>,<heading>,<velocity>,<terrain_text>,<peso>` *(6 campos)* | `B0\n` *(rutina de recolección del brazo y pesaje)* |

- **Detección de carga (`wait_for_peso_change`):** bloquea hasta `10.0 s` (sondeo cada `0.05 s`) verificando si `peso` varía fuera de la banda `[0.9 * initial_peso, 1.1 * initial_peso]`.

---

## 📡 Arquitectura MQTT (`server.py` — Puerto `1883`)

- **Client ID:** `"Jetson_Rover"` · **Keepalive:** `60 s` · **Last Will (LWT):** tópico `rover/status`, payload `"offline"`, `qos=1`, `retain=True`. Al conectar publica `"online"` con `retain=True`.

| Tópico MQTT | Dirección | Frecuencia / QoS | Esquema de Payload Verificado |
| :--- | :--- | :--- | :--- |
| **`rover/odometry`** | Jetson → Broker | `10 Hz` · `QoS 0` | `{"x": float, "y": float, "theta": float, "v": float, "omega": float}` |
| **`rover/sensors`** | Jetson → Broker | `10 Hz` · `QoS 0` | `{"rover_sensors": {"sensores": {"pitch": float, "heading": float, "velocity": float, "terrain_text": str, "peso": float}, "last_update": float}}` |
| **`rover/telemetry`** | Jetson → Broker | `10 Hz` · `QoS 0` | `{"rover_state": {"left_side": {"seq": int, "motors": [{"rpm": float, "m/s": float} x3]}, "right_side": {...}, "last_update": float}}` |
| **`rover/status`** | Jetson → Broker | Evento · `QoS 1, retain` | `"online"` / `"offline"` |
| **`rover/teleop`** | Broker → Jetson | Stream · `QoS 0` | `{"l": int, "r": int, "s": int, "max": int}` *(descarta paquetes viejos por secuencia `s`)* |
| **`rover/commands`** | Broker → Jetson | Evento · `QoS 1` | `{"action": "<reset_pose\|set_mode\|resume_route\|pause_route\|emergency_stop\|act_arm>", ...}` |
| **`rover/commands/response`** | Jetson → Broker | Respuesta · `QoS 1` | `{"status": "ok", "action": "..."}` o `{"status": "ok", "mode": "MANUAL"\|"STANDBY"}` |

### Acciones en `rover/commands`
- `reset_pose`: reinicia `odo.reset_pose()` y `cmd.reset_path()`.
- `set_mode`: recibe `"manual": true|false`; resetea `_last_teleop_seq = -1`, actualiza `sender.set_manual_mode(manual)` y pausa la ruta si `manual=true`.
- `resume_route` / `pause_route`: reanuda o pausa `Route_Command.follow_path()`.
- `emergency_stop`: llama `sender.emergency_stop()` (o `esp.send_uart("0", "0")`) y pausa la ruta.
- `act_arm`: ejecuta `esp.act_arm()` enviando `B0\n` al ESP32 de sensores.

---

## ⚙️ Control, Odometría y Visión ZED

### Jerarquía de Prioridades (`SenderJetson`) y Navegación (`Route_Command`)
1. **Prioridad 1 — Manual (`manual_override`):** tope `MANUAL_MAX_RPM = 25` (o `max` recibido por teleop), keepalive UART cada `0.08 s` y watchdog `MANUAL_TIMEOUT_S = 0.45 s` que fuerza `("0", "0")` si cesan los paquetes.
2. **Prioridad 2 — Visión (`ImgProcessorJetson`):** tope `MAX_RPM = 10`. Entra en tracking tras `N_ENTER = 5` frames válidos (`area >= 500`) y sale tras `N_EXIT = 10` frames perdidos. Por debajo de `Y_TRIGGER = 0.40` de la altura del frame avanza diferencialmente (`APPROACH_RPM = 8`, `STEER_GAIN_RPM = 4`); al cruzar `cy >= 0.40 * frame_h` (histéresis `Y_HYST = 0.35`) gira en sitio (`4..8 RPM`, deadband `8%` del ancho o mínimo `20 px`) y tras `N_CENTERED = 5` frames centrado acciona el brazo (`act_arm()` + `wait_for_peso_change()`).
3. **Prioridad 3 — Ruta (`Route_Command`):** `BASE_RPM = 10`, `TURN_RPM = 7`, `DIST_TOLERANCE = 0.20 m`, `ANGLE_TOLERANCE = 0.15 rad`. Fusiona orientación de odometría e IMU con `_fuse_heading()` (`cf_alpha = 1.0` por defecto).

### Cámara ZED y Calibración (`config/colors.json`)
- **Parámetros ZED (`ZEDShared`):** `resolution="VGA"`, `fps=15`, `depth_mode="PERFORMANCE"`, `min_depth=0.2 m`, `max_depth=20.0 m`, `confidence_threshold=50`, `LOCK_EXPOSURE_AT_RUNTIME = True`.
- **Calibración vigente en [`config/colors.json`](config/colors.json) (`version: 2`):** `exposure: 25`, `gain: 4`, `whitebalance_temperature: 4700` (`VGA @ 15 fps`), con rangos calibrados para `red` (2 intervalos por cruce de hue `172..179` y `0..4`), `blue` (`113..131`) y `green` (`63..83`).
- **Controles de `calibracion.py`:** `L` fijar cámara desde AUTO (espera `2.0 s`), `W/A/S/D` o flechas mover ROI, `+`/`-` tamaño ROI (`10..200 px`), `C` capturar `10` frames distintos, `N` aceptar color, `B` regresar, `R` reset, `G` guardar y salir, `ESC` salir sin guardar.

---

## 🎮 Teleoperación DualSense (`teleop.py`)

| Control DualSense | Teclado (ventana Pygame) | Acción |
| :--- | :--- | :--- |
| `R2` / `L2` o Stick Izq `Y` | `W` / `S` o `↑` / `↓` | Acelerar adelante / reversa (`arcade_triggers` por defecto) |
| Stick Izq `X` | `A` / `D` o `←` / `→` | Giro diferencial izquierda / derecha |
| `Options` | `M` | Alternar `MANUAL` ↔ `STANDBY` |
| `O` (Círculo) | `Espacio` / `E` | Paro de emergencia (`emergency_stop`) |
| `△` (Triángulo) | `R` | Reanudar ruta autónoma (`resume_route`) |
| `Share` / `Create` | `Z` | Resetear pose y ruta (`reset_pose`) |
| `X` (Cruz) | `B` | Accionar brazo (`B0`) |
| `L1` / `R1` | `[` o `-` / `]` o `=` | Bajar / subir tope `MAX_RPM` en pasos de `5` (`5..60 RPM`) |

---

## 🧪 Scripts de Prueba (`test_scripts/`)

| Script | Propósito |
| :--- | :--- |
| [`test_scripts/connect_sim.py`](test_scripts/connect_sim.py) | Inyecta tramas simuladas `ESP_L`, `ESP_R` y `sensores` a `20 Hz` en `ESP` + `RoverOdometry` y publica por MQTT a `127.0.0.1:1883`. |
| [`test_scripts/test_follow_path_laptop.py`](test_scripts/test_follow_path_laptop.py) | Prueba `Route_Command.follow_path` con ESP32 reales por USB sin `pyzed` ni `paho-mqtt` (`--path line\|square\|"x,y;..."`, `--alpha`, `--no-viz`). |
| [`test_scripts/rover_viz.py`](test_scripts/rover_viz.py) | Visualizador Pygame de pose, trayectoria planeada, estela y `fused_theta` usado por `teleop.py` y `test_follow_path_laptop.py`. |
| [`test_scripts/test_base_station.py`](test_scripts/test_base_station.py) | Suscriptor MQTT de diagnóstico a `rover/#` en `localhost:1883`. |
| [`test_scripts/test_laptop_peer_main.py`](test_scripts/test_laptop_peer_main.py) | Generador de telemetría dummy hacia un broker externo (`BROKER_IP = "148.238.2.83"`). |
| [`test_scripts/test_laptop_self_main.py`](test_scripts/test_laptop_self_main.py) | Simulación local de `main.py` con mocks de `pyzed`, `ESP` y `RoverOdometry` hacia `localhost:1883`. |

---

## ▶️ Dependencias y Comandos de Ejecución

### Dependencias
- **Python 3.10+** (ver [`../requirements.txt`](../requirements.txt)): `pyserial`, `paho-mqtt`, `opencv-python`, `numpy`, `pygame` (para `teleop.py` / `rover_viz.py`).
- **SDK Stereolabs ZED** (`pyzed.sl`) instalado en la Jetson Orin Nano para `vision_zed.py`, `calibracion.py`, `local_debug.py` y `main.py`.

### Comandos Exactos
```bash
cd jetson

# 1. Calibrar colores y fijar exposición/WB de la cámara ZED (genera config/colors.json)
python3 calibracion.py

# 2. Verificar cámara ZED + visión + HUD sin motores
python3 local_debug.py

# 3. Arranque completo en la Jetson Orin Nano
#    (Antes, verificar LAPTOP_BROKER_IP en main.py; valor actual: "172.32.166.50")
python3 main.py

# 4. Teleoperación DualSense / Teclado
python3 teleop.py --broker 172.32.166.50 --port 1883 --max-rpm 20 --mode arcade_triggers
python3 teleop.py --sim     # Simulación local con SimulatedESP + RoverViz
python3 teleop.py --local   # Conexión directa a los ESP32 por USB
python3 teleop.py --diag    # Diagnóstico en vivo de ejes y botones DualSense
```

---

## 🔗 Navegación Relacionada
- **Microcontroladores y Control PID:** [`../motores/README.md`](../motores/README.md)
- **Estación de Control Web NASA OpenMCT + Broker:** [`../HMI/README.md`](../HMI/README.md)
- **Receptor WiFi, Calibración Estándar y HMI PyQt:** [`../Wifi/README.md`](../Wifi/README.md)
- **Mapeo 2D de Odometría sin Raspberry/Jetson:** [`../Mapa%202D/README.md`](../Mapa%202D/README.md)
