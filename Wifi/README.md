# 📡 Receptor WiFi/MQTT, Calibración HSV y HMI PyQt/Pygame — `Wifi/`

[![Volver al Repositorio](https://img.shields.io/badge/⬅%20TMR-README_Principal-152238?style=flat-square)](../README.md)
![Protocolo](https://img.shields.io/badge/MQTT-paho--mqtt_%3A1883-660066?style=flat-square)
![UI](https://img.shields.io/badge/GUI-PyQt5_%2B_Pygame-3776AB?style=flat-square)
![Visión](https://img.shields.io/badge/Calibración-OpenCV_HSV_Webcam-5C3EE8?style=flat-square&logo=opencv&logoColor=white)

Cliente Python de estación base para recepción de telemetría por **MQTT** (`1883`), visualización de trayectoria 2D en **Pygame**, dashboard de 3 pestañas en **PyQt5** (Trayectoria, Mapa Topográfico de calor por `pitch` y Tablas de Datos) y herramienta de calibración HSV con cámara estándar (`cv.VideoCapture(0)`).

---

## 🏗️ Arquitectura y Flujo de Datos

```mermaid
flowchart LR
    subgraph BRK["📡 Broker MQTT (:1883)"]
        M["Tópicos rover/*"]
    end

    subgraph WIFI["💻 Wifi/ (Estación Python)"]
        RCV["receiver.py (Receiver)\nClient: HMI_Base_Station · Watchdog 2.0 s"]
        MAP["map.py (RoverMap · Pygame)\n1200x1000 · 50 px/m · deque 5000"]
        HMI["HMI/HMI.py (MiRoverGUI · PyQt5 10 Hz)\nqt_HMI_DISENO.py (3 Pestañas)"]
        CAL["calibracion.py\nWebcam CAM_INDEX=0 · ROI 80x80"]
        CFG["config/colors.json\nRangos HSV (red, blue, green)"]
    end

    M -->|"rover/odometry, sensors, telemetry, status"| RCV
    RCV -->|"rover/commands {action: reset_pose}"| M
    RCV --> MAP
    RCV --> HMI
    CAL -->|"Escritura atómica JSON"| CFG
```

---

## 📂 Archivos del Subsistema

| Archivo | Rol Técnico |
| :--- | :--- |
| **[`receiver.py`](receiver.py)** | Clase `Receiver` (`paho-mqtt` v2, `client_id="HMI_Base_Station"`, puerto `1883`, `keepalive=60`). Se suscribe a `rover/odometry`, `rover/sensors`, `rover/telemetry` (`qos=0`) y `rover/status` (`qos=1`), mantiene watchdog `is_stale` (`_timeout_threshold = 2.0 s`) y expone `reset_rover_pose()`. |
| **[`main.py`](main.py)** | Punto de entrada CLI para el visualizador Pygame (`DEFAULT_IP = "172.32.237.112"`, configurable por `sys.argv[1]`). |
| **[`map.py`](map.py)** | Clase `RoverMap` sobre Pygame (`1200×1000`, `scale = 50.0 px/m`, `fps = 60`, historial `deque(maxlen=5000)`). Dibuja cuadrícula métrica cada `1 m`, trayectoria verde, triángulo rojo orientado a `theta` y HUD con indicador `SEÑAL: OK` / `⚠ SIN SEÑAL`. |
| **[`HMI/HMI.py`](HMI/HMI.py)** | Ventana principal `MiRoverGUI` (`QMainWindow`, refresco `QTimer` cada `100 ms` / `10 Hz`, conecta por defecto a `localhost:1883`). Implementa `MapaNativoWidget` (trayectoria filtrada con paso mínimo `> 0.05 m`) y `MapaTopograficoWidget` (heatmap de `pitch` acotado a `[-40°, +40°]` con barra gradiente verde-amarillo-rojo). |
| **[`HMI/qt_HMI_DISENO.py`](HMI/qt_HMI_DISENO.py)** | Interfaz generada por `pyuic5` (`PyQt5 5.15.11`) desde `def_HMI.ui` (`800×600`, 3 pestañas: `Trayectoria`, `Topografia`, `Datos` con `tableWidget`, `tableWidget_2`, `tableWidget_3` y campos `Accion del Brazo` / `START/STOP`). |
| **[`calibracion.py`](calibracion.py)** | Calibrador HSV con cámara estándar (`CAM_INDEX = 0`, ROI `80×80 px`, `15` frames por captura, tolerancias `TOL_H=40, TOL_S=40, TOL_V=40` y cálculo por mediana con wrap-around en Hue). |
| **[`config/colors.json`](config/colors.json)** | Archivo de calibración HSV formato v1 generado por `calibracion.py` (`red` con 2 intervalos por wrap-around `[0..47]` y `[146..179]`, `blue` `[61..141]`, `green` `[5..85]`). |

---

## 📡 Suscripciones MQTT y Compatibilidad de Esquemas

| Tópico MQTT | QoS | Campos leídos por `Wifi/receiver.py` | Observación respecto a `jetson/server.py` |
| :--- | :---: | :--- | :--- |
| **`rover/odometry`** | `0` | `x`, `y`, `theta`, `v`, `omega` | Compatible directo con `jetson/server.py`. |
| **`rover/sensors`** | `0` | `payload["rover_sensors"].{pitch, heading, terrain}` | En `jetson/server.py`, `connect.py` anida bajo `rover_sensors.sensores.{pitch, heading, velocity, terrain_text, peso}` (desenvuelto en [`HMI/rover_mct/server.js`](../HMI/README.md)). |
| **`rover/telemetry`** | `0` | `payload["rover_state"].peso` | En `jetson/server.py`, `rover_state` contiene `left_side`/`right_side` (RPM y m/s) y `peso` viaja dentro de `rover/sensors`. |
| **`rover/status`** | `1` | Texto plano (`"offline"` activa `is_stale = True`) | Compatible con el Last Will de `jetson/server.py`. |
| **`rover/commands`** *(pub)* | `1` | `{"action": "reset_pose"}` (desde `reset_rover_pose()`) | Compatible con `jetson/server.py`. |

> [!IMPORTANT]
> **Notas técnicas observadas en el código fuente:**
> - En `Wifi/main.py`, `receiver = Receiver(jetson_ip).start()` asigna `None` porque `Receiver.start()` no retorna `self`; en cambio `Wifi/HMI/HMI.py` instancia primero `Receiver(...)` y luego llama `self.receiver.start()`.
> - En `Wifi/map.py`, la tecla `R` invoca `self.receiver.reset_pose()`, mientras que el método definido en `Wifi/receiver.py` se llama `reset_rover_pose()`.
> - La interfaz web activa de producción es [`../HMI/README.md`](../HMI/README.md) (`HMI/rover_mct/`).

---

## 🎨 Calibración HSV (`calibracion.py` y `config/colors.json`)

- **Controles de teclado:** `W/A/S/D` o flechas (`MOVE_STEP = 10 px`) para mover el ROI `80×80`, `c` capturar `15` frames, `r` reiniciar muestras del color actual, `n` calcular mediana HSV y pasar al siguiente color (`red` → `blue` → `green`), `ESC` salir y guardar atómicamente en `config/colors.json`.
- **Esquema `config/colors.json`:**
  ```json
  {
    "red": [ {"lower": [0, 77, 207], "upper": [47, 157, 255]}, {"lower": [146, 77, 207], "upper": [179, 157, 255]} ],
    "blue": { "lower": [61, 122, 133], "upper": [141, 202, 213] },
    "green": { "lower": [5, 53, 187], "upper": [85, 133, 255] }
  }
  ```

---

## ▶️ Dependencias y Comandos de Ejecución

### Dependencias
- **Comunes:** `paho-mqtt`, `pygame`, `opencv-python`, `numpy`
- **Para `Wifi/HMI/HMI.py`:** `PyQt5` *(nota: [`../requirements.txt`](../requirements.txt) incluye `PyQt6==6.11.0`, mientras que `qt_HMI_DISENO.py` y `HMI.py` importan `PyQt5`)*.

### Comandos Exactos
```bash
# 1. Lanzar HMI PyQt5 (conecta a localhost:1883)
cd Wifi/HMI
python HMI.py

# 2. Calibrar colores HSV con cámara USB estándar (CAM_INDEX = 0)
cd Wifi
python calibracion.py

# 3. Lanzar visualizador Pygame (ver nota sobre Receiver.start() en main.py)
cd Wifi
python main.py 172.32.237.112
```

---

## 🔗 Navegación Relacionada
- **Estación Web NASA OpenMCT (HMI Principal):** [`../HMI/README.md`](../HMI/README.md)
- **Nodo Jetson Orin Nano y Calibración ZED:** [`../jetson/README.md`](../jetson/README.md)
- **Mapeo 2D Directo por Serial:** [`../Mapa%202D/README.md`](../Mapa%202D/README.md)
