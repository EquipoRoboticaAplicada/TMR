# 🗺️ Mapeo 2D de Trayectoria y Odometría Directa — `Mapa 2D/`

[![Volver al Repositorio](https://img.shields.io/badge/⬅%20TMR-README_Principal-152238?style=flat-square)](../README.md)
![Serial](https://img.shields.io/badge/Serial-USB_115200_baud-FF7F00?style=flat-square)
![UI](https://img.shields.io/badge/Render-Pygame_2D_(60_FPS)-3776AB?style=flat-square)

Módulo independiente de odometría diferencial y visualización 2D en tiempo real que conecta los dos ESP32 de tracción (**`ESP_L`** y **`ESP_R`**) **directamente a la laptop/PC por puerto serial USB**, sin necesidad de Raspberry Pi, Jetson Orin Nano ni broker MQTT.

---

## 🏗️ Arquitectura y Flujo de Datos

```mermaid
flowchart LR
    subgraph MCU["⚡ Tracción ESP32 (USB Serial 115200 baud)"]
        ESPL["ESP_L (Lado Izquierdo)"]
        ESPR["ESP_R (Lado Derecho)"]
    end

    subgraph MAPA["🗺️ Mapa 2D/ (PC / Laptop)"]
        ODO["odo_no_rasp.py (RoverOdometry)\nHilos Serial L/R · Modelo Diferencial L = 0.80 m"]
        VIZ["mapeo_trayectoria.py (RoverMap · Pygame)\n1200x1000 · 50 px/m · 60 FPS · HUD + Tecla R"]
    end

    ESPL -->|"ESP_L,seq,dt_ms,ticks0,v0,..."| ODO
    ESPR -->|"ESP_R,seq,dt_ms,ticks0,v0,..."| ODO
    ODO -->|"pose (x, y, theta) · velocity (v, omega)"| VIZ
    VIZ -->|"Tecla R: reset_pose()"| ODO
```

---

## 📂 Archivos del Subsistema

| Archivo | Rol Técnico |
| :--- | :--- |
| **[`odo_no_rasp.py`](odo_no_rasp.py)** | Clase `RoverOdometry` (`BAUDRATE = 115200`, `track_width_m = 0.80 m`). Escanea puertos (`COM*` en Windows; `/dev/ttyUSB*` y `/dev/ttyACM*` en Linux) con un handshake de `3.0 s` por puerto (`timeout = 0.1 s`), abre hilos daemon por lado y calcula `(x, y, theta)` en `_update_pose()`. |
| **[`mapeo_trayectoria.py`](mapeo_trayectoria.py)** | Clase `RoverMap` (`width = 1200`, `height = 1000`, `scale = 50.0 px/m`, `fps = 60`). Dibuja cuadrícula cada `1 m`, ejes cartesianos de origen, estela verde, triángulo rojo del rover (`0.3 m`) orientado hacia `theta` y HUD en consola gráfica. Presionar **`R`** ejecuta `reset_pose()` y limpia la estela. |

---

## 🔌 Protocolo Serial y Modelo Cinemático (`odo_no_rasp.py`)

### Trama Esperada (`_parse_esp_line`, `115200 baud`)
El parser espera **9 campos** separados por coma con las lecturas de los 3 motores por lado:
```text
ESP_L,<seq>,<dt_ms>,<ticks0>,<v0>,<ticks1>,<v1>,<ticks2>,<v2>
ESP_R,<seq>,<dt_ms>,<ticks0>,<v0>,<ticks1>,<v1>,<ticks2>,<v2>
```
- Asimismo, `send_command(left_dir, left_rpm, right_dir, right_rpm)` envía dos líneas por lado: dirección (`D0`/`D1`) y magnitud (`S<valor>`).

> [!NOTE]
> Este formato de 9 campos con `dt_ms` y `ticks` (y envío separado `D0/D1` + `S<valor>`) corresponde al protocolo de la rama `main` (`motores_der` / `motores_izq`). En `jetson_mqtt_test`, [`jetson/connect.py`](../jetson/README.md) y [`motores/der/der.ino`](../motores/README.md) migraron a tramas de 4–8 campos (`ESP_L/R,seq,rpm0,v0,...`) y comandos `S<valor>` con signo.

### Modelo de Odometría Diferencial
Toma las velocidades lineales del motor delantero de cada lado (`motors[0]["m/s"]` como `v_l` y `v_r`, con trocha `L = 0.80 m`):
- `v = (v_l + v_r) / 2.0` `[m/s]`
- `omega = (v_r - v_l) / L` `[rad/s]`
- `x += v * cos(theta) * dt`, `y += v * sin(theta) * dt`, `theta += omega * dt`

---

## ▶️ Dependencias y Comandos Exactos de Ejecución

### Dependencias
- **Python 3.10+**
- `pyserial` (`serial`, `serial.tools.list_ports` — presente en [`../requirements.txt`](../requirements.txt))
- `pygame`

### Comando de Arranque
```bash
cd "Mapa 2D"
python mapeo_trayectoria.py
```
Al iniciar, conecta los ESP32 por USB (~`3 s` de detección por puerto) y abre la ventana `"Trayectoria del ROVER"` (`R` reinicia la pose a `(0, 0, 0)`).

---

## 🔗 Navegación Relacionada
- **Odometría a Bordo en Jetson (`jetson/odo.py`):** [`../jetson/README.md`](../jetson/README.md)
- **Firmwares de Tracción (`motores/`):** [`../motores/README.md`](../motores/README.md)
- **Visualizadores Remotos por MQTT:** [`../HMI/README.md`](../HMI/README.md) · [`../Wifi/README.md`](../Wifi/README.md)
