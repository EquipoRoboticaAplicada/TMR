# 🚀 Estación de Telemetría y Control NASA OpenMCT — `HMI/`

[![Volver al Repositorio](https://img.shields.io/badge/⬅%20TMR-README_Principal-152238?style=flat-square)](../README.md)
![OpenMCT](https://img.shields.io/badge/UI-NASA_OpenMCT_4.3.0--rc1-0B3D91?style=flat-square&logo=nasa&logoColor=white)
![Node.js](https://img.shields.io/badge/Backend-Node.js_%2B_Express_5_%2B_WS-339933?style=flat-square&logo=node.js&logoColor=white)
![MQTT](https://img.shields.io/badge/Broker-Aedes_MQTT_%3A1883-660066?style=flat-square)

Estación base web en tiempo real implementada en [`rover_mct/`](rover_mct/) sobre **NASA OpenMCT**, **Node.js/Express**, **WebSockets (`ws`)** y un broker **MQTT** embebido (**Aedes**). Recibe la telemetría publicada por la Jetson Orin Nano (`rover/odometry`, `rover/sensors`, `rover/telemetry`, `rover/status`), la retransmite por WebSocket hacia el navegador y permite reiniciar la odometría y ruta autónoma mediante `POST /api/reset-pose`.

---

## 🏗️ Arquitectura y Flujo de Datos

```mermaid
flowchart LR
    subgraph JET["🧠 Jetson Orin Nano"]
        JSRV["jetson/server.py\nClient: Jetson_Rover (10 Hz)"]
    end

    subgraph MCT["💻 Estación Base (HMI/rover_mct/)"]
        BRK["broker.js (Aedes ESM)\nMQTT TCP :1883"]
        SRV["server.js (Express + ws)\nHTTP :8080 · Client: HMI_rover_mct_*"]
        DICT["dictionary.json\nNamespace: rover.spacecraft"]
        LAY["public/Centro de Control.json\npublic/Vista RPM.json"]
        UI["public/index.html (NASA OpenMCT)\nPlano 2D Canvas + Gráficas + Reset Pose"]
    end

    JSRV <-->|"MQTT :1883\nodometry, sensors, telemetry, status, commands"| BRK
    BRK <-->|"MQTT :1883"| SRV
    SRV -->|"WebSocket ws://host:8080\n{id, value, utc}"| UI
    UI -->|"POST /api/reset-pose\nGET /api/status"| SRV
    DICT --> UI
    LAY --> UI
```

---

## 📂 Archivos del Subsistema (`HMI/rover_mct/`)

| Archivo | Rol Técnico |
| :--- | :--- |
| **[`rover_mct/broker.js`](rover_mct/broker.js)** | Broker MQTT TCP local basado en `aedes@^1.1.1` (importación dinámica ESM desde CommonJS). Escucha en `0.0.0.0:1883` (configurable con `MQTT_PORT`) y registra conexiones, desconexiones, errores y publicaciones no `$SYS`. |
| **[`rover_mct/server.js`](rover_mct/server.js)** | Servidor HTTP (`Express 5`) + `WebSocketServer` en puerto `8080` y cliente MQTT (`HMI_rover_mct_<hex>`). Desenvuelve las estructuras anidadas de `jetson/server.py` (`getSensorBlock()`, `getRoverState()`), sanea valores numéricos preservando el `0` real y expone `/api/reset-pose` y `/api/status`. |
| **[`rover_mct/dictionary.json`](rover_mct/dictionary.json)** | Diccionario de telemetría OpenMCT (`rover.spacecraft:rover`, `"Misión Lunar Rover"`) con **15 canales** (Mapa 2D, pose, velocidades, pitch, heading, peso y 6 RPM de motores). |
| **[`rover_mct/public/index.html`](rover_mct/public/index.html)** | Frontend NASA OpenMCT (`DarkmatterTheme`, `LocalStorage`, `MyItems`, `UTCTimeSystem`). Registra el tipo personalizado `rover.trajectory` y el proveedor de vista `"Plano 2D"` (`priority: 1000`, Canvas `700×600`, `35 px/m`, estela de hasta `1000` puntos), además de la burbuja flotante de estado y botón `⟲ Reset Pose`. |
| **[`rover_mct/public/Centro de Control.json`](rover_mct/public/Centro%20de%20Control.json)** | Layout `flexible-layout` precargado en el árbol como `"🚀 Centro de Control Rover"`: combina el Mapa 2D (`70%`), `vel_v` (`30%`) y los 6 canales de RPM (`rpm_m_izq1..3`, `rpm_m_der1..3`). |
| **[`rover_mct/public/Vista RPM.json`](rover_mct/public/Vista%20RPM.json)** | Layout `flexible-layout` precargado como `"📊 Vista RPM"` con los 6 motores divididos en columna izquierda y derecha. |
| **[`rover_mct/public/layout-6-motores.json`](rover_mct/public/layout-6-motores.json)** | Panel `telemetry.panel` (`stacked-plot`) para importar manualmente desde OpenMCT (`My Items -> Import`) y ver las 6 RPM con signo en una sola gráfica apilada. |
| **[`rover_mct/check_net.sh`](rover_mct/check_net.sh)** | Script Bash de diagnóstico pre-vuelo (solo lectura): valida IP local, `ping`, apertura TCP del puerto MQTT (`nc` o `/dev/tcp`), `GET /api/status`, `GET /dictionary.json` y captura 5 mensajes de `rover/#`. |
| **[`rover_mct/package.json`](rover_mct/package.json)** | Manifiesto npm con scripts (`broker`, `hmi`, `hmi:remote`, `dev`) y dependencias exactas. |

---

## 📡 Puertos, Endpoints HTTP y Tópicos MQTT

### Puertos de Red
| Servicio | Archivo | Puerto por Defecto | Configuración Alternativa |
| :--- | :--- | :---: | :--- |
| **Broker MQTT (Aedes)** | `broker.js` | `1883` | Variable de entorno `MQTT_PORT` |
| **HMI Web + WebSocket** | `server.js` | `8080` | `node server.js [mqtt_url] [http_port]` o env `HMI_PORT` |
| **Cliente MQTT destino** | `server.js` | `mqtt://127.0.0.1:1883` | `argv[2]` o env `MQTT_BROKER` |

### Endpoints HTTP (`server.js`)
| Ruta | Método | Función |
| :--- | :---: | :--- |
| `/` | `GET` | Sirve `public/index.html` (interfaz OpenMCT). |
| `/dictionary.json` | `GET` | Sirve el esquema de mediciones `dictionary.json`. |
| `/api/status` | `GET` | Devuelve JSON `{ "broker_url", "mqtt_connected", "ws_clients", "topics_seen" }`. |
| `/api/reset-pose` | `POST` | Publica `{"action": "reset_pose"}` en `rover/commands` con `qos: 1`. |

### Mapeo MQTT → Claves OpenMCT (`dictionary.json`)

| Tópico MQTT | QoS | Extracción en `server.js` | Claves OpenMCT (`rover.spacecraft:*`) y Unidades |
| :--- | :---: | :--- | :--- |
| **`rover/odometry`** | `0` | `payload.{x, y, theta, v, omega}` | `pos_x` (`metros`), `pos_y` (`metros`), `pos_theta` (`radianes`), `vel_v` (`m/s`), `vel_omega` (`rad/s`) |
| **`rover/sensors`** | `0` | `getSensorBlock(payload)` (`payload.rover_sensors.sensores \|\| payload.rover_sensors \|\| payload`) | `pitch` (`grados`), `heading` (`grados`), `peso` (`kilogramos`) |
| **`rover/telemetry`** | `0` | `getRoverState(payload).{left_side,right_side}.motors[0..2].rpm` | `rpm_m_izq1..3` (`RPM`), `rpm_m_der1..3` (`RPM`) |
| **`rover/status`** | `1` | Log en consola del servidor | — |
| **`rover/commands/response`** | `1` | Log en consola del servidor | — |
| **`rover/commands`** *(pub)* | `1` | `{"action": "reset_pose"}` desde `/api/reset-pose` | — |

> [!TIP]
> El WebSocket emite a todos los clientes conectados paquetes JSON individuales `{ "id": "<key>", "value": <number>, "utc": <epoch_ms> }`. El campo compuesto `rover_trajectory` consume `pos_x`, `pos_y` y `pos_theta` para dibujar la trayectoria y orientación del chasis en tiempo real.

---

## ▶️ Dependencias y Comandos Exactos de Ejecución

### Dependencias (`HMI/rover_mct/package.json`)
- **Node.js** + **npm**
- Paquetes Node: `aedes@^1.1.1`, `express@^5.2.1`, `mqtt@^5.15.1`, `openmct@^4.3.0-rc1`, `ws@^8.21.0`

### Arranque y Verificación
```bash
cd HMI/rover_mct

# Instalar dependencias Node (primera vez)
npm install

# Terminal 1: Iniciar broker MQTT local en :1883
npm run broker

# Terminal 2: Iniciar servidor OpenMCT en :8080 conectado al broker local
npm run hmi

# Alternativas:
npm run hmi:remote                       # Conecta a mqtt://172.32.149.2:1883
node server.js mqtt://172.32.166.50:1883 8080

# Verificación pre-vuelo en Linux/macOS (IP del broker, puerto MQTT, puerto HMI)
chmod +x check_net.sh
./check_net.sh 172.32.149.2 1883 8080
```
Una vez iniciado, abre en el navegador `http://localhost:8080` (o `http://<IP_ESTACION>:8080`).

---

## 🔗 Navegación Relacionada
- **Publicador MQTT a Bordo (`jetson/server.py`):** [`../jetson/README.md`](../jetson/README.md)
- **Cliente PyQt Alternativo (`Wifi/HMI/`):** [`../Wifi/README.md`](../Wifi/README.md)
- **Visualizador 2D Directo por Serial:** [`../Mapa%202D/README.md`](../Mapa%202D/README.md)
