# Omnirover (SAOAH) — Proyecto de Control

![Omnirover](Rover_Pic.jpeg)

## 1. Descripción general

Omnirover (SAOAH) es un rover omnidireccional de cuatro ruedas mecanum. Su objetivo es **seguir de forma autónoma a una persona que porta un AprilTag** y **navegar a puntos y trayectorias predefinidos** apoyándose en su propia odometría.

Capacidades clave:

- **Tracción omnidireccional:** cuatro motores DC con encoder de cuadratura y driver DRV8871, cada uno con su lazo PID de velocidad.
- **Odometría:** cinemática mecanum más el rumbo de un IMU BNO08x para estimar la pose (x, y, θ).
- **Visión:** detección y seguimiento de AprilTags (familia tag25h9) con OpenCV.
- **Control de movimiento:** seguimiento por cámara, navegación a *landmarks* y trayectorias (cuadrado y círculo) por retroalimentación del error.
- **Supervisión:** dashboard web en tiempo real servido por la propia ESP32, con enlace ESP-NOW opcional hacia una placa base.
- **Seguridad:** los setpoints de rueda vuelven a cero si la Raspberry Pi deja de enviar comandos durante más de 500 ms o reporta `STOP`/`IDLE`, y el firmware no mueve los motores si no detecta el IMU.

## 2. Arquitectura del sistema

El control se reparte entre dos computadoras unidas por UART (115200 baud, mensajes JSON de una línea, protocolo `SAOAH_UART_V2`):

| | Raspberry Pi 4 (alto nivel) | ESP32 (bajo nivel) |
|---|---|---|
| Responsabilidad | Visión, seguimiento y control de movimiento | Lectura de encoders, PID de motores, odometría y comunicación |
| Frecuencia | Lazo de control a ~30 Hz | PID de velocidad a 50 Hz, PWM a 20 kHz |
| Recibe | Imagen de la cámara y pose del rover (`POSE`) | Velocidad deseada de cada rueda (`TEL`) |
| Entrega | Velocidad de las cuatro ruedas en rad/s | PWM a los drivers, pose y telemetría |

Flujo de trabajo:

1. El usuario elige el modo y pulsa START o IDLE en el dashboard. La ESP32 envía `MODE` a la Raspberry Pi, espera su `READY` y entonces transmite `START`; `IDLE` detiene el movimiento.
2. La Raspberry Pi calcula la velocidad del chasis (avance, lateral y giro), la convierte a velocidades de rueda con la cinemática mecanum y las envía en cada `TEL`.
3. La ESP32 cierra el lazo de velocidad de cada rueda, integra la odometría y devuelve `POSE`: x, y en metros y θ en radianes (θ = 0 apunta a +Y y crece en sentido horario).

```mermaid
flowchart LR
    GUI["Navegador<br/>dashboard"]
    CAM["Cámara USB"]
    MOT["4 motores<br/>DRV8871"]
    ENC["4 encoders"]
    IMU["IMU BNO08x"]

    subgraph PI["Raspberry Pi 4 · alto nivel"]
        VIS["Visión AprilTag"]
        CTRL["Control de movimiento<br/>follow_controller.py"]
        VIS --> CTRL
    end

    subgraph ESP["ESP32 · bajo nivel"]
        WEB["Dashboard y telemetría<br/>web_server · telemetry"]
        UART["Enlace UART<br/>cam"]
        PID["PID de velocidad x4<br/>motors · pid"]
        ODO["Odometría<br/>odometry · imu"]
        WEB -->|"modo · START · IDLE"| UART
        UART -->|"setpoints"| PID
        ODO -->|"pose"| UART
    end

    CAM --> VIS
    CTRL -->|"TEL: ruedas en rad/s"| UART
    UART -->|"MODE · START · IDLE · POSE"| CTRL
    PID -->|"PWM"| MOT
    ENC --> PID
    ENC --> ODO
    IMU --> ODO
    GUI <-->|"WiFi"| WEB
```

## 3. Estructura del repositorio

```text
.
├── Modelo_Omnirover.slx          # Modelo de Simulink: PIDs de rueda y cinemática mecanum
├── Rover_Pic.jpeg                # Foto del rover
├── firmware-esp32/Omnirover/     # Firmware de bajo nivel (PlatformIO, framework Arduino)
│   ├── DOCUMENTACION_ESP32.md    # Documentación técnica completa del firmware
│   ├── include/                  # Mapa de pines y configuración de red
│   └── src/                      # main.cpp y un módulo por carpeta, cada uno con su README
└── firmware-raspberrypi4/        # Scripts de alto nivel (Python) y servicio systemd
```

### Firmware ESP32 — [`firmware-esp32/Omnirover/`](firmware-esp32/Omnirover/)

Visión de conjunto (tareas, protocolo, frecuencias y ganancias): [DOCUMENTACION_ESP32.md](firmware-esp32/Omnirover/DOCUMENTACION_ESP32.md).

| Módulo | Función | Detalle |
|---|---|---|
| `src/main.cpp` | Arranque seguro y lazo principal que coordina los módulos | [código](firmware-esp32/Omnirover/src/main.cpp) |
| `src/cam/` | Enlace UART con la Raspberry Pi y vigilancia de comandos | [README](firmware-esp32/Omnirover/src/cam/README.md) |
| `src/control/` | Estado compartido: modo, landmark y START/IDLE | [README](firmware-esp32/Omnirover/src/control/README.md) |
| `src/espnow_link/` | Enlace ESP-NOW entre el rover y una placa base | [README](firmware-esp32/Omnirover/src/espnow_link/README.md) |
| `src/imu/` | IMU BNO08x: rumbo, acelerómetro y giroscopio | [README](firmware-esp32/Omnirover/src/imu/README.md) |
| `src/motors/` | Drivers DRV8871, encoders y lazo de velocidad por rueda | [README](firmware-esp32/Omnirover/src/motors/README.md) |
| `src/odometry/` | Odometría mecanum: de pulsos de encoder a posición | [README](firmware-esp32/Omnirover/src/odometry/README.md) |
| `src/pid/` | Controlador PID discreto con anti-windup | [README](firmware-esp32/Omnirover/src/pid/README.md) |
| `src/telemetry/` | Estado compartido entre tareas y su JSON para el dashboard | [README](firmware-esp32/Omnirover/src/telemetry/README.md) |
| `src/web_server/` | Punto de acceso WiFi, dashboard web y control HTTP | [README](firmware-esp32/Omnirover/src/web_server/README.md) |
| `include/` | Mapa de GPIO y configuración de WiFi, ESP-NOW y perfil de enlace | [pins.h](firmware-esp32/Omnirover/include/pins.h) · [net_config.h](firmware-esp32/Omnirover/include/net_config.h) |

Si un README de módulo y el código no coinciden en algún valor, manda el código (ver la nota inicial de `DOCUMENTACION_ESP32.md`).

### Raspberry Pi 4 — [`firmware-raspberrypi4/`](firmware-raspberrypi4/)

Esta carpeta no tiene README propio; la referencia es el código y la ayuda de `--help`.

| Archivo | Función |
|---|---|
| [`follow_controller.py`](firmware-raspberrypi4/follow_controller.py) | Control de alto nivel (CAMERA, LANDMARK y trayectorias), cinemática mecanum y enlace UART con la ESP32 |
| [`generar_tags.py`](firmware-raspberrypi4/generar_tags.py) | Genera los AprilTags imprimibles (PNG) |
| [`saoah-rover.service`](firmware-raspberrypi4/saoah-rover.service) | Servicio systemd para arrancar el controlador al encender la Pi, sin monitor |

`follow_controller.py` importa el módulo de visión `vision_tracker.py` (cámara y AprilTag), que debe estar junto al script y no está incluido en esta carpeta. También admite un `config.py` opcional para sobrescribir ganancias y signos.

## 4. Modos de operación

El modo se elige desde el dashboard (o con `--mode` y el teclado al ejecutar el controlador en la Pi):

| Modo | Qué hace |
|---|---|
| **CAMERA** | Sigue al AprilTag objetivo: regula la distancia con el tamaño aparente del tag y lo mantiene centrado con desplazamiento lateral y giro. Un tag de STOP detiene el rover. |
| **LANDMARK** | Lleva al rover a uno de cinco puntos fijos del mapa (`CENTER`, `TOP_RIGHT`, `TOP_LEFT`, `DOWN_RIGHT`, `DOWN_LEFT`) usando la pose de odometría. |
| **Trayectorias** | `SQUARE` y `CIRCLE`, dentro de LANDMARK: recorre una sola vez un cuadrado o un círculo relativos a la pose inicial y se detiene. |
| **IDLE** | Motores detenidos, a la espera de un nuevo modo. |

Otras funcionalidades:

- **Simulación sin hardware** (`--sim`): el controlador integra un modelo cinemático ideal del rover para probar LANDMARK y las trayectorias sin ESP32 ni cámara.
- **Pruebas y calibración:** `--kin-test` verifica los signos de la cinemática contra la odometría, `--calibrate` mide el ancho de referencia del tag y `--dry-run` calcula pero envía las ruedas en cero.
- **Perfiles de enlace de la ESP32** (`ROVER_LINK_MODE`): una sola placa con dashboard, o rover más placa base por ESP-NOW. Ver [espnow_link](firmware-esp32/Omnirover/src/espnow_link/README.md).
- **Modelo de Simulink** (`Modelo_Omnirover.slx`, MATLAB R2026b): simula los cuatro lazos PID de velocidad y el modelo cinemático del rover con referencias de escalón, senoidal y de trayectoria cuadrada.

## 5. Inicio rápido

**Requisitos**

- Hardware: ESP32 DevKit (placa `mhetesp32devkit` en PlatformIO), cuatro motores DC con encoder y driver DRV8871, ruedas mecanum, IMU BNO08x, Raspberry Pi 4 con cámara USB y batería LiPo. El cableado está en [pins.h](firmware-esp32/Omnirover/include/pins.h) y en el README de [cam](firmware-esp32/Omnirover/src/cam/README.md) (UART entre la Pi y la ESP32).
- Software: PlatformIO para el firmware; en la Raspberry Pi, Python 3 con OpenCV (módulo `aruco`) y pyserial. MATLAB/Simulink solo hace falta para abrir el modelo.

**1. Grabar la ESP32**

```bash
cd firmware-esp32/Omnirover
pio run -t upload      # compila y graba el perfil por defecto (una sola placa con dashboard)
pio device monitor     # 115200 baud; al terminar el arranque aparece "[boot] SAOAH_UART_V2 ready ..."
```

Enciende el rover quieto: el rumbo cero se toma al arrancar y los motores permanecen detenidos 2 s.

**2. Abrir el dashboard**

Conéctate a la red WiFi `Omnirover` (la contraseña está en [net_config.h](firmware-esp32/Omnirover/include/net_config.h)) y abre `http://192.168.4.1`, la IP por defecto del punto de acceso de la ESP32. Elige el modo y pulsa START; IDLE detiene el rover.

**3. Arrancar la Raspberry Pi**

```bash
sudo apt install python3-opencv python3-serial
cd firmware-raspberrypi4
python3 generar_tags.py                    # genera los PNG de los AprilTags para imprimir
python3 follow_controller.py --calibrate   # una vez, con el tag a 0.6 m de la cámara
python3 follow_controller.py               # espera MODE y START desde el dashboard
```

Para que arranque sola al encender, instala [`saoah-rover.service`](firmware-raspberrypi4/saoah-rover.service) en `/etc/systemd/system/` (ajusta usuario y rutas) y habilítalo con `sudo systemctl enable --now saoah-rover`.

**4. Probar sin hardware**

```bash
python3 follow_controller.py --sim --no-camera --port none --mode LANDMARK --landmark SQUARE
```

La configuración detallada (cableado, protocolo, ganancias, perfiles ESP-NOW) está en los README de cada módulo y en [DOCUMENTACION_ESP32.md](firmware-esp32/Omnirover/DOCUMENTACION_ESP32.md).
