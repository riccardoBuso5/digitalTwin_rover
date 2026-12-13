# Rover Digital Twin — ROS 2, Gazebo Harmonic & ESP32

Architettura **Hardware-in-the-Loop (HIL) / Digital Twin** per un rover autonomo a 4 ruote a cinematica differenziale. Il progetto collega una simulazione fisica in **ROS 2 / Gazebo Harmonic** a un microcontrollore **ESP32** programmato in **C puro (ESP-IDF)**, eseguibile senza modifiche al firmware sia in emulazione tramite **Wokwi** sia su hardware reale (via **USB** o **Wi-Fi UDP**) con doppio driver motore **L298N**.

---

## Indice
1. [Architettura del Sistema](#architettura-del-sistema)
2. [Struttura del Repository](#struttura-del-repository)
3. [Mappatura Pin Hardware (ESP32 ↔ 2× L298N / Wokwi)](#mappatura-pin-hardware-esp32--2-l298n--wokwi)
4. [Sicurezza e Funzionalità Embedded](#sicurezza-e-funzionalità-embedded)
5. [Prerequisiti](#prerequisiti)
6. [Configurazione Wi-Fi (Credenziali Locali)](#configurazione-wi-fi-credenziali-locali)
7. [Guida all'Avvio (Wokwi, USB e Wi-Fi)](#guida-allavvio-wokwi-usb-e-wi-fi)

---

## Architettura del Sistema

Il flusso dati in tempo reale segue quattro stadi:

1. **Ambiente Fisico (`Gazebo Harmonic`)**: simula il rover in `arena.sdf` con due sensori LiDAR (`/front_sensor/scan` e `/rear_sensor/scan`) e attuazione differenziale (`gz-sim-diff-drive-system`).
2. **Navigazione Autonoma (`rover_controller.cpp`)**: nodo ROS 2 in C++ che elabora le scansioni LiDAR tramite un algoritmo **Braitenberg** longitudinale per l'evitamento ostacoli, pubblicando comandi di velocità su `/cmd_vel` (`geometry_msgs/msg/Twist`).
3. **Bridge Multi-Trasporto (`wokwi_bridge.py`)**: sottoscrive `/cmd_vel` e i topic LiDAR, inviando pacchetti ASCII nel formato:
   ```text
   <linear_x>,<angular_z>,<obstacle_flag>\n
   ```
   attraverso uno dei tre canali selezionabili da launch file:
   * **Wokwi Simulator**: `rfc2217://localhost:4000`
   * **Cavo USB**: `/dev/ttyUSB0` (`115200 baud`)
   * **Wi-Fi Wireless**: `udp://<IP_ROVER>:4210`
4. **Firmware Embedded Dual-Mode (`main.c` — ESP-IDF)**: ascolta contemporaneamente in modalità non bloccante su `UART0` e su socket `UDP` (porta `4210`), calcola la ripartizione differenziale tra lato sinistro e destro e pilota i 4 canali PWM (`LEDC`) dei due ponti H **L298N** (anteriore e posteriore).

---

## Struttura del Repository

```text
digitalTwin_rover/
├── README.md
├── .gitignore                              # Esclude include/wifi_config.h dal tracciamento Git
├── ros2_ws/                                # Workspace ROS 2 (gestito tramite Pixi)
│   ├── pixi.toml                           # Dipendenze ROS 2, Gazebo Harmonic e Python
│   ├── pixi.lock
│   └── src/
│       └── my_rover/
│           ├── launch/
│           │   └── sim.launch.py           # Avvio Gazebo, bridge ROS-GZ, controller e bridge ESP32
│           ├── scripts/
│           │   └── wokwi_bridge.py         # Nodo bridge (/cmd_vel e /scan -> Wokwi / USB / UDP)
│           ├── src/
│           │   └── rover_controller.cpp    # Controller autonomo Braitenberg in C++
│           ├── urdf/
│           │   └── rover.urdf.xacro        # Modello cinematico, inerzie, LiDAR e diff-drive
│           └── worlds/
│               └── arena.sdf               # Ambiente simulato con ostacoli
└── esp32_digital_twin/                     # Progetto firmware ESP32 (PlatformIO + ESP-IDF + Wokwi)
    └── digital_twin/
        ├── platformio.ini                  # Configurazione build ESP-IDF per esp32dev
        ├── wokwi.toml                      # Configurazione simulatore e porta seriale TCP (4000)
        ├── diagram.json                    # Schema circuitale Wokwi (ESP32 + LED diagnostici)
        ├── include/
        │   ├── wifi_config.example.h       # Template credenziali Wi-Fi (versionato su Git)
        │   └── wifi_config.h               # Credenziali Wi-Fi reali (locale, ignorato da Git)
        └── src/
            └── main.c                      # Firmware C: Dual UART/UDP, 4 PWM, test avvio e failsafe
```

---

## Mappatura Pin Hardware (ESP32 ↔ 2× L298N / Wokwi)

Il firmware pilota due driver **L298N** distinti (asse anteriore e asse posteriore) sincronizzando le ruote dello stesso lato, più il LED onboard come indicatore di stato/ostacolo.

### Driver Motore Anteriore (`ANT`)
| Segnale | Pin ESP32 | Canale PWM | Funzione |
| :--- | :---: | :---: | :--- |
| `ANT_ENA` | `GPIO 5` | `LEDC_CH0` | PWM velocità motore anteriore sinistro |
| `ANT_IN1` | `GPIO 18` | — | Direzione avanti motore anteriore sinistro |
| `ANT_IN2` | `GPIO 19` | — | Direzione indietro motore anteriore sinistro |
| `ANT_IN3` | `GPIO 16` | — | Direzione avanti motore anteriore destro |
| `ANT_IN4` | `GPIO 17` | — | Direzione indietro motore anteriore destro |
| `ANT_ENB` | `GPIO 4` | `LEDC_CH1` | PWM velocità motore anteriore destro |

### Driver Motore Posteriore (`POST`)
| Segnale | Pin ESP32 | Canale PWM | Funzione |
| :--- | :---: | :---: | :--- |
| `POST_ENA` | `GPIO 23` | `LEDC_CH2` | PWM velocità motore posteriore sinistro |
| `POST_IN1` | `GPIO 26` | — | Direzione avanti motore posteriore sinistro |
| `POST_IN2` | `GPIO 25` | — | Direzione indietro motore posteriore sinistro |
| `POST_IN3` | `GPIO 22` | — | Direzione avanti motore posteriore destro |
| `POST_IN4` | `GPIO 21` | — | Direzione indietro motore posteriore destro |
| `POST_ENB` | `GPIO 27` | `LEDC_CH3` | PWM velocità motore posteriore destro |

### Indicatori
| Segnale | Pin ESP32 | Funzione |
| :--- | :---: | :--- |
| `LED_OSTACOLO` | `GPIO 2` (LED Onboard) | Doppio lampeggio a connessione Wi-Fi avvenuta; acceso fisso con ostacolo `< 0.8 m` |

> **Nota elettrica:** Collegare in comune il **GND** della batteria, di entrambi i driver L298N e dell'ESP32.

---

## Sicurezza e Funzionalità Embedded

* **Self-Test all'Avvio (`test_avvio_motori`)**: ad ogni accensione o reset dell'ESP32, i 4 motori eseguono un impulso di verifica (500 ms avanti al 60%, 200 ms pausa di sicurezza, 500 ms indietro al 60%, stop).
* **Watchdog Failsafe (`CMD_TIMEOUT_US = 500 ms`)**: se la comunicazione seriale o Wi-Fi si interrompe (chiusura di ROS 2, perdita di segnale o disconnessione cavo), l'ESP32 azzera automaticamente tutti i canali PWM entro **0,5 secondi** impedendo al rover di proseguire incontrollato.
* **Stop alla chiusura di ROS 2**: alla chiusura del nodo `wokwi_bridge.py` (`Ctrl+C`), viene inviato un pacchetto esplicito di arresto (`0.000,0.000,0\n`).

---

## Prerequisiti

* **Sistema Operativo**: Ubuntu Linux (24.04 / 26.04)
* **Gestore Ambienti ROS 2**: [Pixi](https://pixi.sh/)
* **Editor & Toolchain Embedded**:
  * Visual Studio Code
  * Estensione **PlatformIO IDE** (framework `espidf`)
  * Estensione **Wokwi Simulator**

---

## Configurazione Wi-Fi (Credenziali Locali)

Per evitare di pubblicare dati sensibili su GitHub, le credenziali di rete sono isolate in `esp32_digital_twin/digital_twin/include/wifi_config.h` (escluso tramite `.gitignore`):

1. Duplica il file `include/wifi_config.example.h` rinominandolo in **`include/wifi_config.h`**.
2. Inserisci SSID e password della tua rete Wi-Fi a **2.4 GHz**:
   ```c
   #ifndef WIFI_CONFIG_H
   #define WIFI_CONFIG_H

   #define WIFI_SSID "NOME_TUA_RETE_WIFI"
   #define WIFI_PASS "PASSWORD_TUA_RETE_WIFI"
   #define UDP_PORT  4210

   #endif
   ```
3. *(Nota)* Se `wifi_config.h` non è presente, il firmware compila comunque usando `wifi_config.example.h` e si avvia automaticamente in modalità solo seriale (`UART0`).

---

## Guida all'Avvio (Wokwi, USB e Wi-Fi)

### Passo 1 — Compilazione / Caricamento Firmware ESP32
1. Apri la cartella `esp32_digital_twin/digital_twin` in VS Code.
2. Clicca su **Build (`✓`)** nella barra inferiore di PlatformIO per generare il binario per Wokwi, oppure su **Upload (`→`)** con l'ESP32 collegato via USB per flashare la scheda fisica.
3. *(Solo per modalità Wi-Fi)* Apri il **Serial Monitor** (115200 baud) e premi **RST** sull'ESP32 per leggere l'indirizzo IP assegnato dal router:
   ```text
   I (1842) ROVER_TWIN: Wi-Fi connesso! IP del Rover: 192.168.1.XXX
   ```
   *(Il LED blu onboard effettuerà un doppio lampeggio a conferma).*

---

### Passo 2 — Compilazione Workspace ROS 2 (al primo avvio o dopo modifiche)
```bash
cd ~/Documents/rover_progetto/ros2_ws
pixi install
pixi run bash -c "colcon build --packages-select my_rover --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON"
```

---


### Passo 3 — Avvio del Digital Twin (Scegli la Modalità)

### avviare da dentro la cartella ros_2

#### Modalità A: Simulazione Completa (Gazebo + Wokwi)
1. In VS Code apri `esp32_digital_twin/digital_twin/diagram.json` e premi il pulsante verde **Play (`▶`)** di Wokwi.
2. Nel terminale `ros2_ws` avvia Gazebo e i nodi ROS 2 (default `rfc2217://localhost:4000`):
   ```bash
   pixi run bash -c "source install/setup.bash && ros2 launch my_rover sim.launch.py"
   ```

#### Modalità B: Hardware-in-the-Loop Wireless (Gazebo + Rover Reale via Wi-Fi UDP)
1. Alimenta il rover a batteria (scollegato dal PC) e verifica il doppio lampeggio del LED blu.
2. Avvia Gazebo passando l'indirizzo IP dell'ESP32:
   ```bash
   pixi run bash -c "source install/setup.bash && ros2 launch my_rover sim.launch.py wokwi_url:=udp://192.168.1.XXX:4210"
   ```

#### Modalità C: Hardware-in-the-Loop Cablato (Gazebo + Rover Reale via USB)
1. Collega l'ESP32 al PC tramite cavo USB (chiudendo eventuali Serial Monitor aperti in VS Code).
2. Avvia Gazebo passando la porta seriale fisica:
   ```bash
   pixi run bash -c "source install/setup.bash && ros2 launch my_rover sim.launch.py wokwi_url:=/dev/ttyUSB0"
   ```