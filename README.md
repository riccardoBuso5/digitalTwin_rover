# Rover Digital Twin — ROS 2, Gazebo Harmonic & ESP32

Architettura **Hardware-in-the-Loop (HIL) / Digital Twin** per un rover autonomo a 4 ruote a cinematica differenziale. Il progetto collega una simulazione fisica in **ROS 2 / Gazebo Harmonic** a un microcontrollore **ESP32** programmato in **C puro (ESP-IDF)**, eseguibile senza modifiche al firmware sia in emulazione tramite **Wokwi** sia su hardware reale (via **USB** o **Wi-Fi UDP**) con doppio driver motore **L298N** e supporto all'**override manuale da tastiera**.

---

## Indice

1. [Architettura del Sistema](#architettura-del-sistema)
2. [Struttura del Repository](#struttura-del-repository)
3. [Mappatura Pin Hardware (ESP32 ↔ 2× L298N / Wokwi)](#mappatura-pin-hardware-esp32--2-l298n--wokwi)
4. [Sicurezza e Funzionalità Embedded](#sicurezza-e-funzionalit%C3%A0-embedded)
5. [Prerequisiti](#prerequisiti)
6. [Configurazione Wi-Fi (Credenziali Locali)](#configurazione-wi-fi-credenziali-locali)
7. [Guida all'Avvio (Wokwi, USB, Wi-Fi e Tastiera)](#guida-allavvio-wokwi-usb-wi-fi-e-tastiera)

---

## Architettura del Sistema

Il flusso dati in tempo reale coinvolge cinque componenti principali:

1. **Ambiente Fisico (`Gazebo Harmonic`)**: simula il rover (`3.5 kg` di massa telaio) all'interno dell'arena `8×8 m` (`arena.sdf`), equipaggiato con **3 sensori ad ultrasuoni** (`/us_front/scan`, `/us_left/scan`, `/us_right/scan`), un **sensore IMU** (`/imu`) e attuazione differenziale a 4 ruote (`gz-sim-diff-drive-system`).

2. **Navigazione Autonoma (`rover_controller.cpp`)**: nodo ROS 2 in C++ (`20 Hz`) che implementa un controller reattivo di **Braitenberg** sterzante basato sui 3 ultrasuoni, combinato con la retroazione giroscopica dell'**IMU** (smorzamento dell'imbardata e blocco antiribaltamento oltre $\sim 25^\circ$) e un filtro passa-basso esponenziale (EMA). Pubblica i comandi autonomi sul topic `/cmd_vel_auto` (`geometry_msgs/msg/Twist`).

3. **Override Manuale da Tastiera (`keyboard_override.py`)**: nodo interattivo da terminale (`curses`) che pubblica comandi ad alta priorità su `/cmd_vel_manual` quando l'utente preme i tasti di movimento (`W/A/S/D`, frecce o `Spazio`), restituendo automaticamente il controllo all'algoritmo autonomo al rilascio dei tasti.

4. **Bridge Multi-Trasporto & Arbitro (`wokwi_bridge.py`)**: funge da multiplexer con priorità tra `/cmd_vel_manual` (timeout `400 ms`) e `/cmd_vel_auto`, monitora i 3 sensori ad ultrasuoni e l'IMU  e inoltra il comando attivo sia a Gazebo (`/cmd_vel`) sia all'ESP32 sotto forma di pacchetti ASCII:

   ```text
   <linear_x>,<angular_z>,<obstacle_flag>\n
   ```

   attraverso uno dei tre canali selezionabili da launch file:

   * **Wokwi Simulator**: `rfc2217://localhost:4000`
   * **Cavo USB**: `/dev/ttyUSB0` (`115200 baud`)
   * **Wi-Fi Wireless**: `udp://<IP_ROVER>:4210`

5. **Firmware Embedded Event-Driven (`main.c` — ESP-IDF)**: utilizza il multiplexing I/O POSIX tramite **`select()`** per monitorare simultaneamente a zero carico CPU sia la seriale `UART0` (agganciata al VFS via `uart_vfs_dev_use_driver`) sia il socket `UDP` (porta `4210`), calcolando la ripartizione differenziale tra lato sinistro e destro e pilotando i 4 canali PWM (`LEDC`) dei due ponti H **L298N**.

### Flusso Dati

```text
[3× Ultrasuoni + IMU Gazebo] ──(/us_front, /us_left, /us_right, /imu)──► [RoverController (C++)]
                                                                                  │
                                                                      pubblica /cmd_vel_auto
                                                                                  │
[Tastiera (keyboard_override.py)] ──────────(/cmd_vel_manual)───────────► [wokwi_bridge.py] (Arbitro)
                                                                                  │
                                    ┌─────────────────────────────────────────────┴─────────────────────────────────────────────┐
                                    ▼                                                                                           ▼
                      [ros_gz_bridge → Gazebo (/cmd_vel)]                                                     [UART0 (Wokwi/USB) o Wi-Fi UDP]
                      (Muove il rover virtuale 4WD)                                                           (Invia "<lin>,<ang>,<obstacle>\n")
                                                                                                                                │
                                                                                                                                ▼
                                                                                                                  [Firmware ESP32 (select() POSIX)]
                                                                                                                  (Pilota i 2 driver L298N + LED)
```

---

## Struttura del Repository

```text
digitalTwin_rover/
├── README.md
├── .gitignore                              # Esclude include/config.h dal tracciamento Git
├── ros2_ws/                                # Workspace ROS 2 (gestito tramite Pixi)
│   ├── pixi.toml                           # Dipendenze ROS 2, Gazebo Harmonic e Python
│   ├── pixi.lock
│   └── src/
│       └── my_rover/
│           ├── launch/
│           │   └── sim.launch.py           # Avvio Gazebo, bridge ROS-GZ, controller e bridge ESP32
│           ├── scripts/
│           │   ├── wokwi_bridge.py         # Nodo bridge + mux priorità (/cmd_vel_manual vs /cmd_vel_auto)
│           │   ├── keyboard_override.py    # Nodo ROS 2 per controllo manuale da tastiera in tempo reale
│           │   └── teleop_rover.py         # Script stand-alone per test diretto hardware senza ROS 2
│           ├── src/
│           │   └── rover_controller.cpp    # Controller autonomo Braitenberg (3 ultrasuoni + IMU)
│           ├── urdf/
│           │   └── rover.urdf.xacro        # Modello cinematico, inerzie, 3 ultrasuoni, IMU e diff-drive
│           └── worlds/
│               └── arena.sdf               # Arena simulata 8×8 m con ostacoli
└── esp32_digital_twin/                     # Progetto firmware ESP32 (PlatformIO + ESP-IDF + Wokwi)
    └── digital_twin/
        ├── platformio.ini                  # Configurazione build ESP-IDF per esp32dev
        ├── wokwi.toml                      # Configurazione simulatore e porta seriale TCP (4000)
        ├── diagram.json                    # Schema circuitale Wokwi (ESP32 + LED diagnostici)
        ├── include/
        │   ├── wifi_example.h              # Template credenziali Wi-Fi (versionato su Git)
        │   └── config.h                    # Credenziali Wi-Fi reali (locale, ignorato da Git)
        └── src/
            └── main.c                      # Firmware C: POSIX select() UART/UDP, 4 PWM, test e failsafe
```

---

## Mappatura Pin Hardware (ESP32 ↔ 2× L298N / Wokwi)

Il firmware pilota due driver **L298N** distinti (asse anteriore e asse posteriore) sincronizzando le ruote dello stesso lato, più il LED onboard come indicatore di stato/ostacolo. I pin direzionali del ponte posteriore sono invertiti via firmware per compensare il montaggio speculare del driver sul telaio.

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
| `POST_IN1` | `GPIO 25` | — | Direzione avanti motore posteriore sinistro |
| `POST_IN2` | `GPIO 26` | — | Direzione indietro motore posteriore sinistro |
| `POST_IN3` | `GPIO 21` | — | Direzione avanti motore posteriore destro |
| `POST_IN4` | `GPIO 22` | — | Direzione indietro motore posteriore destro |
| `POST_ENB` | `GPIO 27` | `LEDC_CH3` | PWM velocità motore posteriore destro |

### Indicatori

| Segnale | Pin ESP32 | Funzione |
| :--- | :---: | :--- |
| `LED_OSTACOLO` | `GPIO 2` (LED Onboard) | Doppio lampeggio a connessione Wi-Fi avvenuta; acceso fisso con ostacolo ultrasuoni o inclinazione critica IMU |

> **Nota elettrica:** Collegare in comune il **GND** della batteria, di entrambi i driver L298N e dell'ESP32.

---

## Sicurezza e Funzionalità Embedded

* **I/O Multiplexing Event-Driven (`select()` POSIX)**: il task principale dell'ESP32 resta sospeso senza consumare CPU finché un interrupt hardware su `UART0` o sullo stack Wi-Fi `UDP` non segnala dati in arrivo, garantendo reattività immediata ($< 100\ \mu\text{s}$) ai comandi.
* **Protezione Antiribaltamento IMU**: se l'inclinazione su Roll o Pitch supera $\pm 0.45\text{ rad}$ ($\approx 25.7^\circ$), il controller azzera istantaneamente le velocità target e attiva il LED di allarme.
* **Self-Test all'Avvio (`test_avvio_motori`)**: ad ogni accensione o reset dell'ESP32, i 4 motori eseguono un impulso di verifica ($500\text{ ms}$ avanti al $60\%$, $200\text{ ms}$ pausa di sicurezza, $500\text{ ms}$ indietro al $60\%$, stop).
* **Watchdog Failsafe (`CMD_TIMEOUT_US = 500 ms`)**: grazie al timeout di $50\text{ ms}$ impostato su `select()`, se la comunicazione seriale o Wi-Fi si interrompe, l'ESP32 azzera automaticamente tutti i canali PWM entro **$0.5\text{ secondi}$**.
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

Per evitare di pubblicare dati sensibili su GitHub, le credenziali di rete sono isolate in `esp32_digital_twin/digital_twin/include/config.h` (escluso tramite `.gitignore`):

1. Duplica il file `include/wifi_example.h` rinominandolo in **`include/config.h`**.

2. Inserisci SSID e password della tua rete Wi-Fi a **$2.4\text{ GHz}$**:

   ```c
   #ifndef CONFIG_H
   #define CONFIG_H
   
   #define WIFI_SSID "NOME_TUA_RETE_WIFI"
   #define WIFI_PASS "PASSWORD_TUA_RETE_WIFI"
   #define UDP_PORT  4210
   
   #endif
   ```

3. *(Nota)* Se `config.h` non è presente, il firmware compila comunque usando `wifi_example.h` e si avvia automaticamente in modalità solo seriale (`UART0`).

---

## Guida all'Avvio (Wokwi, USB, Wi-Fi e Tastiera)

### Passo 1 — Compilazione / Caricamento Firmware ESP32

1. Apri la cartella `esp32_digital_twin/digital_twin` in VS Code.

2. Clicca su **Build (`✓`)** nella barra inferiore di PlatformIO per generare il binario per Wokwi, oppure su **Upload (`→`)** con l'ESP32 collegato via USB per flashare la scheda fisica.

3. *(Solo per modalità Wi-Fi)* Apri il **Serial Monitor** ($115200\text{ baud}$) e premi **RST** sull'ESP32 per leggere l'indirizzo IP assegnato dal router:

   ```text
   I (1842) ROVER_TWIN: Wi-Fi connesso! IP del Rover: 192.168.0.108
   ```

   *(Il LED blu onboard effettuerà un doppio lampeggio a conferma).*

---

### Passo 2 — Compilazione Workspace ROS 2 (al primo avvio o dopo modifiche)

Tutti i comandi ROS 2 vanno eseguiti dall'interno della cartella `ros2_ws`:

```bash
cd ~/Documents/rover_progetto/ros2_ws
pixi install
pixi run bash -c "colcon build --packages-select my_rover --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON"
```

---

### Passo 3 — Avvio del Digital Twin (Scegli la Modalità)

Posizionati nella directory `~/Documents/rover_progetto/ros2_ws` prima di lanciare il comando corrispondente alla modalità desiderata:

#### Modalità A: Simulazione Completa (Gazebo + Wokwi)

1. In VS Code apri `esp32_digital_twin/digital_twin/diagram.json` e premi il pulsante verde **Play (`▶`)** di Wokwi (oppure **Restart** se già aperto dopo un nuovo Build).

2. Nel terminale `ros2_ws` avvia Gazebo e i nodi ROS 2 (default `rfc2217://localhost:4000`):

   ```bash
   pixi run bash -c "source install/setup.bash && ros2 launch my_rover sim.launch.py"
   ```

#### Modalità B: Hardware-in-the-Loop Wireless (Gazebo + Rover Reale via Wi-Fi UDP)

1. Alimenta il rover a batteria (scollegato dal PC) e verifica il doppio lampeggio del LED blu.

2. Nel terminale `ros2_ws` avvia Gazebo passando l'indirizzo IP dell'ESP32:

   ```bash
   pixi run bash -c "source install/setup.bash && ros2 launch my_rover sim.launch.py wokwi_url:=udp://192.168.0.108:4210"
   ```

#### Modalità C: Hardware-in-the-Loop Cablato (Gazebo + Rover Reale via USB)

1. Collega l'ESP32 al PC tramite cavo USB (chiudendo eventuali Serial Monitor aperti in VS Code).

2. Nel terminale `ros2_ws` avvia Gazebo passando la porta seriale fisica:

   ```bash
   pixi run bash -c "source install/setup.bash && ros2 launch my_rover sim.launch.py wokwi_url:=/dev/ttyUSB0"
   ```

---

### Passo 4 — Controllo Manuale da Tastiera (Override in Tempo Reale)

Mentre la simulazione (Modalità A, B o C) è in esecuzione in autonomia, puoi aprire un **secondo terminale** per prendere il controllo manuale istantaneo del rover:

```bash
cd ~/Documents/rover_progetto/ros2_ws
pixi run bash -c "source install/setup.bash && ros2 run my_rover keyboard_override.py"
```

* **Finché non premi alcun tasto**: il rover naviga autonomamente evitando gli ostacoli (algoritmo Braitenberg con 3 ultrasuoni e stabilizzazione IMU).
* **Appena premi `W`, `A`, `S`, `D` o le frecce direzionali**: il rover esegue immediatamente i tuoi comandi sia in Gazebo sia sull'ESP32.
* **`SPAZIO`**: frena e mantiene fermo il rover finché il tasto resta premuto.
* **`+` / `-`**: regola la velocità manuale (dal $10\%$ al $100\%$).
* **Al rilascio dei tasti**: dopo $400\text{ ms}$ il rover riprende automaticamente la guida autonoma.