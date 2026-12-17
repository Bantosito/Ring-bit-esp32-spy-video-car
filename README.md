# Ring:bit ESP32 Spy Video Car

> 🚧 **Work in progress.** The car drives. The "spy video" part is still to come.

A small robot car you drive from your phone's browser. It's built on an Elecfreaks **ring:bit 2** car kit, but the micro:bit that normally controls it is replaced by an **ESP32**. The ESP32 creates its own Wi-Fi network and serves a control page. Hold a button and the car drives; let go and it stops.

<table>
  <tr>
    <td align="center" width="50%"><img src="docs/images/car-front.jpg" alt="Front of the car: ring:bit 2 board with screw terminals wired to the ESP32, and the sonar:bit ultrasonic sensor on top" width="360"><br><sub><b>Front:</b> the ring:bit 2 board, wired to the ESP32 through its screw terminals, with the sonar:bit sensor as "eyes"</sub></td>
    <td align="center" width="50%"><img src="docs/images/car-top.jpg" alt="Top view: the ESP32 dev board strapped behind the sonar:bit with a velcro band" width="360"><br><sub><b>Top:</b> the ESP32 dev board, strapped in with velcro behind the sensor</sub></td>
  </tr>
</table>

## Features

- **Its own Wi-Fi network.** No router needed: the ESP32 runs as an access point, and you connect your phone to it directly.
- **Control page in the browser.** Works on a phone or laptop, with no app to install.
- **Press and hold to drive.** The page uses a **WebSocket**, a connection that stays open, so the car reacts instantly when you press a button and stops as soon as you let go. Touch and mouse both work.
- **Four directions:** forward, reverse, turn left, turn right.

## Screenshot

The control page, as served by the car (shown here at phone size):

<img src="docs/images/control-page.png" alt="Control page with Go Forward, Turn Right, Turn Left and Reverse buttons" width="390">

## How it works

![How the car is controlled](docs/images/how-it-works.svg)

1. The ESP32 starts a Wi-Fi access point and a web server on port 80.
2. Your phone joins that network and opens the page. The page opens a WebSocket to `/ws`.
3. Pressing a button sends a text command (`GO_FORWARD`, `GO_BACKWARDS`, `TURN_LEFT`, `TURN_RIGHT`). Releasing it sends `FORWARD_STOP`.
4. The ESP32 turns each command into PWM signals for the two **continuous-rotation servos** that drive the wheels.

| Command | Left servo (GPIO 25) | Right servo (GPIO 26) |
|---------|---------------------|----------------------|
| `GO_FORWARD` | 2000 µs | 1000 µs |
| `GO_BACKWARDS` | 1000 µs | 2000 µs |
| `TURN_LEFT` | 1400 µs | 1000 µs |
| `TURN_RIGHT` | 2000 µs | 1600 µs |
| `FORWARD_STOP` | 1500 µs | 1500 µs |

1500 µs means "stand still". The servos are mounted facing opposite ways, so driving forward needs opposite pulses on each side.

## Hardware

| Part | Purpose |
|------|---------|
| Elecfreaks ring:bit 2 car kit | Chassis, wheels, two continuous-rotation servos, power switch |
| ESP32 dev board (DOIT DevKit V1) | Wi-Fi, web server and servo control (replaces the micro:bit) |
| Elecfreaks sonar:bit | Ultrasonic distance sensor, mounted but not used in the code yet |
| Jumper wires + velcro strap | Connect the ESP32 to the ring:bit's terminals and hold it in place |

## Tech stack

- **C++** with the **Arduino** framework on the ESP32
- **[PlatformIO](https://platformio.org/)** for building and uploading
- **[ESPAsyncWebServer](https://github.com/ESP32Async/ESPAsyncWebServer)** + **[AsyncTCP](https://github.com/ESP32Async/AsyncTCP)** for the web page and WebSocket
- **LEDC PWM** (the ESP32's built-in PWM hardware) at 50 Hz for the servos
- Plain **HTML + JavaScript** for the control page, built into the firmware

## Getting started

### 1. Install PlatformIO

Install the [PlatformIO extension for VS Code](https://platformio.org/install/ide?install=vscode). The repo recommends it in `.vscode/extensions.json`.

### 2. Build

From the project folder:

```bash
pio run
```

PlatformIO downloads the ESP32 toolchain and the libraries listed in `platformio.ini` on the first build.

### 3. Upload to the ESP32

Connect the ESP32 over USB, then run:

```bash
pio run --target upload
```

If the upload hangs at "Connecting…", hold the board's **BOOT** button until it starts.

### 4. Drive

1. Switch the car on.
2. On your phone, join the car's Wi-Fi network. Its name and password are set in `WiFi.softAP(...)` in `src/main.cpp`.
3. Open **http://192.168.4.1** in the browser.
4. Press and hold a button to drive.

## Project structure

```
Ring-bit-esp32-spy-video-car/
├── src/
│   └── main.cpp          # Everything: Wi-Fi access point, web page, WebSocket, servo control
├── include/              # Header files (empty for now)
├── lib/                  # Private libraries (empty for now)
├── test/                 # Unit tests (empty for now)
├── docs/
│   └── images/           # Photos, screenshot and diagram used in this README
├── platformio.ini        # Board (ESP32 DevKit V1), framework and library versions
└── .vscode/
    └── extensions.json   # Recommends the PlatformIO extension
```

## Roadmap

- [x] Drive in four directions from the browser
- [x] Press-and-hold control over WebSocket
- [ ] Tidy up the control page (layout, arrow-key style buttons)
- [ ] Use the sonar:bit to measure distance, e.g. stop before hitting a wall
- [ ] **Spy video:** a live camera feed on the control page
