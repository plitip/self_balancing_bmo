# BMO Self-Balancing Robot 🤖

A two-wheeled self-balancing robot built inside a 3D-printed BMO figure. It keeps itself upright with a PID controller,
and the 2.8" screen on its face switches between a **calm** and a **nervous** face depending on how far it is tilting.
Shown at the **HBKU STEAM Showcase** with the HBKU Makers Association.

![BMO at the showcase](photos/bmo-at-showcase.jpg)

## Hardware

| Part | Notes |
|---|---|
| Arduino Uno | |
| MPU-6050 | tilt sensor (uses the on-chip DMP) |
| L298N | motor driver, ENA/ENB jumpers on |
| 2 × TT gear motors + 65 mm wheels | press-fit into the case, no screws |
| 2.8" ILI9341 SPI display | the face |
| 2 × 18650 cells (76 × 40 mm holder) | power |

![Inside the build](photos/build-inside.jpg)

## Wiring

| From | To |
|---|---|
| Battery + / − | L298N 12V / GND |
| L298N 12V / GND | Uno VIN / GND (L298N 5V left empty) |
| L298N IN1, IN2, IN3, IN4 | Uno 6, 9, 10, 5 |
| MPU-6050 VCC, GND, SDA, SCL, INT | Uno IOREF, GND, A4, A5, 2 |
| Display VCC, GND, CS, RESET, DC, SDI, SCK, LED | Uno 5V, GND, 7, 4, 8, 11, 13, 3.3V |

Pin 11 is the display's SPI data line, which is why the fourth motor input moved to pin 5.

## Firmware

`firmware/bmo_balance_face/bmo_balance_face.ino`

Libraries: I2Cdev + MPU6050 (jrowberg/i2cdevlib), PID_v1 (Brett Beauregard), Adafruit GFX, Adafruit ILI9341, Adafruit BusIO.

### Start-up (follow the screen)

1. **HOLD ME UP**: hold it upright and still for 10 s.
2. **TILT ME BACK**: tip it all the way onto its back. It learns which way is "back", so the sensor can be mounted any way round.
3. **HOLD ME AT BALANCE**: hold it at its balance point for 6 s. That angle becomes the setpoint.
4. The face appears. Let go.

### Tuning over Serial (115200 baud)

| Command | Effect |
|---|---|
| `p50` | set Kp |
| `d3.5` | set Kd |
| `i20` | set Ki |
| `s-2.5` | set setpoint (degrees, + = leaning back) |
| `?` | print all current values |

### Things that made it work

- **Reading the sensor safely.** Always read the newest complete packet, throw away readings that are clearly broken, and reset the sensor's buffer if it falls out of step.
- **Learning the axis at start-up** instead of hard-coding pitch or roll.
- **A minimum motor power** so small corrections actually turn the TT motors.
- **Drawing the face a few lines per loop**, so a face change never freezes the wheels.

## Faces

Hand-drawn (`faces/`), converted into compact colour runs stored in flash so they fit on the Uno.

| Calm | Nervous |
|---|---|
| ![calm](faces/calm.png) | ![nervous](faces/nervous.png) |

## 3D files

`models/` holds the colour-coded print files (one STL per part, named by colour and quantity). Changes from the original model:
- scaled to 85 % width/height so the screen fills the face
- window and rails for the 2.8" TFT
- TT motor pockets with press-fit ribs and wheel axle holes
- hollowed interior with mounts for the Uno, a USB hole and an 18650 battery tray
- see-through holes closed from the inside

Print `0-ANY-COLOUR - TEST motor mount` first to check the motor fit.

## Lessons from the showcase

- **Power is everything.** The battery gave out mid-showcase, so the screen ran from USB to keep the faces going.
- **Solder your sensor pins.** Loose header pins caused most of the "random" bugs.
- **Respect lithium cells.** Tape bare battery leads, and add a switch or fuse.

![Late-night debugging](photos/late-night-debugging.jpg)

## Credits & license

The body is a remix of **"Adventure Time BMO Figure (Interactive)" by Popandsicle**
(Printables model #1139445: https://www.printables.com/model/1139445),
licensed under Creative Commons BY-NC-SA. The remixed 3D files in `models/` are shared under the same license.
BMO and Adventure Time belong to their respective owners. This is a non-commercial fan project.
