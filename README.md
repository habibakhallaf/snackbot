# SnackBot 🍰🧃

**A fully automated vending machine and cake station, built with an STM32 and an ESP32.**

SnackBot sells juice boxes and prepares cake to order. Choose your options on the keypad, and the machine loads a box, cuts the cake, adds the sauce and carries it into a heating hood on a conveyor belt.

Built for the third-year Microprocessors course at Cairo University, where it received **26/25**, including a bonus for the project's complexity.

<!-- Add the photo to a docs folder, then remove these comment marks:
![SnackBot](docs/snackbot.jpg)
-->

🎥 **Demo video:** [add your LinkedIn or YouTube link here]

## Features

### Cake station
- Automatic box loading onto the conveyor belt
- Wire cutter that slices the cake
- Servo pusher that moves the slice into the box
- IR sensor that detects the drop and stops the pusher
- Chocolate sauce, caramel sauce or no sauce
- Heated or not heated
- Payment only when the cake reaches the hood

### Vending machine
- Juice dispensing with stepper-driven coils
- Payment before dispensing
- Coin and RFID card payment
- Card balance check
- Password-protected admin mode for adding balance to a card

### Heating hood
- PTC heater with a fan and a temperature probe
- Closed-loop on-off control: the heater turns off at 30°C and back on below it
- Live temperature shown on an OLED display

## How a cake order works

```mermaid
flowchart TD
    A[Choose options on the keypad] --> B[Pusher loads a box onto the belt]
    B --> C[Wire cutter slices the cake]
    C --> D[Servo pusher moves the slice forward]
    D --> E{IR sensor: slice dropped?}
    E -- No --> D
    E -- Yes --> F[Pusher stops]
    F --> G[Belt carries the box to the sauce station]
    G --> H[Chocolate, caramel or no sauce]
    H --> I[Box enters the heating hood]
    I --> J[Pay by coins or RFID card]
    J --> K[Pick up the cake]
```

## System design

The work is split between two controllers. The ESP32 handles the user, and the STM32 handles the machine.

| Controller | Responsible for | Language |
|---|---|---|
| STM32 | Vending machine: coil motors and sensors | ARM Assembly |
| STM32 | Cake station: belt, cutter, pushers and sauce | C++ |
| ESP32 | Keypad, LCD and RFID | C/C++ |

## Hardware

- STM32F103 "Blue Pill"
- ESP32
- NEMA 17 stepper motors with A4988 drivers
- Servo motors
- IR sensors
- RC522 RFID reader and cards
- 4x4 keypad and character LCD
- OLED display
- PTC heater, fan and temperature probe
- 12V power supply and buck converter
- Handmade conveyor belt, wire coils and wooden body

## Repository structure

```
SnackBot/
├── stm32/
│   ├── vending/         # Vending machine (ARM Assembly)
│   └── cake_station/    # Conveyor belt and cake station (C++)
├── esp32/               # Keypad, LCD and RFID
├── docs/                # Photos and wiring
└── README.md
```

## Getting started

1. Clone this repository.
2. Open the STM32 code in the Arduino IDE with the STM32duino core installed, and upload it with an ST-Link.
3. Open the ESP32 code in the Arduino IDE and upload it over USB.
4. Set your own admin password and RFID card IDs before uploading.
5. Check the pin definitions at the top of each file and wire the hardware to match.

> ⚠️ This project uses a heating element and a high-current 12V supply. Disconnect the power before changing any wiring, and don't leave the heater running unattended.

## Challenges we solved

| Problem | Solution |
|---|---|
| The cake got stuck on the original gravity slope | Added a servo pusher to move it forward |
| Boxes got stuck on the rubber belt | Turned them horizontally and added a box pusher |
| Drink cans tilted and strained the coil motors | Switched to small juice boxes |

## Future improvements

- Detect smaller slices by adjusting the IR sensor position
- Add a timeout so the machine reports an error if no slice is detected
- Add hysteresis to the heater control to avoid fast switching around 30°C
- Finish the drinks cooling: the fan compartment is built, but hasn't been run with its ice trays
- Finish online and voice ordering
- Move the wiring from a breadboard to a PCB

## Team

- [Name](link)
- [Name](link)
- [Name](link)
- [Name](link)

Supervised by [Dr. name] and [TA name], Cairo University.
