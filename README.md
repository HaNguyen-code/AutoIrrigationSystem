# SIT315 Module 1 — Automatic Irrigation System

## Project Summary

This project implements a microcontroller-based **Sense–Think–Act automatic irrigation system** using an Arduino Uno and TinkerCad.

The system controls two separate irrigation zones. Each zone contains:

- One soil-moisture sensor for an analogue moisture reading
- One slide switch representing the sensor's digital dry/wet output
- One LED representing an irrigation valve

A temperature sensor is also used to adjust the watering duration. When the temperature is higher, the corresponding irrigation valve remains active for longer.

In a physical implementation, a soil-moisture sensor module may provide both an analogue output and a digital threshold output. However, the soil-moisture sensor available in TinkerCad provides only an analogue `SIG` output. Therefore, slide switches are used to simulate the digital dry/wet outputs needed to generate pin-change interrupt events.

The controller also includes:

- A per-zone watering cooldown to prevent irrigation from occurring too frequently
- Periodic sensor monitoring and Serial logging
- A maintenance mode that disables irrigation
- A red LED that indicates when maintenance mode is active
- External, pin-change, and timer interrupts
- Non-blocking actuator control without `delay()`

---

## Sense–Think–Act Architecture

### Sense

The system reads:

- Zone 1 analogue soil-moisture level
- Zone 2 analogue soil-moisture level
- Zone 1 digital dry/wet state
- Zone 2 digital dry/wet state
- Temperature
- Maintenance button state

### Think

For a zone to begin irrigation, the program checks that:

1. The digital signal reports dry soil.
2. The analogue moisture level is at or below the configured threshold.
3. Maintenance mode is not active.
4. The zone valve is not already active.
5. The zone cooldown period has completed.

The program then selects the watering duration according to the current temperature.

### Act

The system controls:

- Zone 1 valve LED
- Zone 2 valve LED
- Red maintenance-status LED

The zone LEDs represent irrigation valves. The red LED remains on while maintenance mode is active.

---

## Main Features

- Two independently controlled irrigation zones
- Analogue and simulated digital moisture sensing
- Temperature-dependent watering duration
- Separate cooldown state for each zone
- Periodic sensor monitoring
- Traceable Serial Monitor output
- Maintenance override mode
- External interrupt using `attachInterrupt()`
- Pin-change interrupts on two inputs in the same interrupt group
- Timer1 interrupt for periodic events
- Short interrupt service routines
- Shared interrupt variables declared `volatile`
- Atomic copying of shared timing data
- Non-blocking valve operation

---

## Hardware and TinkerCad Components

The circuit uses:

- 1 Arduino Uno
- 1 breadboard
- 2 soil-moisture sensors
- 2 slide switches
- 1 temperature sensor
- 1 maintenance pushbutton
- 2 LEDs representing irrigation valves
- 1 red maintenance-status LED
- 1 current-limiting resistor for the pushbutton
- 3 current-limiting resistors for the LEDs
- Jumper wires

---

## Pin Connections

| Component | Arduino pin | Purpose |
|---|---:|---|
| Zone 1 moisture sensor `SIG` | A0 | Zone 1 analogue moisture reading |
| Zone 2 moisture sensor `SIG` | A1 | Zone 2 analogue moisture reading |
| Temperature sensor output | A2 | Temperature reading |
| Zone 1 dry/wet slide switch | D8 | Zone 1 pin-change interrupt input |
| Zone 2 dry/wet slide switch | D9 | Zone 2 pin-change interrupt input |
| Maintenance button | D2 | External interrupt input |
| Maintenance red LED | D4 | Maintenance-mode indicator |
| Zone 1 valve LED | D5 | Simulated Zone 1 irrigation valve |
| Zone 2 valve LED | D6 | Simulated Zone 2 irrigation valve |

All components must share a common ground.
