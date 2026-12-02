# Embedded-Based I²t Motor Protection System

An embedded motor protection system developed using the **Texas Instruments Tiva C TM4C123GH6PM microcontroller**. The project implements I²t-based thermal overload protection and instantaneous overcurrent protection to prevent excessive motor current from causing thermal damage.

## Project Overview

Motor overload conditions can cause excessive current flow, resulting in overheating and potential motor damage. Conventional instantaneous overcurrent protection may not account for the duration of an overload.

This project implements an **I²t (Current Squared × Time) protection algorithm** that monitors motor current continuously and estimates the accumulated thermal stress using a predefined current-time trip curve.

The system also incorporates instantaneous overcurrent protection to detect severe current conditions and disconnect the motor.

## Key Features

- **I²t Thermal Protection:** Implements a current-time trip curve to estimate accumulated motor heating and initiate protection when the thermal limit is reached.
- **Instantaneous Overcurrent Protection:** Detects excessive current beyond a predefined threshold and switches OFF the motor.
- **Real-Time Current Monitoring:** Measures motor current using a shunt resistor and the Tiva C's ADC.
- **Signal Filtering:** Uses hardware averaging and software-based trimmed averaging to improve measurement reliability.
- **Motor Control:** Implements start and stop operations through GPIO interfacing with a motor driver.
- **UART Communication:** Provides real-time monitoring of motor current, thermal accumulation percentage and motor status.

## Hardware Components

| Component | Purpose |
|---|---|
| Tiva C TM4C123GH6PM | Main embedded controller |
| DC Motor | Motor under protection |
| H-Bridge Motor Driver | Motor switching and direction control |
| Shunt Resistor | Motor current sensing |
| USB-to-TTL Converter | Serial communication and monitoring |
| Push Buttons (SW1, SW2) | Motor start and stop |

## Hardware Connections

### Motor Driver Interface

| Tiva C GPIO | Motor Driver Signal |
|---|---|
| PB4 | ENA |
| PB6 | IN1 |
| PB7 | IN2 |

### Current Sensing Interface

Two ADC input channels are used to measure the voltage difference across the shunt resistor.

| Tiva C Pin | ADC Channel | Connection |
|---|---|---|
| PE3 | AIN0 | Shunt end on OUT2 side |
| PE1 | AIN2 | Shunt end on motor negative side |

Both analog inputs are connected through 1 kΩ series resistors.

### Switch Interface

| Tiva C Pin | Function |
|---|---|
| PF4 (SW1) | Motor Start |
| PF0 (SW2) | Motor Stop |

### UART Interface

| Tiva C Pin | Function |
|---|---|
| PB1 | UART1 TX |
| PB0 | UART1 RX (optional) |

UART communication is configured at 115200 baud, 8 data bits, no parity and 1 stop bit.

## Working Principle

### 1. Motor Current Measurement

The voltage difference across the shunt resistor is measured using two ADC channels.

The motor current is calculated using:

\[
I = \frac{V_{\text{diff}}}{R_{\text{shunt}}}
\]

The ADC measurements undergo 64× hardware averaging and additional software filtering using 32 samples with the highest and lowest 8 readings discarded before averaging.

### 2. I²t Thermal Protection

The system uses a predefined current-time trip curve to determine the allowable operating time at different current levels.

| Current (A) | Allowable Time (s) |
|---:|---:|
| 0.1 | 100 |
| 0.3 | 50 |
| 0.75 | 15 |
| 1.2 | 5 |

The trip time between curve points is calculated through interpolation of the corresponding I²t values.

The thermal accumulation is updated using:

\[
H_{\text{new}} = H_{\text{old}}+\frac{\Delta t}{t_{\text{allowed}}}
\]

When the measured current is below the minimum curve current, the accumulated heat decreases according to the configured cooling time.

When the thermal accumulation reaches 100%, the controller switches OFF the motor and generates an I²t trip indication.

### 3. Instantaneous Overcurrent Protection

In addition to thermal protection, the system monitors the instantaneous motor current.

- Configured instantaneous current threshold: 1.5 A.
- Trip condition: Current exceeding the threshold for three consecutive control loops.
- On detecting the condition, the motor is switched OFF.

### 4. Real-Time Monitoring

UART communication is used to transmit:

- Motor current in milliamperes.
- Thermal accumulation percentage.
- Motor operating status.
- Instantaneous overcurrent trip indication.
- I²t thermal trip indication.

## Software Implementation

The embedded application is developed in C using direct register-level programming of the Tiva C microcontroller.

The implementation includes:

- GPIO configuration for motor control and push-button interfacing.
- ADC0 configuration for differential shunt-voltage measurement.
- SysTick-based timing for periodic execution and elapsed-time calculation.
- UART1 configuration for serial monitoring.
- Floating-point calculations for current measurement and thermal accumulation.
- Software-based current filtering and calibration.

## Source Code Structure

```text
I2t-Motor-Protection-System/
│
├── Source_Code/
│   ├── main.c
│   ├── tm4c123gh6pm.h
│   └── tm4c123gh6pm_startup_ccs.c
|
├── Demo/
│   └── video_link.md
│
└── README.md
```

**Source files:**

- `main.c` – Main application containing motor control, current measurement and protection algorithms.
- `tm4c123gh6pm.h` – Microcontroller register definitions.
- `tm4c123gh6pm_startup_ccs.c` – Startup code for Code Composer Studio.

## Project Demonstration

Watch the working hardware demonstration and motor protection operation:

[View Project Demonstration Video – Google Drive](https://drive.google.com/drive/folders/1bVLmms-fld_OVFKlP4FCtTPEX7RIYSVP?usp=sharing)

## Development Environment

- **Microcontroller:** Tiva C TM4C123GH6PM
- **Programming Language:** Embedded C
- **IDE:** Code Composer Studio (CCS)
- **Communication:** UART
- **Peripherals:** GPIO, ADC, SysTick

## Future Improvements

- Implement configurable motor protection characteristics.
- Add temperature sensing for improved thermal modelling.
- Extend protection functionality to different motor ratings.
- Develop a real-time graphical monitoring interface.

## Conclusion

This project demonstrates the implementation of embedded motor protection using current sensing, ADC interfacing, digital filtering and I²t-based thermal overload algorithms. It combines instantaneous fault detection with time-dependent thermal protection using the Tiva C microcontroller.

## References

- [Texas Instruments – TM4C123GH6PM Microcontroller](https://www.ti.com/product/TM4C123GH6PM)
- [TM4C123GH6PM Datasheet](https://www.ti.com/lit/ds/symlink/tm4c123gh6pm.pdf)
