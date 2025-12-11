# Automatic-Pet-Feeder
The Automatic Pet Feeder with Smart Monitoring uses an STM32F401 microcontroller, ultrasonic proximity sensing with cooldown logic, and an FSR-based weight sensor to ensure precise food dispensing. Bluetooth integration enables real-time monitoring, while LEDs and a motorized door provide graded alerts and reliable feeding.

## System Overview

### Core Functional Modules

**Ultrasonic Distance Sensing (HC-SR04)**  
Measures pet proximity and triggers feeding based on validated approach patterns and cooldown timers.

**Weight Monitoring (FSR Sensor via ADC1)**  
Continuously reads the food bowl weight to detect:
- Bowl empty (needs refill)
- Bowl filled (awaiting feeding window)
- Overweight condition (possible blockage/spillage)

**Motorized Feeding Mechanism (TIM1 PWM Output)**  
Motor gate opens based on feeding logic and closes automatically after dispensing.

**LED Feedback System**  
- Green LED: Normal operation (pet detected, feeding enabled)
- Blue LED: Feeding cooldown active
- Red LED: Alert (bowl empty / error state)
- Blink Logic: Timed via SysTick soft-timers

**Bluetooth Monitoring (USART2)**  
Sends real-time status updates such as:
- "Feeding Started"
- "Pet Detected"
- "Food Empty"
- "Waiting for Cooldown"
- "Feeding Completed"

**System Timing (SysTick + DWT + TIM1)**  
- SysTick: Millisecond timers for LED blink + feeding cooldown
- DWT CYCCNT: Microsecond delays for ultrasonic timing accuracy
- TIM1: High-resolution pulse capture for echo pulse measurement

## Hardware Architecture

### Sensors & Actuators

| Component | Function | MCU Interface |
|-----------|----------|---------------|
| Ultrasonic HC-SR04 | Distance measurement | GPIO trigger (output), GPIO echo (input), TIM1 counter |
| FSR Analog Weight Sensor | Food bowl weight | ADC1 Channel 1 |
| DC Motor / Servo | Dispensing door | TIM1 PWM (CH1) |
| LED Indicators | Status visualization | GPIO outputs |
| Bluetooth Module (HC-05/06) | Notifications & debug | USART2 PA2(TX)/PA3(RX) |

### MCU Resources Used

- **GPIOA / GPIOB**: Sensor IO, LEDs
- **ADC1**: Single-channel analog sampling
- **TIM1**: PWM generation + timing source
- **SysTick**: 1ms OS tick
- **DWT Counter**: µs-level precision
- **USART2**: TTL-level serial communication

## Firmware Architecture

### Main Subsystems

**1. Clock System**  
Configures internal HSI → PLL 72 MHz system clock. Ensures precise timing for ultrasonic measurement and soft timers.

**2. GPIO Configuration**  
Sets up:
- Trigger (output)
- Echo (input)
- Motor pin (AF PWM)
- LED pins (output)
- FSR pin (ADC input)

**3. ADC Engine**  
- Single-conversion mode
- 56-cycle sample time
- Software-triggered conversions
- Reads FSR weight values
- Supports weight threshold classification

**4. Ultrasonic Distance Engine**  
- Trigger 10µs pulse
- Wait for echo rising edge
- Measure echo high-duration using TIM1->CNT
- Converts pulse width → distance (cm)

**5. Feeding Logic**  
Implements a deterministic feeding algorithm:
- Pet detected at valid distance
- Check cooldown window
- Verify bowl state using FSR sensor
- Activate feeding motor (PWM)
- Send Bluetooth notification
- Restart cooldown timer

**6. LED & Alert System**  
Uses non-blocking SysTick timers for:
- Blink patterns
- Priority-based alert color handling
- Feeding status representation

**7. Serial Communication (Bluetooth)**  
Transmits ASCII messages for state debugging and monitoring.

##  Components:

- **MCU**: STM32F401 (ARM Cortex-M4)
- **Language**: Embedded C (CMSIS register-level)
- **Communication**: UART (USART2)
- **Timing Units**: SysTick, DWT CYCCNT, TIM1
- **Sensing**: Ultrasonic HC-SR04 + FSR analog sensor
- **Actuation**: Motorized PWM control (TIM1 CH1)



## Configuration Parameters

| Parameter | Description | Location |
|-----------|-------------|----------|
| Feeding cooldown (ms) | Prevents repeated feeding | `main.c` |
| Ultrasonic threshold | Detection distance for pet | `getDistance()` |
| FSR thresholds | Bowl empty / full logic | `getFSRState()` |
| Motor PWM duty | Feed amount control | `TIM1->CCR1` |

## Operational Modes

### ✔ Normal Mode
- Pet detected → green LED
- Feeding cycle triggered
- Bluetooth notifications enabled

### ✔ Cooldown Mode
- Feeding recently completed
- Blue LED solid or blinking
- System ignores pet triggers

### ✔ Alert Mode
- Bowl empty
- Sensor failure
- Motor malfunction
- Red LED + Bluetooth alert

## Future Enhancements

- Scheduled feeding cycles (RTC-based)
- Mobile app integration (Android/iOS)
- WiFi (ESP32) cloud monitoring
- Multi-pet recognition via IR/ToF sensors
- Blockage detection for motor torque feedback
- Historical feeding logs


**Built for reliable, automated pet care with embedded precision**
