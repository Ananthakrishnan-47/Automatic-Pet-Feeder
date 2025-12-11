#include "stm32f401xc.h"
#include <stdbool.h>
#include "core_cm4.h"  // Explicitly include CMSIS core header for DWT, SysTick, NVIC, etc.

// ----------------------------------------------------------------------------
// PIN DEFINITIONS (MCU pin assignments for all sensors, LEDs, and UART)
// ----------------------------------------------------------------------------
#define TRIG_PIN 9         // PA9: Ultrasonic sensor trigger output
#define ECHO_PIN 8         // PA8: Ultrasonic sensor echo input
#define FSR_PIN 0          // PA0: Force sensor input (ADC1 Channel 0)
#define BLUE_LED_PIN 13    // PC13: Blue LED (active-LOW)
#define GREEN_LED_PIN 14   // PC14: Green LED (active-HIGH)
#define USART_TX_PIN 2     // PA2: UART2 TX
#define USART_RX_PIN 3     // PA3: UART2 RX

// ----------------------------------------------------------------------------
// DISTANCE THRESHOLDS
// ----------------------------------------------------------------------------
#define SAFE_THRESHOLD_CM   100U   // Above this → safe zone
#define NEAR_THRESHOLD_CM   25U    // Below this → danger/critical zone

// ----------------------------------------------------------------------------
// FORCE SENSOR (FSR) THRESHOLDS
// ----------------------------------------------------------------------------
#define FSR_THRESHOLD 500U      // High force → food dispensing condition
#define FSR_LOW_THRESHOLD 100U  // Low force → shortage alert condition

// ----------------------------------------------------------------------------
// LED BLINK TIMINGS (millisecond based)
// ----------------------------------------------------------------------------
#define BLINK_SUPPRESS_MS   5000U  // Duration to suppress new blink cycles
#define BLINK_ON_MS         200U
#define BLINK_OFF_MS        200U
#define BLINK_PULSES        3U     // Number of blinks for distance alert

// FSR blinking (faster blink pattern)
#define FSR_BLINK_ON_MS     100U
#define FSR_BLINK_OFF_MS    100U

// ----------------------------------------------------------------------------
// FOOD DISPENSING CONSTANTS
// ----------------------------------------------------------------------------
#define FOOD_DISPENSE_GRAMS 250U
#define FOOD_TOTAL_CAPACITY_GRAMS 2500U

// ----------------------------------------------------------------------------
// ENUMERATIONS — ZONES AND FSR STATES
// ----------------------------------------------------------------------------
typedef enum {
    ZONE_INVALID = 0,        // Startup state before first measurement
    ZONE_SAFE,               // Distance > SAFE_THRESHOLD_CM
    ZONE_NEAR_OR_CRITICAL    // Distance < NEAR_THRESHOLD_CM
} zone_t;

typedef enum {
    FSR_LOW = 0,             // FSR < low threshold → food shortage
    FSR_NORMAL,              // Within acceptable force range
    FSR_HIGH                 // FSR > high threshold → dispense food
} fsr_state_t;

// ----------------------------------------------------------------------------
// GLOBAL VARIABLES
// ----------------------------------------------------------------------------
static volatile uint32_t system_tick = 0;    // SysTick millisecond counter

// Ultrasonic measurement registers
static volatile uint32_t Value1 = 0;
static volatile uint32_t Value2 = 0;
static volatile uint16_t Distance = 0;

// Force sensor state
static volatile fsr_state_t fsr_state = FSR_NORMAL;
static volatile uint16_t fsr_adc_value = 0;

// LED/Zone blink state machine variables
static zone_t prev_zone = ZONE_INVALID;
static uint32_t last_blink_time_ms = 0;
static bool blink_active = false;
static uint32_t blink_phase_start_ms = 0;
static bool blink_phase_on = false;
static uint8_t blink_pulses_done = 0;

// FSR-specific blinking
static bool fsr_blink_active = false;

// ----------------------------------------------------------------------------
// FUNCTION PROTOTYPES
// ----------------------------------------------------------------------------
void SystemClock_Config(void);
void DWT_Init(void);
void GPIO_Init(void);
void ADC1_Init(void);
void TIM1_Init(void);
void SysTick_Init(void);
void USART2_Init(void);

void USART2_SendChar(char c);
void USART2_SendString(const char* str);
void USART2_SendNumber(uint16_t num);

void delay_us(uint16_t us);
void delay_ms(uint32_t ms);

uint32_t HAL_GetTick(void);
uint16_t getDistance(void);
fsr_state_t getFSRState(void);

void BLUE_LED_ON(void);
void BLUE_LED_OFF(void);
void GREEN_LED_ON(void);
void GREEN_LED_OFF(void);

void handle_blink_sequence(uint32_t now);
void handle_fsr_blink(uint32_t now);
void update_zone_logic(zone_t cur_zone, uint32_t now);
void send_bluetooth_alert(zone_t zone, uint16_t distance, fsr_state_t fsr);
void check_food_shortage(void);

void SysTick_Handler(void);

// ----------------------------------------------------------------------------
// SYSTEM CLOCK CONFIGURATION — RUN MCU AT 72 MHz USING HSI + PLL
// ----------------------------------------------------------------------------
void SystemClock_Config(void) {
    RCC->CR |= RCC_CR_HSION;                 // Enable HSI clock
    while(!(RCC->CR & RCC_CR_HSIRDY));       // Wait for HSI ready
    
    // Configure FLASH wait states & caches for 72MHz operation
    FLASH->ACR = FLASH_ACR_LATENCY_2WS |
                 FLASH_ACR_PRFTEN |
                 FLASH_ACR_ICEN |
                 FLASH_ACR_DCEN;
    
    // Configure PLL: HSI (16MHz) /8 * 72 → 72MHz
    RCC->PLLCFGR = (8 << RCC_PLLCFGR_PLLM_Pos) |
                   (72 << RCC_PLLCFGR_PLLN_Pos) |
                   (0 << RCC_PLLCFGR_PLLP_Pos) |
                   RCC_PLLCFGR_PLLSRC_HSI;
    
    RCC->CR |= RCC_CR_PLLON;                 // Enable PLL
    while(!(RCC->CR & RCC_CR_PLLRDY));       // Wait for PLL lock
    
    // AHB, APB1, APB2 prescalers
    RCC->CFGR |= RCC_CFGR_HPRE_DIV1;
    RCC->CFGR |= RCC_CFGR_PPRE1_DIV2;        // APB1 = 36MHz
    RCC->CFGR |= RCC_CFGR_PPRE2_DIV1;
    
    // Switch to PLL as system clock
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL);
    
    SystemCoreClock = 72000000;              // Update global clock variable
}

// ----------------------------------------------------------------------------
// DWT INIT — ENABLE CYCCNT COUNTER FOR PRECISE MICROSECOND DELAYS
// ----------------------------------------------------------------------------
void DWT_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;  // Enable trace unit
    DWT->CYCCNT = 0;                                 // Reset counter
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;             // Start the counter
}

// ----------------------------------------------------------------------------
// SYSTICK INITIALIZATION — 1ms TICK INTERRUPT
// ----------------------------------------------------------------------------
void SysTick_Init(void) {
    SysTick->LOAD = 72000 - 1;      // 72MHz / 72k = 1kHz (1ms)
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk  |
                    SysTick_CTRL_ENABLE_Msk;
    NVIC_SetPriority(SysTick_IRQn, 0);
}

// ----------------------------------------------------------------------------
// SYSTICK HANDLER — INCREMENTS GLOBAL MILLISECOND COUNTER
// ----------------------------------------------------------------------------
void SysTick_Handler(void) {
    system_tick++;
}

// ----------------------------------------------------------------------------
// RETURN SYSTEM TICK COUNT IN MS
// ----------------------------------------------------------------------------
uint32_t HAL_GetTick(void) {
    return system_tick;
}

// ----------------------------------------------------------------------------
// GPIO INITIALIZATION — CONFIGURE SENSOR, UART, AND LED PINS
// ----------------------------------------------------------------------------
void GPIO_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN |
                    RCC_AHB1ENR_GPIOCEN;  // Enable GPIOA + GPIOC clocks
    
    // --- Ultrasonic TRIG (PA9) OUTPUT ---
    GPIOA->MODER   &= ~(3U << (TRIG_PIN * 2));
    GPIOA->MODER   |=  (1U << (TRIG_PIN * 2));
    GPIOA->OTYPER  &= ~(1U << TRIG_PIN);
    GPIOA->OSPEEDR |=  (3U << (TRIG_PIN * 2));
    GPIOA->PUPDR   &= ~(3U << (TRIG_PIN * 2));
    GPIOA->BSRR     =  (1U << (TRIG_PIN + 16));  // Set LOW
    
    // --- Ultrasonic ECHO (PA8) INPUT ---
    GPIOA->MODER &= ~(3U << (ECHO_PIN * 2));
    GPIOA->PUPDR &= ~(3U << (ECHO_PIN * 2));

    // --- FSR SENSOR (PA0) ANALOG INPUT ---
    GPIOA->MODER |=  (3U << (FSR_PIN * 2));   // Analog mode
    GPIOA->PUPDR &= ~(3U << (FSR_PIN * 2));   // No pull resistors
    
    // --- USART2 TX (PA2) AF7 ---
    GPIOA->MODER &= ~(3U << (USART_TX_PIN * 2));
    GPIOA->MODER |=  (2U << (USART_TX_PIN * 2));  // Alternate function
    GPIOA->OTYPER &= ~(1U << USART_TX_PIN);
    GPIOA->OSPEEDR |= (3U << (USART_TX_PIN * 2));
    GPIOA->PUPDR |= (1U << (USART_TX_PIN * 2));    // Pull-up
    GPIOA->AFR[0] &= ~(0xF << (USART_TX_PIN * 4));
    GPIOA->AFR[0] |=  (7U << (USART_TX_PIN * 4));  // AF7 = USART2
    
    // --- USART2 RX (PA3) AF7 ---
    GPIOA->MODER &= ~(3U << (USART_RX_PIN * 2));
    GPIOA->MODER |=  (2U << (USART_RX_PIN * 2));
    GPIOA->OTYPER &= ~(1U << USART_RX_PIN);
    GPIOA->OSPEEDR |= (3U << (USART_RX_PIN * 2));
    GPIOA->PUPDR |= (1U << (USART_RX_PIN * 2));
    GPIOA->AFR[0] &= ~(0xF << (USART_RX_PIN * 4));
    GPIOA->AFR[0] |=  (7U << (USART_RX_PIN * 4));
    
    // --- Blue LED (PC13, active LOW) ---
    GPIOC->MODER &= ~(3U << (BLUE_LED_PIN * 2));
    GPIOC->MODER |=  (1U << (BLUE_LED_PIN * 2));
    GPIOC->OTYPER &= ~(1U << BLUE_LED_PIN);
    GPIOC->OSPEEDR |= (3U << (BLUE_LED_PIN * 2));
    GPIOC->BSRR     = (1U << BLUE_LED_PIN);  // Set HIGH → LED off
    
    // --- Green LED (PC14, active HIGH) ---
    GPIOC->MODER &= ~(3U << (GREEN_LED_PIN * 2));
    GPIOC->MODER |=  (1U << (GREEN_LED_PIN * 2));
    GPIOC->OTYPER &= ~(1U << GREEN_LED_PIN);
    GPIOC->OSPEEDR |= (3U << (GREEN_LED_PIN * 2));
    GPIOC->BSRR     = (1U << (GREEN_LED_PIN + 16)); // Set LOW → LED off
}

// ----------------------------------------------------------------------------
// ADC1 INITIALIZATION — FSR SENSOR (PA0)
// ----------------------------------------------------------------------------
void ADC1_Init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;  // Enable ADC1 clock
    
    ADC1->CR2 = 0;                        // Reset control register
    
    ADC1->SMPR2 |= (5U << ADC_SMPR2_SMP0_Pos);  // 56 cycles sampling time
    ADC1->SQR3 = 0;                               // Use Channel 0
    ADC1->CR1 |= ADC_CR1_RES_0;                  // 12-bit resolution
    ADC1->CR2 |= ADC_CR2_ADON;                   // ADC on
}

// ----------------------------------------------------------------------------
// TIM1 INITIALIZATION — FREE-RUNNING 1MHz COUNTER FOR ECHO TIMING
// ----------------------------------------------------------------------------
void TIM1_Init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;   // Enable TIM1
    
    TIM1->PSC = 72 - 1;                   // 72MHz → 1MHz (1µs)
    TIM1->ARR = 0xFFFF;                   // Max period
    TIM1->CR1 |= TIM_CR1_CEN;             // Enable counter
}

// ----------------------------------------------------------------------------
// USART2 INITIALIZATION — DEFAULT 9600 BAUD FOR HC-05 BLUETOOTH
// ----------------------------------------------------------------------------
void USART2_Init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    
    USART2->BRR = 0xEA6;  // Precomputed for 9600 baud at 36MHz APB1
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

// ----------------------------------------------------------------------------
// UART SEND ONE CHARACTER
// ----------------------------------------------------------------------------
void USART2_SendChar(char c) {
    while(!(USART2->SR & USART_SR_TXE));  // Wait for TX buffer empty
    USART2->DR = c;
}

// ----------------------------------------------------------------------------
// UART SEND STRING (NULL TERMINATED)
// ----------------------------------------------------------------------------
void USART2_SendString(const char* str) {
    while(*str) USART2_SendChar(*str++);
}

// ----------------------------------------------------------------------------
// UART SEND NUMBER AS TEXT
// ----------------------------------------------------------------------------
void USART2_SendNumber(uint16_t num) {
    char buffer[6];
    uint8_t i = 0, j;
    
    if(num == 0) {
        USART2_SendChar('0');
        return;
    }
    
    while(num > 0) {
        buffer[i++] = (num % 10) + '0';
        num /= 10;
    }
    for(j = i; j > 0; j--) USART2_SendChar(buffer[j-1]);
}

// ----------------------------------------------------------------------------
// MICROSECOND + MILLISECOND DELAYS
// ----------------------------------------------------------------------------
void delay_us(uint16_t us) {
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * (SystemCoreClock / 1000000);
    while ((DWT->CYCCNT - start) < cycles);
}

void delay_ms(uint32_t ms) {
    uint32_t start = HAL_GetTick();
    while((HAL_GetTick() - start) < ms);
}

// ----------------------------------------------------------------------------
// LED CONTROL — SIMPLE ON/OFF FUNCTIONS
// ----------------------------------------------------------------------------
void BLUE_LED_ON(void) {
    GPIOC->BSRR = (1U << (BLUE_LED_PIN + 16));  // LOW → LED ON
}

void BLUE_LED_OFF(void) {
    GPIOC->BSRR = (1U << BLUE_LED_PIN);         // HIGH → OFF
}

void GREEN_LED_ON(void) {
    GPIOC->BSRR = (1U << GREEN_LED_PIN);        // HIGH → ON
}

void GREEN_LED_OFF(void) {
    GPIOC->BSRR = (1U << (GREEN_LED_PIN + 16)); // LOW → OFF
}

// --------------------------------------------------------------------
// Get Distance from Ultrasonic Sensor
// HC-SR04 timing:
//  - Send 10 µs TRIG pulse
//  - Wait for ECHO to go HIGH
//  - Measure pulse width while ECHO is HIGH
//  - Convert pulse duration to distance (cm)
// --------------------------------------------------------------------
uint16_t getDistance(void) {
    uint32_t pMillis;         // Timestamp used for timeout protection
    uint32_t pulse_us = 0;    // Pulse width in microseconds
    uint16_t dist = 0;        // Final computed distance (cm)
    
    // ---- Generate trigger pulse (10 µs) ----
    GPIOA->BSRR = (1U << TRIG_PIN);   // Set TRIG HIGH
    TIM1->CNT = 0;                    // Reset timer counter
    while(TIM1->CNT < 10);            // Wait ~10 µs
    GPIOA->BSRR = (1U << (TRIG_PIN + 16)); // Set TRIG LOW (reset bit)
    
    // ---- Wait for ECHO to go HIGH ----
    pMillis = HAL_GetTick();  
    while(!(GPIOA->IDR & (1U << ECHO_PIN)) && ((HAL_GetTick() - pMillis) < 10));  
    Value1 = TIM1->CNT;  // Record timer count when ECHO goes HIGH
    
    // ---- Wait for ECHO to go LOW ----
    pMillis = HAL_GetTick();
    while((GPIOA->IDR & (1U << ECHO_PIN)) && ((HAL_GetTick() - pMillis) < 50));
    Value2 = TIM1->CNT;  // Record timer count when ECHO goes LOW
    
    // ---- Compute distance ----
    if(Value2 >= Value1) {
        pulse_us = Value2 - Value1;             // Pulse width
        dist = (uint16_t)((pulse_us * 34) / 2000); // Convert to cm (speed of sound)
    } else {
        dist = 0;  // Invalid measurement
    }
    
    return dist;
}

// --------------------------------------------------------------------
// Get FSR State (Force Detection)
// Uses ADC to measure pressure/force applied on the sensor.
// Returns one of: FSR_HIGH, FSR_LOW, or FSR_NORMAL.
// --------------------------------------------------------------------
fsr_state_t getFSRState(void) {
    ADC1->CR2 |= ADC_CR2_SWSTART;        // Start ADC conversion
    while(!(ADC1->SR & ADC_SR_EOC));     // Wait until conversion finishes
    fsr_adc_value = (uint16_t)ADC1->DR;  // Read ADC result (0–4095)
    
    // Compare ADC value against thresholds
    if(fsr_adc_value > FSR_THRESHOLD) {
        return FSR_HIGH;
    } else if(fsr_adc_value < FSR_LOW_THRESHOLD) {
        return FSR_LOW;
    } else {
        return FSR_NORMAL;
    }
}

// --------------------------------------------------------------------
// Handle Non-Blocking Blink Sequence (Ultrasonic Triggered)
// Uses "blink_active", "blink_phase_on", and timer stamps to blink
// GREEN LED without blocking the CPU.
// --------------------------------------------------------------------
void handle_blink_sequence(uint32_t now) {
    uint32_t phase_elapsed;
    
    if(!blink_active) return;   // No blinking needed
    
    phase_elapsed = now - blink_phase_start_ms;  // Time in current phase
    
    // -------- LED ON phase --------
    if(blink_phase_on) {
        if(phase_elapsed >= BLINK_ON_MS) {
            GREEN_LED_OFF();
            blink_phase_on = false;
            blink_phase_start_ms = now; // Move to OFF phase
        }
    }
    // -------- LED OFF phase --------
    else {
        if(phase_elapsed >= BLINK_OFF_MS) {
            blink_pulses_done++;  // Count completed pulse
            
            // Start next blink cycle
            if(blink_pulses_done < BLINK_PULSES) {
                GREEN_LED_ON();
                blink_phase_on = true;
                blink_phase_start_ms = now;
            } 
            // No more pulses → end blink sequence
            else {
                blink_active = false;
                blink_phase_on = false;
                blink_phase_start_ms = 0;
                last_blink_time_ms = now;  // For blink-suppression timer
                GREEN_LED_OFF();
            }
        }
    }
}

// --------------------------------------------------------------------
// Handle Non-Blocking FSR Blink Sequence
// Blinks BLUE LED when force is detected (FSR_HIGH).
// --------------------------------------------------------------------
void handle_fsr_blink(uint32_t now) {
    uint32_t phase_elapsed;
    
    if(!fsr_blink_active) return;  // No FSR blinking requested
    
    phase_elapsed = now - blink_phase_start_ms;
    
    // -------- LED ON phase --------
    if(blink_phase_on) {
        if(phase_elapsed >= FSR_BLINK_ON_MS) {
            BLUE_LED_OFF();
            blink_phase_on = false;
            blink_phase_start_ms = now;
        }
    }
    // -------- LED OFF phase --------
    else {
        if(phase_elapsed >= FSR_BLINK_OFF_MS) {
            BLUE_LED_ON();
            blink_phase_on = true;
            blink_phase_start_ms = now;
        }
    }
}

// --------------------------------------------------------------------
// Track total food dispensed and notify when threshold is reached.
// Called only when FSR_HIGH (force detected).
// --------------------------------------------------------------------
void check_food_shortage(void) {
    static uint16_t total_dispensed = 0;  // Tracks total grams dispensed
    
    total_dispensed += FOOD_DISPENSE_GRAMS;  // Add fixed amount
    
    // If dispensed amount reaches capacity, send alert
    if(total_dispensed >= FOOD_TOTAL_CAPACITY_GRAMS) {
        USART2_SendString("ALERT: Food shortage! Replace new food.\r\n");
        total_dispensed = 0;  // Reset counter
    }
}

// --------------------------------------------------------------------
// Send Bluetooth Alert via HC-05
// Sends formatted status updates depending on:
//   - Ultrasonic zone
//   - FSR reading state
// --------------------------------------------------------------------
void send_bluetooth_alert(zone_t zone, uint16_t distance, fsr_state_t fsr) {
    USART2_SendString("\r\n==== SYSTEM ALERT ====\r\n");
    
    // ---- FSR HIGH: strong force detected ----
    if(fsr == FSR_HIGH) {
        USART2_SendString("Status: *** FORCE DETECTED ***\r\n");
        USART2_SendString("FSR Reading: ");
        USART2_SendNumber(fsr_adc_value);
        USART2_SendString(" (above threshold ");
        USART2_SendNumber(FSR_THRESHOLD);
        USART2_SendString(")\r\n");
        USART2_SendString("Action: Blue LED Blinking\r\n");
        USART2_SendString("Dispensing 250 grams of food.\r\n");
        check_food_shortage();
    }
    
    // ---- FSR LOW: abnormally low force ----
    else if(fsr == FSR_LOW) {
        USART2_SendString("Status: *** LOW FSR READING ***\r\n");
        USART2_SendString("FSR Reading: ");
        USART2_SendNumber(fsr_adc_value);
        USART2_SendString(" (below threshold ");
        USART2_SendNumber(FSR_LOW_THRESHOLD);
        USART2_SendString(")\r\n");
        USART2_SendString("Action: Check force sensor or weight.\r\n");
    }
    
    // ---- Safe distance zone ----
    else if(zone == ZONE_SAFE) {
        USART2_SendString("Status: SAFE ZONE\r\n");
        USART2_SendString("Distance: ");
        USART2_SendNumber(distance);
        USART2_SendString(" cm\r\n");
        USART2_SendString("Action: Blue LED ON\r\n");
    }
    
    // ---- Object detected nearby ----
    else if(zone == ZONE_NEAR_OR_CRITICAL) {
        USART2_SendString("Status: *** OBJECT DETECTED ***\r\n");
        USART2_SendString("Distance: ");
        USART2_SendNumber(distance);
        USART2_SendString(" cm (NEAR/CRITICAL)\r\n");
        USART2_SendString("Action: Green LED Blinking\r\n");
        USART2_SendString("WARNING: Object too close!\r\n");
    }
    
    // ---- Anything else ----
    else {
        USART2_SendString("Status: INVALID\r\n");
        USART2_SendString("Distance: ");
        USART2_SendNumber(distance);
        USART2_SendString(" cm\r\n");
    }
    
    USART2_SendString("======================\r\n");
}

// --------------------------------------------------------------------
// Update Zone Logic and LED Behavior
// This function:
//   - Runs FSR handling (priority)
//   - Runs ultrasonic zone checks
//   - Starts/stops blinking sequences
//   - Sends Bluetooth updates on zone/FSR transitions
// --------------------------------------------------------------------
void update_zone_logic(zone_t cur_zone, uint32_t now) {
    static bool zone_change_notified = false;   // Prevent repeated alerts
    static fsr_state_t prev_fsr_state = FSR_NORMAL;
    
    // ================================================================
    // 1. FSR Detection (HIGH force gets absolute priority)
    // ================================================================
    fsr_state = getFSRState();
    
    // ---- Force detected ----
    if(fsr_state == FSR_HIGH && prev_fsr_state != FSR_HIGH) {
        if(!fsr_blink_active) {
            fsr_blink_active = true;    // Start FSR blink
            blink_phase_on = true;
            blink_phase_start_ms = now;
            BLUE_LED_ON();
            send_bluetooth_alert(cur_zone, Distance, FSR_HIGH);
        }
    }
    
    // ---- Very low force ----
    else if(fsr_state == FSR_LOW && prev_fsr_state != FSR_LOW) {
        fsr_blink_active = false;  // Stop FSR blink
        BLUE_LED_OFF();
        send_bluetooth_alert(cur_zone, Distance, FSR_LOW);
    }
    
    // ---- Leaving high-force condition ----
    else if(fsr_state != FSR_HIGH && prev_fsr_state == FSR_HIGH) {
        fsr_blink_active = false;
        BLUE_LED_OFF();
    }
    
    // ================================================================
    // 2. Ultrasonic Logic (only when not in FSR_HIGH)
    // ================================================================
    if(fsr_state != FSR_HIGH) {
        
        // ---- Entering NEAR/CRITICAL zone ----
        if(cur_zone == ZONE_NEAR_OR_CRITICAL && prev_zone != ZONE_NEAR_OR_CRITICAL) {
            
            // Only blink if enough time passed since last blink
            if((now - last_blink_time_ms) >= BLINK_SUPPRESS_MS && !blink_active) {
                blink_active = true;
                blink_phase_on = true;
                blink_phase_start_ms = now;
                blink_pulses_done = 0;
                GREEN_LED_ON();
                
                send_bluetooth_alert(cur_zone, Distance, FSR_NORMAL);
                zone_change_notified = true;
            }
        }
        
        // ---- Entering SAFE zone ----
        if(cur_zone == ZONE_SAFE && prev_zone != ZONE_SAFE && !zone_change_notified) {
            send_bluetooth_alert(cur_zone, Distance, FSR_NORMAL);
            zone_change_notified = true;
        }
        
        // Reset zone-change flag if zone changed
        if(cur_zone != prev_zone) {
            zone_change_notified = false;
        }
        
        // ---- Blue LED logic ----
        // ON when SAFE (unless LOW FSR)
        if(cur_zone == ZONE_SAFE && fsr_state != FSR_LOW) {
            BLUE_LED_ON();
        } 
        // OFF in NEAR zone or invalid zone
        else if(fsr_state != FSR_LOW) {
            BLUE_LED_OFF();
        }
    }
    
    // ================================================================
    // 3. Run non-blocking blink handlers
    // ================================================================
    handle_blink_sequence(now);
    handle_fsr_blink(now);
    
    // ================================================================
    // 4. Save previous states for next call
    // ================================================================
    prev_zone = cur_zone;
    prev_fsr_state = fsr_state;
}

// --------------------------------------------------------------------
// MAIN PROGRAM LOOP
// Initializes all peripherals, then continuously:
//   - Reads distance
//   - Determines zone
//   - Updates logic and LEDs
// --------------------------------------------------------------------
int main(void) {
    zone_t cur_zone;
    uint32_t now;
    
    // ---- Initialize all system modules ----
    SystemClock_Config();
    DWT_Init();
    SysTick_Init();
    GPIO_Init();
    ADC1_Init();
    TIM1_Init();
    USART2_Init();
    
    __enable_irq();  // Enable global interrupts
    
    BLUE_LED_OFF();
    GREEN_LED_OFF();
    
    // ---- Startup banner ----
    delay_ms(1000);  
    USART2_SendString("\r\n\r\n");
    USART2_SendString("*********************************\r\n");
    USART2_SendString("  HC-SR04 & FSR System\r\n");
    USART2_SendString("  Bluetooth Monitoring Active\r\n");
    USART2_SendString("*********************************\r\n");
    USART2_SendString("System Ready!\r\n\r\n");
    
    // ================================================================
    // Main Loop
    // ================================================================
    while(1) {
        
        // --- Get ultrasonic measurement ---
        Distance = getDistance();
        
        // --- Determine zone classification ---
        if(Distance == 0) {
            cur_zone = ZONE_INVALID;
        } else if(Distance <= NEAR_THRESHOLD_CM) {
            cur_zone = ZONE_NEAR_OR_CRITICAL;
        } else if(Distance > SAFE_THRESHOLD_CM) {
            cur_zone = ZONE_SAFE;
        } else {
            cur_zone = ZONE_INVALID;
        }
        
        now = HAL_GetTick();  // Current time in ms
        
        // --- Update all LED + alert logic ---
        update_zone_logic(cur_zone, now);
        
        // --- Small delay to reduce CPU usage ---
        delay_ms(20);
    }
}

