Autonomous Surveillance Robot — Embedded Firmware
Real-time embedded firmware for a autonomous surveillance robot built on the TM4C123GH6PM (ARM Cortex-M4) microcontroller. Written entirely in bare-metal Embedded C — no RTOS, no HAL. All peripherals configured via direct register-level programming referencing the TM4C123GH6PM datasheet.

Hardware Platform
ComponentDetailsMicrocontrollerTI TM4C123GH6PM (ARM Cortex-M4, 40 MHz)Development BoardEK-TM4C123GXL (Tiva C LaunchPad)IDETI Code Composer Studio (CCS)MotorsDual DC motors via DRV8833 motor driverIR ReceiverNEC protocol IR remote receiverUltrasonic SensorHC-SR04 (obstacle detection)PIR SensorPassive Infrared motion detection

Features
NEC IR Protocol Decoder
Decodes NEC IR remote commands using Wide Timer 3B in edge-time capture mode. The ISR measures the time between falling edges to classify each pulse as a preamble, logic-0, or logic-1 bit based on pulse width thresholds read from datasheet timing diagrams. Resolves a real timing ambiguity — missed commands caused by overlapping pulse width ranges — by systematically analyzing captured values and tuning ISR thresholds.

Supported IR commands:
Forward, Reverse, Turn CW, Turn CCW, Stop
Autonomous Navigation ON / OFF

Dual PWM Motor Control
Two independent PWM modules (PWM0 and PWM1) drive 4 motor output pins across two motor channels. Variable duty cycle controls motor speed. Motor direction is set by toggling complementary PWM compare registers (CMPA/CMPB).
Wheel Encoder (Distance & Speed Tracking)
GPIO interrupts on Port E (PE2, PE3) detect encoder pulses from both wheels. Hardware debounce uses one-shot Timer 1A and Timer 2A — each encoder edge disables its interrupt and starts a timer; the interrupt re-enables only after the timer expires, filtering out mechanical bounce.
Encoder counts are used to compute rotations and stop the robot after traveling a specified distance.
UART Command-Line Interface
A full serial CLI over UART0 (115,200 baud, 8N1) lets you control the robot at runtime without re-flashing firmware. Includes:
Custom getsUart0() — reads characters with backspace support
parseFields() — tokenizes input into typed fields (alpha / numeric / delimiter)
isCommand() — matches command strings with minimum argument validation
getFieldString() / getFieldInteger() — field accessors by index

Supported commands:
forward <speed> <distance>   — move forward at speed (mm/min) for distance (mm)
reverse <speed> <distance>   — move reverse
forward <speed>              — continuous forward at speed
reverse <speed>              — continuous reverse
cw <angle>                   — rotate clockwise by angle (degrees)
ccw <angle>                  — rotate counter-clockwise by angle (degrees)
stop                         — stop all motors
HC-SR04 Ultrasonic Obstacle Detection
Wide Timer 1A in edge-time capture mode measures the echo pulse duration on both rising and falling edges. Distance is computed from pulse width in microseconds using the speed of sound formula. The measured distance feeds the autonomous navigation logic.

Autonomous Navigation Mode
The robot performs a sweep — rotating in 45° increments across 9 positions, recording ultrasonic distance at each step. It identifies the direction with the greatest clearance and drives toward it. Triggered by IR remote or UART command.
PIR Motion Detection
Port B GPIO reads a PIR sensor; the green LED activates when motion is detected in the main loop.

Firmware Architecture
main()
├── initHw()              — GPIO, PWM, clock, LED, motor pin setup
├── initUart0()           — UART0 at 115200 baud
├── enableTimerMode()     — Wide Timer 3B (IR), Wide Timer 1A (ultrasonic echo)
├── initKb()              — GPIO interrupts (wheel encoders), Timer 1A/2A (debounce)
│
├── ISRs
│   ├── IR_ISR()          — Wide Timer 3B capture: NEC IR decoding
│   ├── ECHO_ISR()        — Wide Timer 1A capture: ultrasonic distance
│   ├── GPIOE_Wheels_Handler() — encoder pulse counting
│   ├── Timer1A_func()    — left wheel debounce timer
│   └── Timer2A_func()    — right wheel debounce timer
│
└── Main loop
    ├── PIR polling
    ├── SW1 → UART CLI mode
    └── IR command dispatch → checkingIR()

Register-Level Peripheral Configuration
All peripherals initialized directly via memory-mapped registers — no driver libraries used:

GPIO: SYSCTL_RCGCGPIO_R, GPIO_PORTx_DIR_R, GPIO_PORTx_DEN_R, GPIO_PORTx_AFSEL_R, GPIO_PORTx_PCTL_R
PWM: SYSCTL_RCGCPWM_R, PWM0_3_CTL_R, PWM0_3_GENA/B_R, PWM0_3_LOAD_R, PWM0_3_CMPA/B_R
Timers: TIMERx_CFG_R, TIMERx_TAMR_R, TIMERx_TAILR_R, TIMERx_IMR_R
Wide Timers: WTIMERx_CFG_R, WTIMERx_TBMR_R, WTIMERx_CTL_R, WTIMERx_IMR_R
NVIC: NVIC_EN0_R, NVIC_EN3_R for interrupt enable


Project Structure
LAB8/
├── LAB8_LAKSHMI_HEMASWI_CHAVA.c   — main firmware (all logic, ISRs, CLI)
├── clock.c / clock.h               — system clock initialization (40 MHz PLL)
├── uart0.c / uart0.h               — UART0 driver
├── wait.h / wait.s                 — cycle-accurate delay (assembly)
├── tm4c123gh6pm.h                  — full register map header
├── tm4c123gh6pm_startup_ccs.c      — CCS interrupt vector table
└── tm4c123gh6pm.cmd                — linker command file

Tools Used

TI Code Composer Studio (CCS)
TM4C123GH6PM Datasheet (for register-level configuration)
PuTTY (serial terminal for UART CLI testing)
Oscilloscope (IR signal capture and PWM verification)
Soldering iron (hardware assembly)
