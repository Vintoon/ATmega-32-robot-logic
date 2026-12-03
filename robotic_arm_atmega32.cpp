/*
 * ============================================================================
 *  Automatic Robotic Arm Controller  -  ATmega32
 * ============================================================================
 *  - 6 hobby servos (base, shoulder, elbow, wrist pitch, wrist roll, gripper)
 *  - Servo pulses generated in hardware-timed interrupts (Timer1, CTC mode),
 *    so all 6 servos run at the same time from a single timer, on any pins.
 *  - 1 ms system tick from Timer0 (millis-style timing).
 *  - Smooth, eased (smoothstep) joint interpolation between poses.
 *  - Pre-programmed pick-and-place sequence that loops automatically.
 *  - Start/Pause button and status LED.
 *
 *  WIRING (ATmega32, 16 MHz external crystal)
 *  ---------------------------------------------------------------------------
 *   PA0 -> Servo 0  Base rotation   (signal)
 *   PA1 -> Servo 1  Shoulder        (signal)
 *   PA2 -> Servo 2  Elbow           (signal)
 *   PA3 -> Servo 3  Wrist pitch     (signal)
 *   PA4 -> Servo 4  Wrist roll      (signal)
 *   PA5 -> Servo 5  Gripper         (signal)
 *   PB0 -> Status LED (through 330 ohm resistor to GND)
 *   PD2 -> Push button to GND (internal pull-up used)  : Start / Pause
 *
 *   IMPORTANT: power the servos from a SEPARATE 5-6 V supply (>= 3 A for six
 *   servos). Connect the supply GND to the ATmega32 GND. Never power servos
 *   from the microcontroller's regulator.
 *
 *  FUSES: set for external crystal 16 MHz (e.g. avrdude -U lfuse:w:0xFF:m
 *         -U hfuse:w:0xC9:m). If you use the internal 8 MHz oscillator,
 *         change F_CPU to 8000000UL and TICKS_PER_US to 1.
 *
 *  BUILD:
 *    avr-g++ -mmcu=atmega32 -DF_CPU=16000000UL -Os -o arm.elf robotic_arm_atmega32.cpp
 *    avr-objcopy -O ihex -R .eeprom arm.elf arm.hex
 *    avrdude -c usbasp -p m32 -U flash:w:arm.hex
 * ============================================================================
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdint.h>

/* ------------------------------ Configuration ----------------------------- */

#define NUM_SERVOS      6
#define NUM_SLOTS       8                 // 8 slots x 2.5 ms = 20 ms frame (50 Hz)

#define SERVO_PORT      PORTA
#define SERVO_DDR       DDRA              // servos on PA0..PA5

#define LED_PORT        PORTB
#define LED_DDR         DDRB
#define LED_PIN         PB0

#define BTN_PORT        PORTD
#define BTN_DDR         DDRD
#define BTN_PINREG      PIND
#define BTN_PIN         PD2

#define AUTO_START      1                 // 1 = start moving on power-up, 0 = wait for button

/* Timer1 prescaler 8 -> 16 MHz / 8 = 2 MHz -> 2 ticks per microsecond */
#define TICKS_PER_US    2
#define SLOT_TICKS      (2500UL * TICKS_PER_US)   // 2.5 ms per servo slot

#define PULSE_MIN_US    600               // pulse at 0 degrees   (adjust per servo)
#define PULSE_MAX_US    2400              // pulse at 180 degrees (adjust per servo)

/* Joint indices */
enum Joint { BASE = 0, SHOULDER, ELBOW, WRIST_PITCH, WRIST_ROLL, GRIPPER };

/* Per-joint safe limits in degrees (protect your mechanics!) */
static const uint8_t LIMIT_MIN[NUM_SERVOS] = {  0,  15,  10,  0,  0, 20 };
static const uint8_t LIMIT_MAX[NUM_SERVOS] = {180, 165, 170, 180, 180, 120 };

/* ------------------------------ Global state ------------------------------ */

static volatile uint16_t servoTicks[NUM_SERVOS];   // pulse width in timer ticks
static volatile uint32_t sysMillis = 0;            // 1 ms counter
static float currentAngle[NUM_SERVOS];             // last commanded angle
static bool  running = AUTO_START;

/* ------------------------------ Timer0 : 1 ms ----------------------------- */

ISR(TIMER0_COMP_vect)
{
    sysMillis++;
}

static uint32_t millis(void)
{
    uint32_t m;
    uint8_t s = SREG;
    cli();
    m = sysMillis;
    SREG = s;
    return m;
}

static void timer0Init(void)
{
    TCCR0  = (1 << WGM01) | (1 << CS01) | (1 << CS00);  // CTC, prescaler 64
    OCR0   = (F_CPU / 64 / 1000) - 1;                   // 1 ms
    TIMSK |= (1 << OCIE0);
}

/* ------------------------- Timer1 : servo pulse engine -------------------- */
/*
 * The 20 ms frame is split in 8 slots of 2.5 ms. In slot n the pin of servo n
 * is raised for its pulse width, then lowered; the remainder of the slot is
 * idle. Slots 6 and 7 are empty and pad the frame to 20 ms.
 */

static volatile uint8_t slotIndex   = NUM_SLOTS - 1;
static volatile bool    pulseActive = false;

ISR(TIMER1_COMPA_vect)
{
    if (pulseActive) {
        /* End of pulse: pin low, wait out the rest of the slot */
        if (slotIndex < NUM_SERVOS) {
            SERVO_PORT &= ~(1 << slotIndex);
            OCR1A = (uint16_t)(SLOT_TICKS - servoTicks[slotIndex]);
        } else {
            OCR1A = (uint16_t)SLOT_TICKS;
        }
        pulseActive = false;
    } else {
        /* Start next slot */
        slotIndex++;
        if (slotIndex >= NUM_SLOTS) slotIndex = 0;

        if (slotIndex < NUM_SERVOS) {
            SERVO_PORT |= (1 << slotIndex);
            OCR1A = servoTicks[slotIndex];
            pulseActive = true;
        } else {
            OCR1A = (uint16_t)SLOT_TICKS;   // empty slot
            pulseActive = false;
        }
    }
}

static void timer1Init(void)
{
    TCCR1A = 0;
    TCCR1B = (1 << WGM12) | (1 << CS11);    // CTC (TOP = OCR1A), prescaler 8
    OCR1A  = 100;
    TCNT1  = 0;
    TIMSK |= (1 << OCIE1A);
}

/* ------------------------------ Servo helpers ----------------------------- */

static void setServoAngle(uint8_t ch, float angle)
{
    if (ch >= NUM_SERVOS) return;
    if (angle < LIMIT_MIN[ch]) angle = LIMIT_MIN[ch];
    if (angle > LIMIT_MAX[ch]) angle = LIMIT_MAX[ch];

    float us = PULSE_MIN_US + (angle / 180.0f) * (PULSE_MAX_US - PULSE_MIN_US);
    uint16_t ticks = (uint16_t)(us * TICKS_PER_US);

    uint8_t s = SREG;
    cli();
    servoTicks[ch] = ticks;         // 16-bit write protected from the ISR
    SREG = s;

    currentAngle[ch] = angle;
}

/* ------------------------- Button / LED / pause logic --------------------- */

static void setLed(bool on)
{
    if (on) LED_PORT |=  (1 << LED_PIN);
    else    LED_PORT &= ~(1 << LED_PIN);
}

/* Debounced falling-edge detection. Toggles run / pause. */
static void pollButton(void)
{
    static bool     lastRaw = true;
    static uint32_t lastChange = 0;
    bool raw = (BTN_PINREG & (1 << BTN_PIN)) != 0;   // true = released

    if (raw != lastRaw && (millis() - lastChange) > 30) {
        lastChange = millis();
        lastRaw = raw;
        if (!raw) {                                   // pressed
            running = !running;
        }
    }
    setLed(running);
}

/* Wait `ms` milliseconds; freezes the timer while paused. */
static void waitMs(uint32_t ms)
{
    uint32_t start = millis();
    while ((millis() - start) < ms) {
        pollButton();
        if (!running) {
            /* paused: hold position and extend the wait until resumed */
            uint32_t pausedAt = millis();
            while (!running) pollButton();
            start += (millis() - pausedAt);
        }
    }
}

/* ----------------------------- Motion planning ---------------------------- */

typedef struct {
    uint8_t angle[NUM_SERVOS];     // base, shoulder, elbow, wrist pitch, wrist roll, gripper
} Pose;

/* Smoothstep easing: slow start, fast middle, slow stop */
static float ease(float t)
{
    return t * t * (3.0f - 2.0f * t);
}

/* Move all joints simultaneously to `target` in `duration` ms. */
static void moveTo(const Pose &target, uint16_t duration)
{
    float startAngle[NUM_SERVOS];
    for (uint8_t i = 0; i < NUM_SERVOS; i++) startAngle[i] = currentAngle[i];

    uint32_t t0 = millis();
    uint32_t elapsed = 0;

    while (elapsed < duration) {
        pollButton();
        if (!running) {                         // pause in place
            uint32_t pausedAt = millis();
            while (!running) pollButton();
            t0 += (millis() - pausedAt);
        }

        elapsed = millis() - t0;
        float t = (elapsed >= duration) ? 1.0f : (float)elapsed / (float)duration;
        float k = ease(t);

        for (uint8_t i = 0; i < NUM_SERVOS; i++) {
            setServoAngle(i, startAngle[i] + ((float)target.angle[i] - startAngle[i]) * k);
        }
        waitMs(10);                             // ~100 updates per second
    }

    for (uint8_t i = 0; i < NUM_SERVOS; i++) setServoAngle(i, target.angle[i]);
}

/* ------------------------------ Taught poses ------------------------------ */
/*                       BASE  SHLDR ELBOW WR_P  WR_R  GRIP                  */
static const Pose POSE_HOME        = {{  90,  90,  90,  90,  90,  90 }};
static const Pose POSE_ABOVE_PICK  = {{  30, 110,  60,  80,  90,  30 }};   // open gripper
static const Pose POSE_AT_PICK     = {{  30, 140,  50,  70,  90,  30 }};
static const Pose POSE_GRIP_CLOSED = {{  30, 140,  50,  70,  90, 100 }};   // close gripper
static const Pose POSE_LIFT        = {{  30,  95,  80,  90,  90, 100 }};
static const Pose POSE_ABOVE_PLACE = {{ 150,  95,  80,  90,  90, 100 }};
static const Pose POSE_AT_PLACE    = {{ 150, 135,  55,  75,  90, 100 }};
static const Pose POSE_RELEASE     = {{ 150, 135,  55,  75,  90,  30 }};   // open gripper
static const Pose POSE_RETREAT     = {{ 150,  95,  80,  90,  90,  30 }};

/* --------------------------- Automatic sequence --------------------------- */

static void pickAndPlaceCycle(void)
{
    moveTo(POSE_ABOVE_PICK,   1500);    // approach object, gripper open
    moveTo(POSE_AT_PICK,       900);    // lower onto object
    waitMs(300);
    moveTo(POSE_GRIP_CLOSED,   600);    // grab
    waitMs(300);
    moveTo(POSE_LIFT,         1000);    // lift
    moveTo(POSE_ABOVE_PLACE,  1800);    // swing base to drop zone
    moveTo(POSE_AT_PLACE,      900);    // lower
    waitMs(300);
    moveTo(POSE_RELEASE,       600);    // let go
    waitMs(300);
    moveTo(POSE_RETREAT,       900);    // raise clear
    moveTo(POSE_HOME,         1600);    // return home
    waitMs(1000);
}

/* ---------------------------------- Main ---------------------------------- */

int main(void)
{
    /* I/O */
    SERVO_DDR |= (1 << NUM_SERVOS) - 1;                 // PA0..PA5 outputs
    SERVO_PORT &= ~((1 << NUM_SERVOS) - 1);
    LED_DDR   |= (1 << LED_PIN);
    BTN_DDR   &= ~(1 << BTN_PIN);
    BTN_PORT  |=  (1 << BTN_PIN);                       // pull-up

    /* Start from the home pose so there is no jump when pulses begin */
    for (uint8_t i = 0; i < NUM_SERVOS; i++) setServoAngle(i, POSE_HOME.angle[i]);

    timer0Init();
    timer1Init();
    sei();

    waitMs(1000);                                       // let servos reach home

    while (1) {
        if (running) {
            pickAndPlaceCycle();
        } else {
            pollButton();                               // idle until button pressed
        }
    }
    return 0;
}
