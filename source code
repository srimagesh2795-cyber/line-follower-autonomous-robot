/*******************************************************************************
 *  Autonomous Line Follower Robot  -  MSP432P401R (MSP-EXP432P401R LaunchPad)
 *
 *  Toolchain : Code Composer Studio / Keil / IAR (uses CMSIS "msp.h" only)
 *
 *  Features
 *   - Runs at 48 MHz (DCO) with correct VCORE / flash wait-state setup
 *   - Watchdog held/stopped, 1 ms SysTick time base
 *   - Sensor debouncing (N consecutive identical samples required)
 *   - Table-driven motor state machine (same truth table as original sketch)
 *   - Lost-line recovery: keeps last valid motion for a limited time, then stops
 *   - Fail-safe: outputs forced LOW (motors off) at start-up and on stop
 *   - Motor outputs updated through a single function (no glitchy bit-by-bit
 *     writes spread over time)
 *   - Status LED on P1.0 (blinks = line found, off = stopped/lost)
 *
 *  Pin map (kept identical to your original code)
 *   Left  sensor  -> P1.3  (input)
 *   Right sensor  -> P1.4  (input, shares on-board button S2)
 *   Motor driver  -> bit0 = P1.5, bit1 = P2.0, bit2 = P2.1, bit3 = P2.2
 *                    (P2.0-P2.2 are the on-board RGB LED, so they also give
 *                     you visual feedback of motor commands)
 *
 *  Motor nibble (bit3..bit0) as in the original code
 *       FORWARD = 0x05   LEFT = 0x06   RIGHT = 0x09   STOP = 0x00
 ******************************************************************************/

#include "msp.h"
#include <stdint.h>
#include <stdbool.h>

/* ------------------------------ Configuration ----------------------------- */

#define SYSTEM_CLOCK_HZ        48000000UL

/* Set to 1 if your IR sensors output LOW when they see the line/target */
#define SENSOR_ACTIVE_LOW      0

/* Set to 1 for active-low motor driver inputs (inverts all four outputs) */
#define MOTOR_ACTIVE_LOW       0

/* Number of consecutive identical 1 ms samples needed to accept a change */
#define DEBOUNCE_SAMPLES       5

/* When both sensors give the "stop" code, keep the last move this long (ms).
   Set to 0 to stop immediately like the original code.                      */
#define LOST_LINE_TIMEOUT_MS   250

/* ------------------------------ Motor codes ------------------------------- */

#define MOTOR_STOP     0x00
#define MOTOR_RIGHT    0x09
#define MOTOR_LEFT     0x06
#define MOTOR_FORWARD  0x05

/* Index = (left_sensor << 1) | right_sensor  (same table as the original) */
static const uint8_t motor_table[4] = {
    MOTOR_STOP,     /* 00 : no sensor active  -> lost line / stop */
    MOTOR_RIGHT,    /* 01 : right only                            */
    MOTOR_LEFT,     /* 10 : left only                             */
    MOTOR_FORWARD   /* 11 : both active       -> straight         */
};

/* ------------------------------ Pin masks --------------------------------- */

#define L_SENSOR_BIT   BIT3          /* P1.3 */
#define R_SENSOR_BIT   BIT4          /* P1.4 */
#define M0_BIT         BIT5          /* P1.5 */
#define M1_BIT         BIT0          /* P2.0 */
#define M2_BIT         BIT1          /* P2.1 */
#define M3_BIT         BIT2          /* P2.2 */
#define STATUS_LED     BIT0          /* P1.0 (red LED1) */

#define P2_MOTOR_MASK  (M1_BIT | M2_BIT | M3_BIT)

/* ------------------------------ Globals ----------------------------------- */

static volatile uint32_t g_ms_ticks = 0;   /* incremented in SysTick ISR */

/* ------------------------------ Prototypes -------------------------------- */

static void clock_init_48mhz(void);
static void gpio_init(void);
static void systick_init(void);
static uint8_t read_sensors_raw(void);
static void motor_write(uint8_t cmd);

/* ------------------------------ Main -------------------------------------- */

int main(void)
{
    WDT_A->CTL = WDT_A_CTL_PW | WDT_A_CTL_HOLD;   /* stop watchdog */

    gpio_init();                 /* outputs low first => motors off */
    clock_init_48mhz();
    systick_init();
    __enable_irq();

    uint8_t  stable_sense   = 0;         /* debounced sensor code      */
    uint8_t  candidate      = 0;         /* value being validated      */
    uint8_t  candidate_cnt  = 0;
    uint8_t  last_move      = MOTOR_STOP;/* last valid non-stop command*/
    uint32_t lost_since_ms  = 0;
    uint32_t last_tick      = g_ms_ticks;
    uint32_t led_timer      = 0;

    motor_write(MOTOR_STOP);

    while (1)
    {
        /* run the control loop exactly once every 1 ms */
        if (g_ms_ticks == last_tick)
            continue;
        last_tick = g_ms_ticks;

        /* ---------------- 1. Debounce sensors ---------------- */
        uint8_t raw = read_sensors_raw();

        if (raw == candidate) {
            if (candidate_cnt < DEBOUNCE_SAMPLES)
                candidate_cnt++;
        } else {
            candidate     = raw;
            candidate_cnt = 1;
        }

        if (candidate_cnt >= DEBOUNCE_SAMPLES) {
            if (stable_sense != candidate) {
                stable_sense = candidate;
                if (stable_sense == 0)
                    lost_since_ms = last_tick;      /* line just lost */
            }
        }

        /* ---------------- 2. Decide motor command ------------- */
        uint8_t cmd = motor_table[stable_sense];

        if (cmd != MOTOR_STOP) {
            last_move = cmd;                         /* remember direction */
        } else {
            /* lost line: coast on last move for a limited time */
            if (LOST_LINE_TIMEOUT_MS > 0 &&
                last_move != MOTOR_STOP &&
                (last_tick - lost_since_ms) < LOST_LINE_TIMEOUT_MS)
            {
                cmd = last_move;
            } else {
                cmd = MOTOR_STOP;
                last_move = MOTOR_STOP;
            }
        }

        /* ---------------- 3. Drive outputs -------------------- */
        motor_write(cmd);

        /* ---------------- 4. Status LED ----------------------- */
        if (cmd == MOTOR_STOP) {
            P1->OUT &= ~STATUS_LED;
        } else if (++led_timer >= 100) {             /* 5 Hz blink */
            led_timer = 0;
            P1->OUT ^= STATUS_LED;
        }
    }
}

/* ------------------------------ Functions --------------------------------- */

/* Read both sensors, return code (L<<1)|R with polarity normalised. */
static uint8_t read_sensors_raw(void)
{
    uint8_t in = P1->IN;
    uint8_t l = (in & L_SENSOR_BIT) ? 1 : 0;
    uint8_t r = (in & R_SENSOR_BIT) ? 1 : 0;

#if SENSOR_ACTIVE_LOW
    l ^= 1;
    r ^= 1;
#endif
    return (uint8_t)((l << 1) | r);
}

/* Apply a 4-bit motor command to P1.5, P2.0, P2.1, P2.2 */
static void motor_write(uint8_t cmd)
{
#if MOTOR_ACTIVE_LOW
    cmd = (~cmd) & 0x0F;
#endif
    /* Port 2 first (3 pins in one write), then P1.5 */
    uint8_t p2 = P2->OUT & ~P2_MOTOR_MASK;
    p2 |= (uint8_t)(((cmd >> 1) & 0x07) << 0);   /* bits1..3 -> P2.0..P2.2 */
    P2->OUT = p2;

    if (cmd & 0x01) P1->OUT |=  M0_BIT;
    else            P1->OUT &= ~M0_BIT;
}

static void gpio_init(void)
{
    /* Port 1 : P1.0 LED, P1.5 motor = outputs; P1.3, P1.4 = inputs */
    P1->SEL0 = 0x00;
    P1->SEL1 = 0x00;
    P1->DIR  = STATUS_LED | M0_BIT;
    P1->OUT  = 0x00;
    P1->DIR &= ~(L_SENSOR_BIT | R_SENSOR_BIT);
    P1->REN &= ~(L_SENSOR_BIT | R_SENSOR_BIT);   /* sensor modules drive the line */

    /* Port 2 : P2.0-P2.2 motor outputs, start LOW */
    P2->SEL0 = 0x00;
    P2->SEL1 = 0x00;
    P2->DIR |= P2_MOTOR_MASK;
    P2->OUT &= ~P2_MOTOR_MASK;
}

static void clock_init_48mhz(void)
{
    /* Move core to VCORE1 (needed for 48 MHz) */
    while (PCM->CTL1 & PCM_CTL1_PMR_BUSY);
    PCM->CTL0 = PCM_CTL0_KEY_VAL | PCM_CTL0_AMR_1;
    while (PCM->CTL1 & PCM_CTL1_PMR_BUSY);

    /* 1 flash wait state on both banks */
    FLCTL->BANK0_RDCTL = (FLCTL->BANK0_RDCTL & ~FLCTL_BANK0_RDCTL_WAIT_MASK)
                         | FLCTL_BANK0_RDCTL_WAIT_1;
    FLCTL->BANK1_RDCTL = (FLCTL->BANK1_RDCTL & ~FLCTL_BANK1_RDCTL_WAIT_MASK)
                         | FLCTL_BANK1_RDCTL_WAIT_1;

    /* DCO = 48 MHz, MCLK source = DCO, no divider */
    CS->KEY  = CS_KEY_VAL;
    CS->CTL0 = 0;
    CS->CTL0 = CS_CTL0_DCORSEL_5;
    CS->CTL1 = (CS->CTL1 & ~(CS_CTL1_SELM_MASK | CS_CTL1_DIVM_MASK))
               | CS_CTL1_SELM_3;
    CS->KEY  = 0;
}

static void systick_init(void)
{
    SysTick->LOAD = (SYSTEM_CLOCK_HZ / 1000UL) - 1;   /* 1 ms */
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk   |
                    SysTick_CTRL_ENABLE_Msk;
}

void SysTick_Handler(void)
{
    g_ms_ticks++;
}
