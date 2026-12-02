#include <stdint.h>
#include "tm4c123gh6pm.h"

/* ---- Settings: edit these ---- */
#define SHUNT_RESISTANCE  1.0f   // ohms: your real shunt value (0.5 if two 1-ohm in parallel)
#define INST_LIMIT        1.50f  // A: instant trip (fault / short) if above this for TRIP_COUNT loops
#define TRIP_COUNT        3      // consecutive loops (50 ms each) over the limit before tripping
#define PRINT_PERIOD_S    0.5f   // print every 0.5 s (printed value = average over that time)
#define SAMPLES           32     // readings per loop (each already 64x averaged in hardware)
#define TRIM              8      // drop this many lowest and highest readings before averaging
#define LOOP_CYCLES       800000UL  // minimum loop period: 50 ms at 16 MHz
#define COOL_TIME_S       60.0f  // seconds to cool from 100 % to 0 % when below the curve (placeholder)
#define STOP_GUARD_LOOPS  20     // loops (about 1 s) that ignore the instant trip after SW2 (braking current)

/* I2t trip curve: at CURVE_I[k] amps the motor may run CURVE_T[k] seconds before the trip.
   Points from the instructor's curve.
   Currents must be in ascending order. Below the first current, no heat is added
   (the heat counter cools down instead). */
#define CURVE_N 4
static const float CURVE_I[CURVE_N] = { 0.1f, 0.3f, 0.75f, 1.2f };
static const float CURVE_T[CURVE_N] = { 100.0f, 50.0f, 15.0f, 5.0f };

/* Wiring:
   PB4 = ENA, PB6 = IN1, PB7 = IN2
   PE3 (AIN0) = shunt end on OUT2 side (through 1k)
   PE1 (AIN2) = shunt end on motor negative side (through 1k)
   UART1: PB1 = TX (to USB-TTL RXD), PB0 = RX (optional), 115200 8N1
   SW1 (PF4) = start the motor, SW2 (PF0) = stop the motor (LaunchPad on-board switches)
*/

volatile uint32_t adc_out2 = 0;
volatile uint32_t adc_motor = 0;
volatile float    offset_counts = 0.0f;
volatile float    motor_current = 0.0f;
volatile uint32_t motor_status = 0;
volatile uint32_t emergency_status = 0;   // 1 = instant trip, 2 = I2t trip
volatile float    heat = 0.0f;            // 0.0 to 1.0 = 0 to 100 % of the allowed heating

/* ---------- Timing: SysTick as a free-running 24-bit counter at 16 MHz ---------- */
void SysTick_Init(void)
{
    NVIC_ST_CTRL_R    = 0;
    NVIC_ST_RELOAD_R  = 0x00FFFFFF;
    NVIC_ST_CURRENT_R = 0;
    NVIC_ST_CTRL_R    = 0x05;
}

// Clock cycles elapsed since 'last' (a value read from NVIC_ST_CURRENT_R); valid up to about 1 s
uint32_t Cycles_Since(uint32_t last)
{
    return (last - NVIC_ST_CURRENT_R) & 0x00FFFFFF;
}

void Delay_ms(uint32_t ms)
{
    uint32_t last = NVIC_ST_CURRENT_R;
    uint32_t now;
    uint32_t elapsed = 0;

    while (elapsed < ms * 16000UL)
    {
        now = NVIC_ST_CURRENT_R;
        elapsed += (last - now) & 0x00FFFFFF;
        last = now;
    }
}

/* ---------- UART1 on PB0/PB1 ---------- */
void UART1_Init(void)
{
    SYSCTL_RCGCUART_R |= 0x02;        // UART1 clock
    SYSCTL_RCGCGPIO_R |= 0x02;        // Port B clock
    while ((SYSCTL_PRUART_R & 0x02) == 0) {}
    while ((SYSCTL_PRGPIO_R & 0x02) == 0) {}

    UART1_CTL_R &= ~0x01;
    UART1_IBRD_R = 8;                 // 16 MHz / (16 * 115200)
    UART1_FBRD_R = 44;
    UART1_LCRH_R = 0x70;              // 8 bits, FIFO on, no parity, 1 stop
    UART1_CC_R   = 0x0;
    UART1_CTL_R  = 0x301;

    GPIO_PORTB_AFSEL_R |= 0x03;       // PB0 = U1Rx, PB1 = U1Tx
    GPIO_PORTB_PCTL_R   = (GPIO_PORTB_PCTL_R & 0xFFFFFF00) | 0x00000011;
    GPIO_PORTB_DEN_R   |= 0x03;
    GPIO_PORTB_AMSEL_R &= ~0x03;
}

void UART1_Char(char c)
{
    while (UART1_FR_R & 0x20) {}
    UART1_DR_R = c;
}

void UART1_Str(const char *s)
{
    while (*s) UART1_Char(*s++);
}

void UART1_UInt(uint32_t n)
{
    char buf[11];
    int i = 0;

    if (n == 0) { UART1_Char('0'); return; }
    while (n > 0) { buf[i++] = '0' + (n % 10); n /= 10; }
    while (i > 0) UART1_Char(buf[--i]);
}

void UART1_Int(int32_t n)
{
    if (n < 0) { UART1_Char('-'); n = -n; }
    UART1_UInt((uint32_t)n);
}

/* ---------- Motor ---------- */
void PortB_Init(void)
{
    SYSCTL_RCGCGPIO_R |= 0x02;
    while ((SYSCTL_PRGPIO_R & 0x02) == 0) {}

    GPIO_PORTB_DIR_R   |= 0xD0;
    GPIO_PORTB_DEN_R   |= 0xD0;
    GPIO_PORTB_AFSEL_R &= ~0xD0;
    GPIO_PORTB_DATA_R  &= ~0xD0;
}


//// REVERSE: ENA = HIGH, IN1 = LOW, IN2 = HIGH
//GPIO_PORTB_DATA_R = (GPIO_PORTB_DATA_R & ~0xD0) | 0x90;(change out1,2)

void Motor_ON(void)
{
    // ENA = HIGH, IN1 = HIGH, IN2 = LOW
    GPIO_PORTB_DATA_R = (GPIO_PORTB_DATA_R & ~0xD0) | 0x50;
    motor_status = 1;
}

void Motor_BRAKE(void)
{
    // ENA = HIGH, IN1 = LOW, IN2 = LOW: both outputs low, no motor current
    GPIO_PORTB_DATA_R = (GPIO_PORTB_DATA_R & ~0xD0) | 0x10;
    motor_status = 0;
}

void Motor_OFF(void)
{
    GPIO_PORTB_DATA_R &= ~0xD0;
    motor_status = 0;
}

/* ---------- Switches: SW1 = PF4 (start), SW2 = PF0 (stop), pressed = 0 ---------- */
void Switch_Init(void)
{
    SYSCTL_RCGCGPIO_R |= 0x20;                  // Port F clock
    while ((SYSCTL_PRGPIO_R & 0x20) == 0) {}

    GPIO_PORTF_LOCK_R   = 0x4C4F434B;           // unlock PF0 (it is locked at reset)
    GPIO_PORTF_CR_R    |= 0x11;
    GPIO_PORTF_DIR_R   &= ~0x11;                // PF4, PF0 inputs
    GPIO_PORTF_AFSEL_R &= ~0x11;
    GPIO_PORTF_PCTL_R  &= ~0x000F000F;
    GPIO_PORTF_AMSEL_R &= ~0x11;
    GPIO_PORTF_PUR_R   |= 0x11;                 // internal pull-ups
    GPIO_PORTF_DEN_R   |= 0x11;
}

/* ---------- ADC0, SS0: step 0 = AIN0 (PE3), step 1 = AIN2 (PE1) ---------- */
void ADC0_Init(void)
{
    SYSCTL_RCGCGPIO_R |= 0x10;
    SYSCTL_RCGCADC_R  |= 0x01;
    while ((SYSCTL_PRGPIO_R & 0x10) == 0) {}
    while ((SYSCTL_PRADC_R  & 0x01) == 0) {}

    GPIO_PORTE_DIR_R   &= ~0x0A;
    GPIO_PORTE_AFSEL_R |=  0x0A;
    GPIO_PORTE_DEN_R   &= ~0x0A;
    GPIO_PORTE_AMSEL_R |=  0x0A;

    ADC0_ACTSS_R  &= ~0x01;
    ADC0_EMUX_R   &= ~0x000F;
    ADC0_SSMUX0_R  = 0x20;
    ADC0_SSCTL0_R  = 0x60;
    ADC0_SAC_R     = 0x06;            // 64x hardware averaging
    ADC0_PC_R      = 0x01;            // 125 ksps
    ADC0_ACTSS_R  |= 0x01;
}

void ADC_ReadPair(uint32_t *ch0, uint32_t *ch2)
{
    ADC0_PSSI_R = 0x01;
    while ((ADC0_RIS_R & 0x01) == 0) {}

    *ch0 = ADC0_SSFIFO0_R;            // PE3
    *ch2 = ADC0_SSFIFO0_R;            // PE1
    ADC0_ISC_R = 0x01;
}

/* Read SAMPLES pairs, sort the differences, drop the TRIM lowest and highest
   (removes occasional glitches), and average the rest. Result is in ADC counts. */
float Read_Diff_Filtered(void)
{
    int32_t d[SAMPLES];
    int32_t tmp, sum = 0;
    uint32_t a, b, i, j;

    for (i = 0; i < SAMPLES; i++)
    {
        ADC_ReadPair(&a, &b);
        d[i] = (int32_t)b - (int32_t)a;
        adc_out2  = a;                // last raw values
        adc_motor = b;
    }

    for (i = 1; i < SAMPLES; i++)     // insertion sort
    {
        tmp = d[i];
        j = i;
        while (j > 0 && d[j - 1] > tmp)
        {
            d[j] = d[j - 1];
            j--;
        }
        d[j] = tmp;
    }

    for (i = TRIM; i < SAMPLES - TRIM; i++)
        sum += d[i];

    return (float)sum / (float)(SAMPLES - 2 * TRIM);
}

/* Measure the small zero-current difference between the two channels */
void Calibrate_Offset(void)
{
    uint32_t i;
    float sum = 0.0f;

    Motor_BRAKE();
    Delay_ms(500);                    // 0.5 s to settle

    for (i = 0; i < 8; i++)
        sum += Read_Diff_Filtered();

    offset_counts = sum / 8.0f;
}

void Read_Current(void)
{
    float diff = Read_Diff_Filtered();
    float volts = ((diff - offset_counts) * 3.3f) / 4095.0f;

    motor_current = volts / SHUNT_RESISTANCE;

    if (motor_current < 0.0f)
        motor_current = -motor_current;
}

/* Allowed time (s) at current I from the trip curve; 0 if below the first point.
   Interpolates I^2*t between points, so a pure I^2t curve is followed exactly. */
float Trip_Time(float I)
{
    float k_lo, k_hi, K;
    uint32_t n;

    if (I < CURVE_I[0])
        return 0.0f;

    if (I >= CURVE_I[CURVE_N - 1])
    {
        K = CURVE_I[CURVE_N - 1] * CURVE_I[CURVE_N - 1] * CURVE_T[CURVE_N - 1];
    }
    else
    {
        for (n = 0; n < CURVE_N - 2 && I >= CURVE_I[n + 1]; n++) {}

        k_lo = CURVE_I[n]     * CURVE_I[n]     * CURVE_T[n];
        k_hi = CURVE_I[n + 1] * CURVE_I[n + 1] * CURVE_T[n + 1];
        K = k_lo + (k_hi - k_lo) * (I - CURVE_I[n]) / (CURVE_I[n + 1] - CURVE_I[n]);
    }

    return K / (I * I);
}

/* Add heat when above the curve, remove it slowly when below
   (a stopped motor draws about 0 A, so the heat counter cools down) */
void Update_Heat(float dt)
{
    float t_allowed = Trip_Time(motor_current);

    if (t_allowed > 0.0f)
    {
        heat += dt / t_allowed;
    }
    else
    {
        heat -= dt / COOL_TIME_S;
        if (heat < 0.0f)
            heat = 0.0f;
    }
}

int main(void)
{
    uint32_t over_count = 0;
    uint32_t mA;
    uint32_t pct;
    uint32_t loop_start;
    uint32_t stamp;
    uint32_t now;
    float    dt;
    float    print_timer = 0.0f;  // seconds since the last printout
    float    sum_I = 0.0f;        // current x time, for the time-weighted average
    float    sum_t = 0.0f;
    uint32_t running = 0;                // 1 = motor is on
    uint32_t sw1, sw2;
    uint32_t sw1_prev = 1, sw2_prev = 1; // 1 = released
    uint32_t guard = 0;                  // loops that ignore the instant trip after a stop

    NVIC_CPAC_R |= 0x00F00000;        // enable FPU

    SysTick_Init();
    PortB_Init();
    ADC0_Init();
    UART1_Init();
    Switch_Init();

    UART1_Str("\r\nCalibrating zero...\r\n");
    Calibrate_Offset();
    UART1_Str("Offset (counts) = ");
    UART1_Int((int32_t)offset_counts);
    UART1_Str("\r\nMotor OFF. Press SW1 to start, SW2 to stop.\r\n");

    stamp = NVIC_ST_CURRENT_R;

    while (1)
    {
        loop_start = NVIC_ST_CURRENT_R;

        sw1 = (GPIO_PORTF_DATA_R & 0x10) ? 1 : 0;      // 0 = pressed
        sw2 = (GPIO_PORTF_DATA_R & 0x01) ? 1 : 0;

        if (sw1 == 0 && sw1_prev == 1 && running == 0)
        {
            Motor_ON();
            running = 1;
            UART1_Str("Motor ON\r\n");
        }
        if (sw2 == 0 && sw2_prev == 1 && running == 1)
        {
            Motor_BRAKE();
            running = 0;
            guard = STOP_GUARD_LOOPS;
            UART1_Str("Motor OFF\r\n");
        }
        sw1_prev = sw1;
        sw2_prev = sw2;

        Read_Current();

        // real time since the previous loop, in seconds
        now = NVIC_ST_CURRENT_R;
        dt = (float)((stamp - now) & 0x00FFFFFF) / 16000000.0f;
        stamp = now;

        Update_Heat(dt);

        if (guard > 0)
        {
            guard--;
            over_count = 0;          // ignore the braking current right after a stop
        }
        else if (motor_current >= INST_LIMIT)
            over_count++;
        else
            over_count = 0;

        if (over_count >= TRIP_COUNT)
        {
            Motor_OFF();
            emergency_status = 1;

            mA = (uint32_t)(motor_current * 1000.0f);
            UART1_Str("INSTANT TRIP! current = ");
            UART1_UInt(mA);
            UART1_Str(" mA. Motor OFF, reset the board to restart.\r\n");

            while (1) {}
        }

        if (heat >= 1.0f)
        {
            Motor_OFF();
            emergency_status = 2;

            mA = (uint32_t)(motor_current * 1000.0f);
            UART1_Str("I2T TRIP! heat = 100 %, current = ");
            UART1_UInt(mA);
            UART1_Str(" mA. Motor OFF. Let the motor cool, then reset the board.\r\n");

            while (1) {}
        }

        sum_I += motor_current * dt;
        sum_t += dt;
        print_timer += dt;

        if (print_timer >= PRINT_PERIOD_S)
        {
            mA  = (uint32_t)((sum_I / sum_t) * 1000.0f + 0.5f);
            pct = (uint32_t)(heat * 100.0f);

            UART1_Str("I = ");
            UART1_UInt(mA);
            UART1_Str(" mA   heat = ");
            UART1_UInt(pct);
            UART1_Str(" %   motor ");
            UART1_Str(running ? "ON" : "OFF");
            UART1_Str("\r\n");

            print_timer = 0.0f;
            sum_I = 0.0f;
            sum_t = 0.0f;
        }

        while (Cycles_Since(loop_start) < LOOP_CYCLES) {}   // at least 50 ms per loop
    }
}
