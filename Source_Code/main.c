
#include <stdint.h>
#include "tm4c123gh6pm.h"

#define SHUNT_RESISTANCE  1.0f
#define INST_LIMIT        1.50f
#define TRIP_COUNT        3
#define PRINT_PERIOD_S    0.5f
#define SAMPLES           32
#define TRIM              8
#define LOOP_CYCLES       800000UL
#define COOL_TIME_S       60.0f

#define CURVE_N 4
static const float CURVE_I[CURVE_N] = { 0.1f, 0.3f, 0.75f, 1.2f };
static const float CURVE_T[CURVE_N] = { 100.0f, 50.0f, 15.0f, 5.0f };

volatile uint32_t adc_out2 = 0;
volatile uint32_t adc_motor = 0;
volatile float    offset_counts = 0.0f;
volatile float    motor_current = 0.0f;
volatile uint32_t motor_status = 0;
volatile uint32_t emergency_status = 0;
volatile float    heat = 0.0f;

void SysTick_Init(void)
{
    NVIC_ST_CTRL_R    = 0;
    NVIC_ST_RELOAD_R  = 0x00FFFFFF;
    NVIC_ST_CURRENT_R = 0;
    NVIC_ST_CTRL_R    = 0x05;
}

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

void UART1_Init(void)
{
    SYSCTL_RCGCUART_R |= 0x02;
    SYSCTL_RCGCGPIO_R |= 0x02;
    while ((SYSCTL_PRUART_R & 0x02) == 0) {}
    while ((SYSCTL_PRGPIO_R & 0x02) == 0) {}

    UART1_CTL_R &= ~0x01;
    UART1_IBRD_R = 8;
    UART1_FBRD_R = 44;
    UART1_LCRH_R = 0x70;
    UART1_CC_R   = 0x0;
    UART1_CTL_R  = 0x301;

    GPIO_PORTB_AFSEL_R |= 0x03;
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

void PortB_Init(void)
{
    SYSCTL_RCGCGPIO_R |= 0x02;
    while ((SYSCTL_PRGPIO_R & 0x02) == 0) {}

    GPIO_PORTB_DIR_R   |= 0xD0;
    GPIO_PORTB_DEN_R   |= 0xD0;
    GPIO_PORTB_AFSEL_R &= ~0xD0;
    GPIO_PORTB_DATA_R  &= ~0xD0;
}

void Motor_ON(void)
{
    GPIO_PORTB_DATA_R = (GPIO_PORTB_DATA_R & ~0xD0) | 0x50;
    motor_status = 1;
}

void Motor_BRAKE(void)
{
    GPIO_PORTB_DATA_R = (GPIO_PORTB_DATA_R & ~0xD0) | 0x10;
    motor_status = 0;
}

void Motor_OFF(void)
{
    GPIO_PORTB_DATA_R &= ~0xD0;
    motor_status = 0;
}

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
    ADC0_SAC_R     = 0x06;
    ADC0_PC_R      = 0x01;
    ADC0_ACTSS_R  |= 0x01;
}

void ADC_ReadPair(uint32_t *ch0, uint32_t *ch2)
{
    ADC0_PSSI_R = 0x01;
    while ((ADC0_RIS_R & 0x01) == 0) {}

    *ch0 = ADC0_SSFIFO0_R;
    *ch2 = ADC0_SSFIFO0_R;
    ADC0_ISC_R = 0x01;
}

float Read_Diff_Filtered(void)
{
    int32_t d[SAMPLES];
    int32_t tmp, sum = 0;
    uint32_t a, b, i, j;

    for (i = 0; i < SAMPLES; i++)
    {
        ADC_ReadPair(&a, &b);
        d[i] = (int32_t)b - (int32_t)a;
        adc_out2  = a;
        adc_motor = b;
    }

    for (i = 1; i < SAMPLES; i++)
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

void Calibrate_Offset(void)
{
    uint32_t i;
    float sum = 0.0f;

    Motor_BRAKE();
    Delay_ms(500);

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
    float    print_timer = 0.0f;
    float    sum_I = 0.0f;
    float    sum_t = 0.0f;

    NVIC_CPAC_R |= 0x00F00000;

    SysTick_Init();
    PortB_Init();
    ADC0_Init();
    UART1_Init();

    UART1_Str("\r\nCalibrating zero...\r\n");
    Calibrate_Offset();
    UART1_Str("Offset (counts) = ");
    UART1_Int((int32_t)offset_counts);
    UART1_Str("\r\nMotor ON\r\n");

    Motor_ON();
    stamp = NVIC_ST_CURRENT_R;

    while (1)
    {
        loop_start = NVIC_ST_CURRENT_R;

        Read_Current();

        now = NVIC_ST_CURRENT_R;
        dt = (float)((stamp - now) & 0x00FFFFFF) / 16000000.0f;
        stamp = now;

        Update_Heat(dt);

        if (motor_current >= INST_LIMIT)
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
            UART1_Str(" %\r\n");

            print_timer = 0.0f;
            sum_I = 0.0f;
            sum_t = 0.0f;
        }

        while (Cycles_Since(loop_start) < LOOP_CYCLES) {}
    }
}
