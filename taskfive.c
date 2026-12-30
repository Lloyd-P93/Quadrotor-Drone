/*
 * ======================================================================
 * TASK FIVE - NON-BLOCKING QUADROTOR CONTROLLER
 * ======================================================================
 *
 * MCU:
 *     Arduino Mega 2560
 *     ATmega2560
 *     F_CPU = 16 MHz
 *
 * UART0:
 *     Laptop / USB serial
 *     115200 baud
 *
 * UART1:
 *     FlySky FS-iA6 i-BUS
 *     115200 baud
 *
 * I2C:
 *     MPU-9250
 *     Address = 0x68
 *
 * Timer 5:
 *     100 Hz control loop
 *     10 ms period
 *
 * ======================================================================
 */

#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <stdint.h>
#include <stdlib.h>
#include <math.h>

/* ============================================================
 * MPU-9250
 * ============================================================ */

#define MPU_ADDR        0x68
#define PWR_MGMT_1      0x6B
#define ACCEL_XOUT_H    0x3B

/* ============================================================
 * CONTROL
 * ============================================================ */

#define DT              0.01f

#define PWM_MIN         1000
#define PWM_MAX         2000

/* ============================================================
 * SYSTEM STATE
 * ============================================================ */

typedef enum
{
    UNARMED = 0,
    ARMED   = 1
} SystemState;

volatile SystemState currentState = UNARMED;

/* ============================================================
 * PID PARAMETERS
 * ============================================================ */

volatile char test_axis = 'R';

volatile float kP = 0.0f;
volatile float kI = 0.0f;
volatile float kD = 0.0f;

volatile char cmd_src = 'L';

volatile uint16_t laptop_throttle = 1050;

volatile uint8_t ready_to_arm = 0;

/* ============================================================
 * PID MEMORY
 * ============================================================ */

float prev_error = 0.0f;
float integral = 0.0f;

/* ============================================================
 * ATTITUDE
 * ============================================================ */

float roll = 0.0f;
float pitch = 0.0f;
float yaw = 0.0f;

float gx_bias = 0.0f;
float gy_bias = 0.0f;
float gz_bias = 0.0f;

/* ============================================================
 * MOTOR PWM
 * ============================================================ */

volatile uint16_t m1_pwm = 1000;
volatile uint16_t m2_pwm = 1000;
volatile uint16_t m3_pwm = 1000;
volatile uint16_t m4_pwm = 1000;

/* ============================================================
 * i-BUS
 * ============================================================ */

volatile uint16_t roll_us = 1500;
volatile uint16_t pitch_us = 1500;
volatile uint16_t throttle_us = 1000;
volatile uint16_t yaw_us = 1500;

volatile uint8_t ibusIndex = 0;
volatile uint8_t ibusBuffer[32];

/* ============================================================
 * TIMER / SCHEDULER
 * ============================================================ */

volatile uint8_t loopFlag = 0;

/*
 * Counts 10 ms control cycles.
 * 300 cycles = 3 seconds.
 */
uint16_t stick_timer = 0;

/* ============================================================
 * UART0 TX BUFFER
 * ============================================================ */

#define UART0_TX_BUFFER_SIZE 256

volatile char uart0_tx_buffer[UART0_TX_BUFFER_SIZE];

volatile uint8_t uart0_tx_head = 0;
volatile uint8_t uart0_tx_tail = 0;

/* ============================================================
 * UART0 RX BUFFER
 * ============================================================ */

#define UART0_RX_BUFFER_SIZE 64

volatile char uart0_rx_buffer[UART0_RX_BUFFER_SIZE];

volatile uint8_t uart0_rx_head = 0;
volatile uint8_t uart0_rx_tail = 0;

/* ============================================================
 * MPU DATA
 * ============================================================ */

volatile int16_t imu_ax = 0;
volatile int16_t imu_ay = 0;
volatile int16_t imu_az = 0;

volatile int16_t imu_gx = 0;
volatile int16_t imu_gy = 0;
volatile int16_t imu_gz = 0;

/* ============================================================
 * I2C STATE MACHINE
 * ============================================================ */

typedef enum
{
    TWI_IDLE = 0,
    TWI_MPU_WRITE,
    TWI_MPU_READ
} TWI_Mode;

volatile TWI_Mode twi_mode = TWI_IDLE;

volatile uint8_t twi_busy = 0;
volatile uint8_t twi_done = 0;
volatile uint8_t twi_ok = 0;

volatile uint8_t twi_write_reg = 0;
volatile uint8_t twi_write_data = 0;

volatile uint8_t twi_read_index = 0;
volatile uint8_t twi_read_buffer[14];

/* ============================================================
 * MPU STATUS
 * ============================================================ */

volatile uint8_t imu_data_ready = 0;
volatile uint8_t imu_read_pending = 0;
volatile uint16_t imu_fail_count = 0;

/* ============================================================
 * STARTUP
 * ============================================================ */

volatile uint8_t startup_complete = 0;
volatile uint8_t mpu_initialized = 0;

uint16_t startup_timer = 0;

/* ============================================================
 * GYRO CALIBRATION
 * ============================================================ */

uint16_t calibration_samples = 0;

int32_t gx_sum = 0;
int32_t gy_sum = 0;
int32_t gz_sum = 0;

uint8_t calibration_complete = 0;

/* ============================================================
 * DIAGNOSTIC COUNTERS
 * ============================================================ */

uint16_t diagnostic_counter = 0;


/* ======================================================================
 * UART0 INITIALIZATION
 * ====================================================================== */

void UART0_Init(void)
{
    /*
     * 115200 baud with:
     *
     * F_CPU = 16 MHz
     * U2X0 = 1
     * UBRR = 16
     */

    UBRR0H = 0;
    UBRR0L = 16;

    UCSR0A = (1 << U2X0);

    /*
     * RX + TX enabled
     */
    UCSR0B =
        (1 << RXEN0) |
        (1 << TXEN0) |
        (1 << RXCIE0);

    /*
     * 8 data bits, 1 stop bit
     */
    UCSR0C =
        (1 << UCSZ01) |
        (1 << UCSZ00);
}


/* ======================================================================
 * UART0 TRANSMIT INTERRUPT
 * ====================================================================== */

ISR(USART0_UDRE_vect)
{
    if (uart0_tx_head == uart0_tx_tail)
    {
        /*
         * Buffer empty.
         * Disable UDRE interrupt.
         */
        UCSR0B &= ~(1 << UDRIE0);
    }
    else
    {
        UDR0 =
            uart0_tx_buffer[uart0_tx_tail];

        uart0_tx_tail++;
    }
}


/* ======================================================================
 * UART0 RECEIVE INTERRUPT
 * ====================================================================== */

ISR(USART0_RX_vect)
{
    char c;

    c = UDR0;

    /*
     * Calculate next position.
     */
    uint8_t next =
        (uint8_t)(uart0_rx_head + 1);

    if (next >= UART0_RX_BUFFER_SIZE)
        next = 0;

    /*
     * Only store if buffer is not full.
     */
    if (next != uart0_rx_tail)
    {
        uart0_rx_buffer[uart0_rx_head] = c;

        uart0_rx_head = next;
    }
}


/* ======================================================================
 * UART0 NON-BLOCKING CHARACTER TRANSMIT
 * ====================================================================== */

uint8_t UART0_TxChar(char c)
{
    uint8_t next;

    next =
        (uint8_t)(uart0_tx_head + 1);

    if (next >= UART0_TX_BUFFER_SIZE)
        next = 0;

    /*
     * Buffer full.
     *
     * IMPORTANT:
     * Do NOT wait here.
     *
     * Just report failure.
     */
    if (next == uart0_tx_tail)
    {
        return 0;
    }

    uart0_tx_buffer[uart0_tx_head] = c;

    uart0_tx_head = next;

    /*
     * Enable Data Register Empty interrupt.
     */
    UCSR0B |= (1 << UDRIE0);

    return 1;
}


/* ======================================================================
 * UART0 NON-BLOCKING STRING TRANSMIT
 * ====================================================================== */

void UART0_Print(const char *str)
{
    while (*str)
    {
        /*
         * If TX buffer becomes full,
         * stop immediately.
         */
        if (!UART0_TxChar(*str))
            break;

        str++;
    }
}


/* ======================================================================
 * UART0 RX CHARACTER
 * ====================================================================== */

uint8_t UART0_GetChar(char *c)
{
    uint8_t result = 0;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        if (uart0_rx_head != uart0_rx_tail)
        {
            *c =
                uart0_rx_buffer[uart0_rx_tail];

            uart0_rx_tail++;

            if (uart0_rx_tail >= UART0_RX_BUFFER_SIZE)
                uart0_rx_tail = 0;

            result = 1;
        }
    }

    return result;
}


/* ======================================================================
 * UART1 i-BUS INITIALIZATION
 * ====================================================================== */

void UART1_iBUS_Init(void)
{
    /*
     * 115200 baud
     */
    UBRR1H = 0;
    UBRR1L = 16;

    UCSR1A = (1 << U2X1);

    UCSR1B =
        (1 << RXEN1) |
        (1 << RXCIE1);

    UCSR1C =
        (1 << UCSZ11) |
        (1 << UCSZ10);
}


/* ======================================================================
 * i-BUS RECEIVE ISR
 * ====================================================================== */

ISR(USART1_RX_vect)
{
    uint8_t data;

    data = UDR1;

    /*
     * First byte
     */
    if (ibusIndex == 0)
    {
        if (data != 0x20)
            return;
    }

    /*
     * Second byte
     */
    if (ibusIndex == 1)
    {
        if (data != 0x40)
        {
            ibusIndex = 0;
            return;
        }
    }

    ibusBuffer[ibusIndex] = data;

    ibusIndex++;

    /*
     * Full i-BUS frame
     */
    if (ibusIndex >= 32)
    {
        uint16_t checksum = 0xFFFF;
        uint16_t received_checksum;
        uint8_t i;

        ibusIndex = 0;

        /*
         * Calculate checksum.
         */
        for (i = 0; i < 30; i++)
        {
            checksum -= ibusBuffer[i];
        }

        received_checksum =
            (uint16_t)ibusBuffer[30] |
            ((uint16_t)ibusBuffer[31] << 8);

        /*
         * Check checksum.
         */
        if (checksum == received_checksum)
        {
            roll_us =
                (uint16_t)ibusBuffer[2] |
                ((uint16_t)ibusBuffer[3] << 8);

            pitch_us =
                (uint16_t)ibusBuffer[4] |
                ((uint16_t)ibusBuffer[5] << 8);

            throttle_us =
                (uint16_t)ibusBuffer[6] |
                ((uint16_t)ibusBuffer[7] << 8);

            yaw_us =
                (uint16_t)ibusBuffer[8] |
                ((uint16_t)ibusBuffer[9] << 8);
        }
    }
}


/* ======================================================================
 * PWM INITIALIZATION
 * ====================================================================== */

void PWM_Init(void)
{
    /*
     * M1 = PE3 = Arduino Mega D5 (OC3A)
     */
    DDRE |= (1 << PE3);

    /*
     * M2 = PH3 = Arduino Mega D6 (OC4A)
     * M3 = PH4 = Arduino Mega D7 (OC4B)
     * M4 = PH5 = Arduino Mega D8 (OC4C)
     */
    DDRH |=
        (1 << PH3) |
        (1 << PH4) |
        (1 << PH5);

    /*
     * Timer 3
     *
     * M1 = OC3A
     *
     * 16 MHz / 8 = 2 MHz
     * 40000 counts = 20 ms
     */
    TCCR3A =
        (1 << COM3A1) |
        (1 << WGM31);

    TCCR3B =
        (1 << WGM33) |
        (1 << WGM32) |
        (1 << CS31);

    ICR3 = 40000;

    /*
     * Timer 4
     *
     * M2 = OC4A
     * M3 = OC4B
     * M4 = OC4C
     */
    TCCR4A =
        (1 << COM4A1) |
        (1 << COM4B1) |
        (1 << COM4C1) |
        (1 << WGM41);

    TCCR4B =
        (1 << WGM43) |
        (1 << WGM42) |
        (1 << CS41);

    ICR4 = 40000;

    /*
     * 1000 us = 2000 timer counts
     */
    OCR3A = 2000;

    OCR4A = 2000;
    OCR4B = 2000;
    OCR4C = 2000;
}


/* ======================================================================
 * SET MOTOR PWM
 * ====================================================================== */

void SetMotorPWM(
    uint16_t m1,
    uint16_t m2,
    uint16_t m3,
    uint16_t m4)
{
    if (m1 < PWM_MIN)
        m1 = PWM_MIN;

    if (m1 > PWM_MAX)
        m1 = PWM_MAX;

    if (m2 < PWM_MIN)
        m2 = PWM_MIN;

    if (m2 > PWM_MAX)
        m2 = PWM_MAX;

    if (m3 < PWM_MIN)
        m3 = PWM_MIN;

    if (m3 > PWM_MAX)
        m3 = PWM_MAX;

    if (m4 < PWM_MIN)
        m4 = PWM_MIN;

    if (m4 > PWM_MAX)
        m4 = PWM_MAX;

    m1_pwm = m1;
    m2_pwm = m2;
    m3_pwm = m3;
    m4_pwm = m4;

    /*
     * 1 us = 2 timer counts
     */
    OCR3A = m1 * 2;

    OCR4A = m2 * 2;
    OCR4B = m3 * 2;
    OCR4C = m4 * 2;
}


/* ======================================================================
 * TIMER 5 INITIALIZATION
 * ====================================================================== */

void Timer5_Init(void)
{
    /*
     * CTC mode
     *
     * 16 MHz / 64 = 250 kHz
     *
     * 2500 counts = 10 ms
     *
     * 100 Hz
     */

    TCCR5A = 0x00;

    TCCR5B =
        (1 << WGM52) |
        (1 << CS51) |
        (1 << CS50);

    OCR5A = 2499;

    TIMSK5 |=
        (1 << OCIE5A);
}


/* ======================================================================
 * TIMER 5 ISR
 * ====================================================================== */

ISR(TIMER5_COMPA_vect)
{
    loopFlag = 1;
}


/* ======================================================================
 * TWI INITIALIZATION
 * ====================================================================== */

void TWI_Init(void)
{
    /*
     * 100 kHz I2C
     *
     * SCL = F_CPU / (16 + 2*TWBR*prescaler)
     *
     * TWBR = 72
     */
    TWSR = 0x00;

    TWBR = 72;

    /*
     * Enable TWI and TWI interrupt.
     */
    TWCR =
        (1 << TWEN) |
        (1 << TWIE);

    twi_mode = TWI_IDLE;

    twi_busy = 0;
    twi_done = 0;
    twi_ok = 0;
}


/* ======================================================================
 * START MPU REGISTER WRITE
 * ====================================================================== */

uint8_t MPU_StartWrite(
    uint8_t reg,
    uint8_t data)
{
    /*
     * Don't start another transaction while one
     * is already running.
     */
    if (twi_busy)
        return 0;

    twi_write_reg = reg;
    twi_write_data = data;

    twi_mode = TWI_MPU_WRITE;

    twi_busy = 1;
    twi_done = 0;
    twi_ok = 0;

    /*
     * Generate START.
     */
    TWCR =
        (1 << TWINT) |
        (1 << TWSTA) |
        (1 << TWEN) |
        (1 << TWIE);

    return 1;
}


/* ======================================================================
 * START MPU BURST READ
 * ====================================================================== */

uint8_t MPU_StartRead(void)
{
    if (twi_busy)
        return 0;

    twi_mode = TWI_MPU_READ;

    twi_busy = 1;
    twi_done = 0;
    twi_ok = 0;

    twi_read_index = 0;

    /*
     * Generate START.
     */
    TWCR =
        (1 << TWINT) |
        (1 << TWSTA) |
        (1 << TWEN) |
        (1 << TWIE);

    return 1;
}


/* ======================================================================
 * TWI ISR
 * ====================================================================== */

ISR(TWI_vect)
{
    uint8_t status;

    status = TWSR & 0xF8;

    switch (status)
    {
        /* ============================================================
         * START transmitted
         * ============================================================ */

        case 0x08:

            /*
             * Send MPU write address.
             */
            TWDR =
                (MPU_ADDR << 1) | 0;

            TWCR =
                (1 << TWINT) |
                (1 << TWEN) |
                (1 << TWIE);

            break;


        /* ============================================================
         * Repeated START transmitted
         * ============================================================ */

        case 0x10:

            /*
             * Send MPU read address.
             */
            TWDR =
                (MPU_ADDR << 1) | 1;

            TWCR =
                (1 << TWINT) |
                (1 << TWEN) |
                (1 << TWIE);

            break;


        /* ============================================================
         * SLA+W transmitted, ACK received
         * ============================================================ */

        case 0x18:

            if (twi_mode == TWI_MPU_WRITE)
            {
                /*
                 * Send register.
                 */
                TWDR = twi_write_reg;

                TWCR =
                    (1 << TWINT) |
                    (1 << TWEN) |
                    (1 << TWIE);
            }
            else
            {
                /*
                 * Burst read:
                 * send starting register.
                 */
                TWDR = ACCEL_XOUT_H;

                TWCR =
                    (1 << TWINT) |
                    (1 << TWEN) |
                    (1 << TWIE);
            }

            break;


        /* ============================================================
         * Data transmitted, ACK received
         * ============================================================ */

        case 0x28:

            if (twi_mode == TWI_MPU_WRITE)
            {
                /*
                 * Send data.
                 */
                TWDR = twi_write_data;

                TWCR =
                    (1 << TWINT) |
                    (1 << TWEN) |
                    (1 << TWIE);
            }
            else
            {
                /*
                 * Register address has been transmitted.
                 *
                 * Generate repeated START.
                 */
                TWCR =
                    (1 << TWINT) |
                    (1 << TWSTA) |
                    (1 << TWEN) |
                    (1 << TWIE);
            }

            break;


        /* ============================================================
         * SLA+R transmitted, ACK received
         * ============================================================ */

        case 0x40:

            /*
             * Receive first byte and ACK it.
             */
            TWCR =
                (1 << TWINT) |
                (1 << TWEN) |
                (1 << TWEA) |
                (1 << TWIE);

            break;


        /* ============================================================
         * Data received, ACK returned
         * ============================================================ */

        case 0x50:

            if (twi_read_index < 14)
            {
                twi_read_buffer[twi_read_index++] =
                    TWDR;
            }

            /*
             * If 13 bytes have been received,
             * request final byte with NACK.
             */
            if (twi_read_index >= 13)
            {
                TWCR =
                    (1 << TWINT) |
                    (1 << TWEN) |
                    (1 << TWIE);
            }
            else
            {
                /*
                 * Continue receiving with ACK.
                 */
                TWCR =
                    (1 << TWINT) |
                    (1 << TWEN) |
                    (1 << TWEA) |
                    (1 << TWIE);
            }

            break;


        /* ============================================================
         * Final data byte received, NACK returned
         * ============================================================ */

        case 0x58:

            if (twi_read_index < 14)
            {
                twi_read_buffer[twi_read_index++] =
                    TWDR;
            }

            /*
             * STOP.
             */
            TWCR =
                (1 << TWINT) |
                (1 << TWEN) |
                (1 << TWSTO);

            /*
             * Convert received bytes.
             */
            imu_ax =
                ((int16_t)twi_read_buffer[0] << 8) |
                twi_read_buffer[1];

            imu_ay =
                ((int16_t)twi_read_buffer[2] << 8) |
                twi_read_buffer[3];

            imu_az =
                ((int16_t)twi_read_buffer[4] << 8) |
                twi_read_buffer[5];

            /*
             * Bytes 6/7 = temperature
             */

            imu_gx =
                ((int16_t)twi_read_buffer[8] << 8) |
                twi_read_buffer[9];

            imu_gy =
                ((int16_t)twi_read_buffer[10] << 8) |
                twi_read_buffer[11];

            imu_gz =
                ((int16_t)twi_read_buffer[12] << 8) |
                twi_read_buffer[13];

            twi_ok = 1;
            twi_done = 1;
            twi_busy = 0;

            imu_data_ready = 1;

            break;


        /* ============================================================
         * Write complete
         * ============================================================ */

        case 0x38:

            /*
             * Arbitration lost.
             */
            TWCR =
                (1 << TWINT) |
                (1 << TWSTA) |
                (1 << TWEN) |
                (1 << TWIE);

            break;


        /* ============================================================
         * SLA+W NACK
         * ============================================================ */

        case 0x20:

            TWCR =
                (1 << TWINT) |
                (1 << TWEN) |
                (1 << TWIE);

            twi_ok = 0;
            twi_done = 1;
            twi_busy = 0;
            imu_read_pending = 0;

            break;


        /* ============================================================
         * DATA NACK
         * ============================================================ */

        case 0x30:

            TWCR =
                (1 << TWINT) |
                (1 << TWEN) |
                (1 << TWIE);

            twi_ok = 0;
            twi_done = 1;
            twi_busy = 0;
            imu_read_pending = 0;

            break;


        /* ============================================================
         * SLA+R NACK
         * ============================================================ */

        case 0x48:

            TWCR =
                (1 << TWINT) |
                (1 << TWEN) |
                (1 << TWIE);

            twi_ok = 0;
            twi_done = 1;
            twi_busy = 0;
            imu_read_pending = 0;

            break;


        /* ============================================================
         * BUS ERROR
         * ============================================================ */

        case 0x00:

            /*
             * Reset TWI.
             */
            TWCR = 0;

            TWCR =
                (1 << TWEN) |
                (1 << TWIE);

            twi_ok = 0;
            twi_done = 1;
            twi_busy = 0;
            imu_read_pending = 0;

            break;


        /* ============================================================
         * Unexpected state
         * ============================================================ */

        default:

            TWCR = 0;

            TWCR =
                (1 << TWEN) |
                (1 << TWIE);

            twi_ok = 0;
            twi_done = 1;
            twi_busy = 0;

            break;
    }
}


/* ======================================================================
 * SERIAL COMMAND PARSER
 * ====================================================================== */

void ParseSerialCommand(void)
{
    static char rx_buffer[32];
    static uint8_t rx_idx = 0;

    char c;

    /*
     * Process every character currently waiting.
     */
    while (UART0_GetChar(&c))
    {
        /*
         * End of command.
         */
        if (c == '\r' || c == '\n')
        {
            if (rx_idx > 0)
            {
                char cmd;

                rx_buffer[rx_idx] = '\0';

                cmd = rx_buffer[0];

                switch (cmd)
                {
                    /* =================================================
                     * Axis
                     *
                     * AR
                     * AP
                     * AY
                     * ================================================= */

                    case 'A':

                        if (rx_buffer[1] == 'R' ||
                            rx_buffer[1] == 'P' ||
                            rx_buffer[1] == 'Y')
                        {
                            test_axis =
                                rx_buffer[1];

                            UART0_Print(
                                "Axis updated\r\n");
                        }

                        break;


                    /* =================================================
                     * P
                     * ================================================= */

                    case 'P':

                        kP =
                            (float)atof(
                                &rx_buffer[1]);

                        UART0_Print(
                            "P updated\r\n");

                        break;


                    /* =================================================
                     * I
                     * ================================================= */

                    case 'I':

                        kI =
                            (float)atof(
                                &rx_buffer[1]);

                        UART0_Print(
                            "I updated\r\n");

                        break;


                    /* =================================================
                     * D
                     * ================================================= */

                    case 'D':

                        kD =
                            (float)atof(
                                &rx_buffer[1]);

                        UART0_Print(
                            "D updated\r\n");

                        break;


                    /* =================================================
                     * Source
                     *
                     * SL
                     * SI
                     * ================================================= */

                    case 'S':

                        if (rx_buffer[1] == 'L' ||
                            rx_buffer[1] == 'I')
                        {
                            cmd_src =
                                rx_buffer[1];

                            UART0_Print(
                                "Source updated\r\n");
                        }

                        break;


                    /* =================================================
                     * Laptop throttle
                     *
                     * T1050
                     * ================================================= */

                    case 'T':

                        laptop_throttle =
                            (uint16_t)atoi(
                                &rx_buffer[1]);

                        if (laptop_throttle < 1000)
                            laptop_throttle = 1000;

                        if (laptop_throttle > 2000)
                            laptop_throttle = 2000;

                        UART0_Print(
                            "Throttle updated\r\n");

                        break;


                    /* =================================================
                     * Ready to arm
                     *
                     * R1
                     * R0
                     * ================================================= */

                    case 'R':

                        ready_to_arm =
                            (uint8_t)atoi(
                                &rx_buffer[1]);

                        UART0_Print(
                            "Arm permission updated\r\n");

                        break;


                    default:

                        UART0_Print(
                            "Unknown command\r\n");

                        break;
                }

                rx_idx = 0;
            }
        }

        /*
         * Normal character.
         */
        else
        {
            if (rx_idx < 31)
            {
                rx_buffer[rx_idx++] = c;
            }
            else
            {
                /*
                 * Buffer overflow.
                 *
                 * Reset parser rather than allowing
                 * a malformed command to lock it.
                 */
                rx_idx = 0;
            }
        }
    }
}


/* ======================================================================
 * SEND INTEGER
 *
 * Avoids printf completely.
 * ====================================================================== */

void UART0_PrintInt(int16_t value)
{
    char buffer[8];

    /*
     * Simple integer conversion.
     */
    itoa(value, buffer, 10);

    UART0_Print(buffer);
}


/* ======================================================================
 * SEND UNSIGNED INTEGER
 * ====================================================================== */

void UART0_PrintUInt(uint16_t value)
{
    char buffer[8];

    utoa(value, buffer, 10);

    UART0_Print(buffer);
}

/* ======================================================================
 * PRINT FLOAT WITH TWO DECIMAL PLACES
 * ====================================================================== */

void UART0_PrintFloat2(float value)
{
    int16_t whole;
    uint16_t fraction;

    if (value < 0.0f)
    {
        UART0_TxChar('-');
        value = -value;
    }

    whole = (int16_t)value;

    fraction =
        (uint16_t)
        (
            (value - (float)whole) * 100.0f + 0.5f
        );

    if (fraction >= 100)
    {
        whole++;
        fraction = 0;
    }

    UART0_PrintInt(whole);

    UART0_TxChar('.');

    if (fraction < 10)
        UART0_TxChar('0');

    UART0_PrintUInt(fraction);
}


/* ======================================================================
 * MPU STATUS DIAGNOSTICS
 * ====================================================================== */

void PrintIMUDiagnostics(void)
{
    UART0_Print(
        "IMU AX=");

    UART0_PrintInt(imu_ax);

    UART0_Print(
        " AY=");

    UART0_PrintInt(imu_ay);

    UART0_Print(
        " AZ=");

    UART0_PrintInt(imu_az);

    UART0_Print(
        " GX=");

    UART0_PrintInt(imu_gx);

    UART0_Print(
        " GY=");

    UART0_PrintInt(imu_gy);

    UART0_Print(
        " GZ=");

    UART0_PrintInt(imu_gz);

    UART0_Print("\r\n");
}


/* ======================================================================
 * MAIN
 * ====================================================================== */

int main(void)
{
    /*
     * Local copies of IMU data.
     */
    int16_t ax;
    int16_t ay;
    int16_t az;

    int16_t gx;
    int16_t gy;
    int16_t gz;

    /*
     * Receiver command copies.
     */
    uint16_t r_cmd;
    uint16_t p_cmd;
    uint16_t t_cmd;
    uint16_t y_cmd;

    /*
     * Diagnostic counters.
     */
    uint16_t print_counter = 0;

    /* ================================================================
     * HARDWARE INITIALIZATION
     * ================================================================ */

    UART0_Init();

    UART1_iBUS_Init();

    PWM_Init();

    TWI_Init();

    Timer5_Init();

    /*
     * Motors start at minimum.
     */
    SetMotorPWM(
        1000,
        1000,
        1000,
        1000);

    /*
     * Enable global interrupts.
     */
    sei();

    UART0_Print(
        "\r\n==============================\r\n");

    UART0_Print(
        "NON-BLOCKING QUAD CONTROLLER\r\n");

    UART0_Print(
        "==============================\r\n");

    UART0_Print(
        "Starting MPU-9250...\r\n");

    /*
     * Start MPU wake-up command.
     *
     * PWR_MGMT_1 = 0x00
     */
    MPU_StartWrite(
        PWR_MGMT_1,
        0x00);

    /*
     * Wait approximately 100 ms using the
     * 100 Hz scheduler.
     *
     * The CPU itself is NOT blocked.
     */
    startup_timer = 0;

    while (startup_timer < 10)
    {
        /*
         * Commands remain responsive.
         */
        ParseSerialCommand();

        if (loopFlag)
        {
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
            {
                loopFlag = 0;
            }

            startup_timer++;
        }
    }

    mpu_initialized = 1;

    UART0_Print(
        "MPU initialized.\r\n");

    UART0_Print(
        "Keep drone still - calibrating gyro...\r\n");


    /* ================================================================
     * GYRO CALIBRATION
     * ================================================================ */

    calibration_samples = 0;

    gx_sum = 0;
    gy_sum = 0;
    gz_sum = 0;

    calibration_complete = 0;

    /*
     * Calibration is performed using the same
     * asynchronous MPU read system.
     */
    while (!calibration_complete)
    {
        ParseSerialCommand();

        /*
         * Start a new MPU read if none is running.
         */
        if (!twi_busy &&
            !imu_read_pending)
        {
            if (MPU_StartRead())
            {
                imu_read_pending = 1;
            }
        }

        /*
         * Check whether the I2C ISR completed a read.
         */
        if (imu_data_ready)
        {
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
            {
                ax = imu_ax;
                ay = imu_ay;
                az = imu_az;

                gx = imu_gx;
                gy = imu_gy;
                gz = imu_gz;

                imu_data_ready = 0;
            }

            imu_read_pending = 0;

            /*
             * Accumulate gyro.
             */
            gx_sum += gx;
            gy_sum += gy;
            gz_sum += gz;

            calibration_samples++;

            if (calibration_samples >= 500)
            {
                gx_bias =
                    gx_sum / 500.0f;

                gy_bias =
                    gy_sum / 500.0f;

                gz_bias =
                    gz_sum / 500.0f;

                calibration_complete = 1;
            }
        }
    }

    UART0_Print(
        "Gyro calibrated.\r\n");

    UART0_Print(
        "*** UNARMED ***\r\n");


    /* ================================================================
     * MAIN CONTROL LOOP
     * ================================================================ */

    while (1)
    {
        /*
         * Process laptop commands immediately.
         */
        ParseSerialCommand();

        /*
         * Wait for 100 Hz scheduler flag.
         */
        if (!loopFlag)
            continue;

        /*
         * Clear scheduler flag atomically.
         */
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        {
            loopFlag = 0;
        }


        /* ============================================================
         * COPY RECEIVER DATA
         * ============================================================ */

        ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        {
            r_cmd = roll_us;
            p_cmd = pitch_us;
            t_cmd = throttle_us;
            y_cmd = yaw_us;
        }


        /* ============================================================
         * START MPU READ
         *
         * IMPORTANT:
         *
         * This function only starts the I2C transaction.
         *
         * It does NOT wait for the MPU.
         * The TWI ISR performs the actual transfer.
         * ============================================================ */

        static uint8_t twi_timeout_counter = 0;

        if (twi_busy || imu_read_pending)
        {
            twi_timeout_counter++;
            
            /* If I2C hangs for >20ms (2 ticks at 100Hz loop), force a hard reset */
            if (twi_timeout_counter > 2)
            {
                TWCR = 0;

                twi_busy = 0;
                twi_mode = TWI_IDLE;
                imu_read_pending = 0;

                TWI_Init();

                twi_timeout_counter = 0;
                imu_fail_count++;
            }
        }
        else
        {
            twi_timeout_counter = 0;
            
            if (MPU_StartRead())
            {
                imu_read_pending = 1;
            }
        }


        /* ============================================================
         * PROCESS COMPLETED MPU READ
         * ============================================================ */

        if (imu_data_ready)
        {
            /*
             * Copy the data atomically.
             */
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
            {
                ax = imu_ax;
                ay = imu_ay;
                az = imu_az;

                gx = imu_gx;
                gy = imu_gy;
                gz = imu_gz;

                imu_data_ready = 0;
            }

            imu_read_pending = 0;

            imu_fail_count = 0;


            /* ========================================================
             * ACCELEROMETER ATTITUDE
             * ======================================================== */

            {
                float accelRoll;
                float accelPitch;

                accelRoll =
                    atan2f(
                        (float)ay,
                        (float)az)
                    * 180.0f / M_PI;

                accelPitch =
                    atan2f(
                        -(float)ax,
                        sqrtf(
                            ((float)ay * (float)ay) +
                            ((float)az * (float)az)))
                    * 180.0f / M_PI;


                /* ====================================================
                 * COMPLEMENTARY FILTER
                 * ==================================================== */

                roll =
                    0.98f *
                    (
                        roll +
                        (
                            ((float)gx - gx_bias)
                            / 131.0f
                        ) * DT
                    )
                    +
                    0.02f * accelRoll;


                pitch =
                    0.98f *
                    (
                        pitch +
                        (
                            ((float)gy - gy_bias)
                            / 131.0f
                        ) * DT
                    )
                    +
                    0.02f * accelPitch;


                /*
                 * Yaw from gyro only.
                 *
                 * MPU-9250 magnetometer is NOT used here.
                 */
                yaw +=
                    (
                        ((float)gz - gz_bias)
                        / 131.0f
                    ) * DT;
            }
        }


        /* ============================================================
         * UNARMED STATE
         * ============================================================ */

        if (currentState == UNARMED)
        {
            /*
             * ALWAYS minimum throttle.
             */
            SetMotorPWM(
                1000,
                1000,
                1000,
                1000);


            /* ========================================================
             * ARMING STICK
             *
             * Throttle < 1050
             * Yaw > 1900
             *
             * 300 cycles = 3 seconds
             * ======================================================== */

            if ((t_cmd < 1050) &&
                (y_cmd > 1900))
            {
                if (stick_timer < 300)
                    stick_timer++;
            }
            else
            {
                stick_timer = 0;
            }


            /* ========================================================
             * ARM
             * ======================================================== */

            if ((ready_to_arm == 1) &&
                (stick_timer >= 300))
            {
                currentState = ARMED;

                integral = 0.0f;
                prev_error = 0.0f;

                stick_timer = 0;

                UART0_Print(
                    "\r\n*** ARMED ***\r\n");
            }


            /* ========================================================
             * UNARMED TELEMETRY
             *
             * Integer only.
             * No sprintf.
             * ======================================================== */

            print_counter++;

            if (print_counter >= 50)
            {
                print_counter = 0;

                UART0_Print(
                    "UNARMED | Axis=");

                UART0_TxChar(test_axis);

                UART0_Print(
                    " | Kp=");
                UART0_PrintFloat2(kP);

                UART0_Print(
                    " Ki=");
                UART0_PrintFloat2(kI);

                UART0_Print(
                    " Kd=");
                UART0_PrintFloat2(kD);
				
				UART0_Print(
                    " | Src=");

                UART0_TxChar(cmd_src);

                UART0_Print(
                    " | Thr=");

                UART0_PrintUInt(
                    laptop_throttle);

                UART0_Print(
                    " | Ready=");

                UART0_PrintUInt(
                    ready_to_arm);

                UART0_Print(
                    " | Stick=");

                UART0_PrintUInt(
                    stick_timer);

                UART0_Print(
                    "/300\r\n");
            }
        }


        /* ============================================================
         * ARMED STATE
         * ============================================================ */

        else
        {
            float setpoint = 0.0f;
            float current_angle = 0.0f;

            uint16_t active_throttle;


            /* ========================================================
             * THROTTLE SOURCE
             * ======================================================== */

            if (cmd_src == 'I')
                active_throttle = t_cmd;
            else
                active_throttle = laptop_throttle;


            /*
             * Safety limits.
             */
            if (active_throttle < 1000)
                active_throttle = 1000;

            if (active_throttle > 2000)
                active_throttle = 2000;


            /* ========================================================
             * SETPOINT
             * ======================================================== */

            if (cmd_src == 'I')
            {
                if (test_axis == 'R')
                {
                    setpoint =
                        -((float)r_cmd - 1500.0f)
                        * (30.0f / 500.0f);
                }

                else if (test_axis == 'P')
                {
                    setpoint =
                        -((float)p_cmd - 1500.0f)
                        * (30.0f / 500.0f);
                }

                else if (test_axis == 'Y')
                {
                    setpoint =
                        -((float)y_cmd - 1500.0f)
                        * (180.0f / 500.0f);
                }
            }


            /* ========================================================
             * CURRENT ANGLE
             * ======================================================== */

            if (test_axis == 'R')
                current_angle = roll;

            else if (test_axis == 'P')
                current_angle = pitch;

            else if (test_axis == 'Y')
                current_angle = yaw;


            /* ========================================================
             * PID
             * ======================================================== */

            {
                float error;
                float derivative;
                float pid_output;

                float rollOut = 0.0f;
                float pitchOut = 0.0f;
                float yawOut = 0.0f;


                error =
                    setpoint - current_angle;


                integral +=
                    error * DT;


                /*
                 * Integral anti-windup.
                 */
                if (integral > 400.0f)
                    integral = 400.0f;

                if (integral < -400.0f)
                    integral = -400.0f;


                derivative =
                    (error - prev_error)
                    / DT;


                prev_error = error;


                pid_output =
                    (kP * error) +
                    (kI * integral) +
                    (kD * derivative);


                /* ====================================================
                 * AXIS SELECTION
                 * ==================================================== */

                if (test_axis == 'R')
                    rollOut = pid_output;

                else if (test_axis == 'P')
                    pitchOut = pid_output;

                else if (test_axis == 'Y')
                    yawOut = pid_output;


                /* ====================================================
                 * MOTOR MIXER
                 * ==================================================== */

                int16_t m1_calc;
                int16_t m2_calc;
                int16_t m3_calc;
                int16_t m4_calc;


                m1_calc =
                    (int16_t)active_throttle +
                    (int16_t)rollOut -
                    (int16_t)pitchOut -
                    (int16_t)yawOut;


                m2_calc =
                    (int16_t)active_throttle +
                    (int16_t)rollOut +
                    (int16_t)pitchOut +
                    (int16_t)yawOut;


                m3_calc =
                    (int16_t)active_throttle -
                    (int16_t)rollOut -
                    (int16_t)pitchOut +
                    (int16_t)yawOut;


                m4_calc =
                    (int16_t)active_throttle -
                    (int16_t)rollOut +
                    (int16_t)pitchOut -
                    (int16_t)yawOut;


                /* ====================================================
                 * MOTOR OUTPUT
                 * ==================================================== */

                SetMotorPWM(
                    m1_calc,
                    m2_calc,
                    m3_calc,
                    m4_calc);
            }


            /* ========================================================
             * DISARM STICK
             * ======================================================== */

            if ((t_cmd < 1050) &&
                (y_cmd > 1900))
            {
                if (stick_timer < 300)
                    stick_timer++;
            }
            else
            {
                stick_timer = 0;
            }


            /* ========================================================
             * DISARM
             * ======================================================== */

            if (stick_timer >= 300)
            {
                currentState = UNARMED;

                ready_to_arm = 0;

                stick_timer = 0;

                integral = 0.0f;
                prev_error = 0.0f;

                SetMotorPWM(
                    1000,
                    1000,
                    1000,
                    1000);

                UART0_Print(
                    "\r\n*** DISARMED ***\r\n");
            }


            /* ========================================================
             * ARMED DIAGNOSTICS
             * ======================================================== */

            diagnostic_counter++;

            if (diagnostic_counter >= 25)
            {
                diagnostic_counter = 0;

                UART0_Print("ARMED | Thr=");
                UART0_PrintUInt(active_throttle);

                UART0_Print(" | R=");
                UART0_PrintInt((int16_t)(roll * 10.0f));

                UART0_Print(" | P=");
                UART0_PrintInt((int16_t)(pitch * 10.0f));

                UART0_Print(" | Y=");
                UART0_PrintInt((int16_t)(yaw * 10.0f));

                UART0_Print(" | M1=");
                UART0_PrintUInt(m1_pwm);
                UART0_Print(" M2=");
                UART0_PrintUInt(m2_pwm);
                UART0_Print(" M3=");
                UART0_PrintUInt(m3_pwm);
                UART0_Print(" M4=");
                UART0_PrintUInt(m4_pwm);

                UART0_Print(" | IERR=");
                UART0_PrintUInt(imu_fail_count);

                UART0_Print("\r\n");
            }
        }
    }
}