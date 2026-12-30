/*
 * ======================================================================
 * HARDWARE WIRING (MPU9250 & FS-iA6 to Arduino Mega 2560)
 * ======================================================================
 * 
 * MPU9250 Pin    Arduino Mega Pin    
 * -----------    ----------------    
 * VCC       ->   5V / 3.3V          
 * GND       ->   GND                 
 * SCL       ->   Pin 21 (SCL)        
 * SDA       ->   Pin 20 (SDA)        
 * 
 * FS-iA6 Pin     Arduino Mega Pin
 * -----------    ----------------
 * VCC       ->   5V
 * GND       ->   GND
 * i-BUS     ->   Pin 19 (RX1)      <- Used for serial receiver data
 * ======================================================================
 */

#define F_CPU 16000000UL

#include <avr/io.h>
#include <util/delay.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <avr/interrupt.h>

//=====================================================
// MPU9250 REGISTERS
//=====================================================

#define MPU9250_ADDR 0x68

#define PWR_MGMT_1   0x6B

#define ACCEL_XOUT_H 0x3B
#define ACCEL_YOUT_H 0x3D
#define ACCEL_ZOUT_H 0x3F

#define GYRO_XOUT_H  0x43
#define GYRO_YOUT_H  0x45
#define GYRO_ZOUT_H  0x47

//=====================================================
// COMPLEMENTARY FILTER
//=====================================================

#define DT 0.01f

float roll  = 0.0f;
float pitch = 0.0f;
float yaw   = 0.0f;

float gx_bias = 0.0f;
float gy_bias = 0.0f;
float gz_bias = 0.0f;

//=====================================================
// P CONTROLLER
//=====================================================

float desiredRoll;
float desiredPitch;
float desiredYaw;

float rollError;
float pitchError;
float yawError;

float rollOutput;
float pitchOutput;
float yawOutput;

float Kp_roll  = 3.0f;
float Kp_pitch = 3.0f;
float Kp_yaw   = 3.0f;

//=====================================================
// MOTOR PWM VARIABLES
//=====================================================

uint16_t m1_pwm = 1000; // Front Left
uint16_t m2_pwm = 1000; // Back Left
uint16_t m3_pwm = 1000; // Front Right
uint16_t m4_pwm = 1000; // Back Right

//=====================================================
// UART0 (USB Serial Monitor)
//=====================================================

void UART0_Init(void)
{
    // 115200 Baud for faster printing to avoid loop blocking
    uint16_t ubrr = 16; 
    UBRR0H = (ubrr >> 8);
    UBRR0L = ubrr;
    UCSR0A = (1 << U2X0); // Double speed
    UCSR0B = (1 << TXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

void UART0_TxChar(char c)
{
    while (!(UCSR0A & (1 << UDRE0)));
    UDR0 = c;
}

void UART0_Print(char *str)
{
    while (*str)
    {
        UART0_TxChar(*str++);
    }
}

//=====================================================
// UART1 (i-BUS Receiver on Pin 19)
//=====================================================

volatile uint16_t roll_us     = 1500;
volatile uint16_t pitch_us    = 1500;
volatile uint16_t throttle_us = 1000;
volatile uint16_t yaw_us      = 1500;

volatile uint8_t ibusIndex = 0;
volatile uint8_t ibusBuffer[32];

void UART1_iBUS_Init(void)
{
    // i-BUS operates at 115200 baud
    uint16_t ubrr = 16; // 115200 @ 16MHz with U2X1=1

    UBRR1H = (ubrr >> 8);
    UBRR1L = ubrr;

    UCSR1A = (1 << U2X1); // Double speed
    UCSR1B = (1 << RXEN1) | (1 << RXCIE1); // Enable RX and RX Interrupt
    UCSR1C = (1 << UCSZ11) | (1 << UCSZ10); // 8 data bits, 1 stop bit
}

// i-BUS packet parsing interrupt
ISR(USART1_RX_vect)
{
    uint8_t data = UDR1;

    // Byte 0 must be 0x20 (Length)
    if (ibusIndex == 0 && data != 0x20) {
        return; 
    }
    // Byte 1 must be 0x40 (Command)
    if (ibusIndex == 1 && data != 0x40) {
        ibusIndex = 0;
        return;
    }

    ibusBuffer[ibusIndex++] = data;

    // Full packet received
    if (ibusIndex == 32)
    {
        ibusIndex = 0;
        
        // Calculate Checksum
        uint16_t checksum = 0xFFFF;
        for (int i = 0; i < 30; i++) {
            checksum -= ibusBuffer[i];
        }

        uint16_t rx_checksum = ibusBuffer[30] | (ibusBuffer[31] << 8);

        // If checksum is valid, extract channels
        // Note: Channel mapping assumes Standard Mode 2 (AETR)
        if (checksum == rx_checksum)
        {
            roll_us     = ibusBuffer[2] | (ibusBuffer[3] << 8);
            pitch_us    = ibusBuffer[4] | (ibusBuffer[5] << 8);
            throttle_us = ibusBuffer[6] | (ibusBuffer[7] << 8);
            yaw_us      = ibusBuffer[8] | (ibusBuffer[9] << 8);
        }
    }
}

//=====================================================
// TIMER 5 (10ms Loop)
//=====================================================

volatile uint8_t loopFlag = 0;

void Timer5_Init(void)
{
    TCCR5A = 0x00;

    TCCR5B =
        (1 << WGM52) |
        (1 << CS51)  |
        (1 << CS50); // Prescaler 64

    OCR5A = 2499; // 10ms at 16MHz/64

    TIMSK5 |= (1 << OCIE5A);
}

ISR(TIMER5_COMPA_vect)
{
    loopFlag = 1;
}

//=====================================================
// TWI (I2C)
//=====================================================

void TWI_Init(void)
{
    TWSR = 0x00;
    TWBR = 72;
    TWCR = (1 << TWEN);
}

void TWI_Start(void)
{
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    while (!(TWCR & (1 << TWINT)));
}

void TWI_Stop(void)
{
    TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWSTO);
    _delay_us(10);
}

void TWI_Write(uint8_t data)
{
    TWDR = data;
    TWCR = (1 << TWINT) | (1 << TWEN);
    while (!(TWCR & (1 << TWINT)));
}

uint8_t TWI_Read_ACK(void)
{
    TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWEA);
    while (!(TWCR & (1 << TWINT)));
    return TWDR;
}

uint8_t TWI_Read_NACK(void)
{
    TWCR = (1 << TWINT) | (1 << TWEN);
    while (!(TWCR & (1 << TWINT)));
    return TWDR;
}

//=====================================================
// MPU9250
//=====================================================

void MPU9250_Write(uint8_t reg, uint8_t data)
{
    TWI_Start();
    TWI_Write((MPU9250_ADDR << 1) | 0);
    TWI_Write(reg);
    TWI_Write(data);
    TWI_Stop();
}

int16_t MPU9250_Read16(uint8_t reg)
{
    int16_t value;

    TWI_Start();
    TWI_Write((MPU9250_ADDR << 1) | 0);
    TWI_Write(reg);

    TWI_Start();
    TWI_Write((MPU9250_ADDR << 1) | 1);

    value = ((int16_t)TWI_Read_ACK()) << 8;
    value |= TWI_Read_NACK();

    TWI_Stop();
    return value;
}

void MPU9250_Init(void)
{
    MPU9250_Write(PWR_MGMT_1, 0x00);
    _delay_ms(100);
}

//=====================================================
// ANGLES FROM ACCELEROMETER
//=====================================================

void CalculateAccelAngles(int16_t ax,
                          int16_t ay,
                          int16_t az,
                          float *accelRoll,
                          float *accelPitch)
{
    *accelRoll = atan2f((float)ay, (float)az) * 180.0f / M_PI;
    *accelPitch = atan2f(-(float)ax, sqrtf((float)ay * ay + (float)az * az)) * 180.0f / M_PI;
}

//=====================================================
// GYRO CALIBRATION
//=====================================================

void CalibrateGyro(void)
{
    long gx_sum = 0;
    long gy_sum = 0;
    long gz_sum = 0;

    for (int i = 0; i < 1000; i++)
    {
        gx_sum += MPU9250_Read16(GYRO_XOUT_H);
        gy_sum += MPU9250_Read16(GYRO_YOUT_H);
        gz_sum += MPU9250_Read16(GYRO_ZOUT_H);
        _delay_ms(2);
    }

    gx_bias = gx_sum / 1000.0f;
    gy_bias = gy_sum / 1000.0f;
    gz_bias = gz_sum / 1000.0f;
}

//=====================================================
// MAIN
//=====================================================

int main(void)
{
    char buffer[350]; // Increased buffer size to handle extra strings

    int16_t ax, ay, az;
    int16_t gx, gy, gz;

    float accelRoll, accelPitch;
    float gyroXrate, gyroYrate, gyroZrate;
    
    uint8_t printCounter = 0; 

    // Initialization
    UART0_Init();       
    UART1_iBUS_Init();  
    Timer5_Init();      
    
    sei();              

    TWI_Init();
    MPU9250_Init();

    UART0_Print("Keep drone still...\r\n");
    CalibrateGyro();
    UART0_Print("Gyro calibrated\r\n");

    while (1) 
    {
        if (!loopFlag)
            continue;

        loopFlag = 0;

        //------------------------------------------------
        // MPU9250 READINGS
        //------------------------------------------------
        ax = MPU9250_Read16(ACCEL_XOUT_H);
        ay = MPU9250_Read16(ACCEL_YOUT_H);
        az = MPU9250_Read16(ACCEL_ZOUT_H);

        gx = MPU9250_Read16(GYRO_XOUT_H);
        gy = MPU9250_Read16(GYRO_YOUT_H);
        gz = MPU9250_Read16(GYRO_ZOUT_H);

        CalculateAccelAngles(ax, ay, az, &accelRoll, &accelPitch);

        gyroXrate = (gx - gx_bias) / 131.0f;
        gyroYrate = (gy - gy_bias) / 131.0f;
        gyroZrate = (gz - gz_bias) / 131.0f;

        roll = 0.98f * (roll + gyroXrate * DT) + 0.02f * accelRoll;
        pitch = 0.98f * (pitch + gyroYrate * DT) + 0.02f * accelPitch;
        yaw = yaw + (gyroZrate * DT);

        //------------------------------------------------
        // COMMANDS FROM i-BUS
        // Mapping: 1000-2000us -> -20.0 to 20.0 degrees
        //------------------------------------------------
        desiredRoll  = -((float)roll_us - 1500.0f) * (20.0f / 500.0f);
        desiredPitch = -((float)pitch_us - 1500.0f) * (20.0f / 500.0f);
        desiredYaw   = -((float)yaw_us - 1500.0f) * (20.0f / 500.0f);

        //------------------------------------------------
        // ERRORS
        //------------------------------------------------
        rollError  = desiredRoll - roll;
        pitchError = desiredPitch - pitch;
        yawError   = desiredYaw - yaw;

        //------------------------------------------------
        // P CONTROLLER
        //------------------------------------------------
        rollOutput  = Kp_roll * rollError;
        pitchOutput = Kp_pitch * pitchError;
        yawOutput   = Kp_yaw * yawError;

        //------------------------------------------------
        // MOTOR MIXER (Quad X)
        //------------------------------------------------
        
        // Prevent motors from spinning if throttle is idle (< 1050us)
        if (throttle_us < 1050) 
        {
            m1_pwm = 1000;
            m2_pwm = 1000;
            m3_pwm = 1000;
            m4_pwm = 1000;
        } 
        else 
        {
            // Cast outputs to integers to generate PWM signals
            int16_t rOut = (int16_t)rollOutput;
            int16_t pOut = (int16_t)pitchOutput;
            int16_t yOut = (int16_t)yawOutput;
            
            // Standard Quad X mixing arithmetic
            int16_t m1_calc = throttle_us + rOut - pOut - yOut; // Front Left
            int16_t m2_calc = throttle_us + rOut + pOut + yOut; // Back Left
            int16_t m3_calc = throttle_us - rOut - pOut + yOut; // Front Right
            int16_t m4_calc = throttle_us - rOut + pOut - yOut; // Back Right
            
            // Constrain outputs to standard 1000-2000us PWM range
            m1_pwm = (m1_calc < 1000) ? 1000 : ((m1_calc > 2000) ? 2000 : m1_calc);
            m2_pwm = (m2_calc < 1000) ? 1000 : ((m2_calc > 2000) ? 2000 : m2_calc);
            m3_pwm = (m3_calc < 1000) ? 1000 : ((m3_calc > 2000) ? 2000 : m3_calc);
            m4_pwm = (m4_calc < 1000) ? 1000 : ((m4_calc > 2000) ? 2000 : m4_calc);
        }

        //------------------------------------------------
        // UART OUTPUT (Paced via Counter)
        //------------------------------------------------
        printCounter++;
        
        // Print only every 50 loops (500ms delay)
        if (printCounter >= 50) 
        {
            printCounter = 0; 

            int cmdRoll10  = (int)(desiredRoll * 10.0f);
            int cmdPitch10 = (int)(desiredPitch * 10.0f);
            int cmdYaw10   = (int)(desiredYaw * 10.0f);

            int roll10  = (int)(roll * 10.0f);
            int pitch10 = (int)(pitch * 10.0f);
            int yaw10   = (int)(yaw * 10.0f); 

            int errRoll10  = (int)(rollError * 10.0f);
            int errPitch10 = (int)(pitchError * 10.0f);
            int errYaw10   = (int)(yawError * 10.0f);

            int outRoll10  = (int)(rollOutput * 10.0f);
            int outPitch10 = (int)(pitchOutput * 10.0f);
            int outYaw10   = (int)(yawOutput * 10.0f);

            sprintf(buffer,
                "RC T=%u R=%u P=%u Y=%u\r\n"
                "CMD R=%c%d.%d P=%c%d.%d Y=%c%d.%d\r\n"
                "ATT R=%c%d.%d P=%c%d.%d Y=%c%d.%d\r\n" 
                "ERR R=%c%d.%d P=%c%d.%d Y=%c%d.%d\r\n"
                "OUT R=%c%d.%d P=%c%d.%d Y=%c%d.%d\r\n"
                "MOT FL(M1)=%u BL(M2)=%u FR(M3)=%u BR(M4)=%u\r\n" // Motor Output line
                "------------------------\r\n", 

                throttle_us, roll_us, pitch_us, yaw_us,

                (cmdRoll10 < 0) ? '-' : ' ', abs(cmdRoll10/10), abs(cmdRoll10%10),
                (cmdPitch10 < 0) ? '-' : ' ', abs(cmdPitch10/10), abs(cmdPitch10%10),
                (cmdYaw10 < 0) ? '-' : ' ', abs(cmdYaw10/10), abs(cmdYaw10%10),

                (roll10 < 0) ? '-' : ' ', abs(roll10/10), abs(roll10%10),
                (pitch10 < 0) ? '-' : ' ', abs(pitch10/10), abs(pitch10%10),
                (yaw10 < 0) ? '-' : ' ', abs(yaw10/10), abs(yaw10%10),

                (errRoll10 < 0) ? '-' : ' ', abs(errRoll10/10), abs(errRoll10%10),
                (errPitch10 < 0) ? '-' : ' ', abs(errPitch10/10), abs(errPitch10%10),
                (errYaw10 < 0) ? '-' : ' ', abs(errYaw10/10), abs(errYaw10%10),

                (outRoll10 < 0) ? '-' : ' ', abs(outRoll10/10), abs(outRoll10%10),
                (outPitch10 < 0) ? '-' : ' ', abs(outPitch10/10), abs(outPitch10%10),
                (outYaw10 < 0) ? '-' : ' ', abs(outYaw10/10), abs(outYaw10%10),
                
                m1_pwm, m2_pwm, m3_pwm, m4_pwm); // Print motor outputs

            UART0_Print(buffer);
        }
    }
}