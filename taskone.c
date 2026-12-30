/*
 * ======================================================================
 * HARDWARE WIRING (MPU9250 to Arduino Mega 2560)
 * ======================================================================
 * 
 * MPU9250 Pin    Arduino Mega Pin    Notes
 * -----------    ----------------    -----------------------------------
 * VCC       ->   5V or 3.3V          Power
 * GND       ->   GND                 Ground
 * SCL       ->   Pin 21 (SCL)        I2C Clock
 * SDA       ->   Pin 20 (SDA)        I2C Data
 * 
 * ======================================================================
 */

#define F_CPU 16000000UL

#include <avr/io.h>
#include <util/delay.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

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

#define DT 0.01f // 10ms loop time

float roll  = 0.0f;
float pitch = 0.0f;
float yaw   = 0.0f; 

float gx_bias = 0.0f;
float gy_bias = 0.0f;
float gz_bias = 0.0f;

//=====================================================
// UART
//=====================================================

void UART0_Init(void)
{
    uint16_t ubrr = 103; // 9600 baud for 16MHz

    UBRR0H = (ubrr >> 8);
    UBRR0L = ubrr;

    UCSR0B = (1 << TXEN0);

    UCSR0C =
        (1 << UCSZ01) |
        (1 << UCSZ00);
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
    TWCR =
        (1 << TWINT) |
        (1 << TWSTA) |
        (1 << TWEN);

    while (!(TWCR & (1 << TWINT)));
}

void TWI_Stop(void)
{
    TWCR =
        (1 << TWINT) |
        (1 << TWEN) |
        (1 << TWSTO);

    _delay_us(10);
}

void TWI_Write(uint8_t data)
{
    TWDR = data;

    TWCR =
        (1 << TWINT) |
        (1 << TWEN);

    while (!(TWCR & (1 << TWINT)));
}

uint8_t TWI_Read_ACK(void)
{
    TWCR =
        (1 << TWINT) |
        (1 << TWEN) |
        (1 << TWEA);

    while (!(TWCR & (1 << TWINT)));

    return TWDR;
}

uint8_t TWI_Read_NACK(void)
{
    TWCR =
        (1 << TWINT) |
        (1 << TWEN);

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
    // Wake up the MPU9250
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
    *accelRoll =
        atan2f((float)ay,
               (float)az)
        * 180.0f / M_PI;

    *accelPitch =
        atan2f(-(float)ax,
               sqrtf((float)ay * ay +
                     (float)az * az))
        * 180.0f / M_PI;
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
    char buffer[128];

    int16_t ax, ay, az;
    int16_t gx, gy, gz;

    float accelRoll;
    float accelPitch;

    float gyroXrate;
    float gyroYrate;
    float gyroZrate; 

    UART0_Init();
    TWI_Init();
    MPU9250_Init();

    UART0_Print("Keep drone still...\r\n");

    CalibrateGyro();

    UART0_Print("Gyro calibrated\r\n");

    // Initialize filter angles
    ax = MPU9250_Read16(ACCEL_XOUT_H);
    ay = MPU9250_Read16(ACCEL_YOUT_H);
    az = MPU9250_Read16(ACCEL_ZOUT_H);

    CalculateAccelAngles(
        ax,
        ay,
        az,
        &roll,
        &pitch);

    while (1)
    {
        //=========================================
        // Read accelerometer
        //=========================================
        ax = MPU9250_Read16(ACCEL_XOUT_H);
        ay = MPU9250_Read16(ACCEL_YOUT_H);
        az = MPU9250_Read16(ACCEL_ZOUT_H);

        //=========================================
        // Read gyro
        //=========================================
        gx = MPU9250_Read16(GYRO_XOUT_H);
        gy = MPU9250_Read16(GYRO_YOUT_H);
        gz = MPU9250_Read16(GYRO_ZOUT_H);

        //=========================================
        // Accelerometer angles
        //=========================================
        CalculateAccelAngles(
            ax,
            ay,
            az,
            &accelRoll,
            &accelPitch);

        //=========================================
        // Convert gyro to deg/s (assuming +/- 250 deg/s)
        //=========================================
        gyroXrate = (gx - gx_bias) / 131.0f;
        gyroYrate = (gy - gy_bias) / 131.0f;
        gyroZrate = (gz - gz_bias) / 131.0f;

        //=========================================
        // Complementary filter for Roll and Pitch
        // Integration for Yaw
        //=========================================
        roll =
            0.98f *
            (roll + gyroXrate * DT)
            +
            0.02f *
            accelRoll;

        pitch =
            0.98f *
            (pitch + gyroYrate * DT)
            +
            0.02f *
            accelPitch;

        yaw = yaw + (gyroZrate * DT);

        //=========================================
        // Print
        //=========================================
        int roll10  = (int)(roll * 10.0f);
        int pitch10 = (int)(pitch * 10.0f);
        int yaw10   = (int)(yaw * 10.0f);

        sprintf(buffer,
                "R=%c%d.%d  P=%c%d.%d  Y=%c%d.%d\r\n",
                (roll10 < 0) ? '-' : ' ', abs(roll10 / 10), abs(roll10 % 10),
                (pitch10 < 0) ? '-' : ' ', abs(pitch10 / 10), abs(pitch10 % 10),
                (yaw10 < 0) ? '-' : ' ', abs(yaw10 / 10), abs(yaw10 % 10));

        UART0_Print(buffer);

        _delay_ms(10);
    }
}