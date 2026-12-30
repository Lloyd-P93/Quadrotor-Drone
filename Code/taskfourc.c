#include <util/delay.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

//=====================================================
// MPU6050/9250 REGISTERS
//=====================================================
#define MPU_ADDR 0x68
#define PWR_MGMT_1   0x6B
#define ACCEL_XOUT_H 0x3B
#define ACCEL_YOUT_H 0x3D
#define ACCEL_ZOUT_H 0x3F
#define GYRO_XOUT_H  0x43
#define GYRO_YOUT_H  0x45
#define GYRO_ZOUT_H  0x47

//=====================================================
// SENSOR & ATTITUDE VARIABLES
//=====================================================
#define DT 0.01f // 100Hz loop

float roll  = 0.0f;
float pitch = 0.0f;
float yaw   = 0.0f;

float gx_bias = 0.0f;
float gy_bias = 0.0f;
float gz_bias = 0.0f;

//=====================================================
// MOTOR PWM VARIABLES
//=====================================================
uint16_t m1_pwm = 1000; // Front Left
uint16_t m2_pwm = 1000; // Back Left
uint16_t m3_pwm = 1000; // Front Right
uint16_t m4_pwm = 1000; // Back Right

void PWM_Init(void) {
DDRE |= (1 << PE3);
DDRH |= (1 << PH3) | (1 << PH4) | (1 << PH5);

TCCR3A = (1 << COM3A1) | (1 << WGM31);
TCCR3B = (1 << WGM33) | (1 << WGM32) | (1 << CS31);
ICR3 = 40000;

TCCR4A = (1 << COM4A1) | (1 << COM4B1) | (1 << COM4C1) | (1 << WGM41);
TCCR4B = (1 << WGM43) | (1 << WGM42) | (1 << CS41);
ICR4 = 40000;

OCR3A = 2000; 
OCR4A = 2000; 
OCR4B = 2000; 
OCR4C = 2000; 
}

//=====================================================
// UART0 (USB Serial) & UART1 (i-BUS)
//=====================================================
void UART0_Init(void) {
uint16_t ubrr = 16;
UBRR0H = (ubrr >> 8);
UBRR0L = ubrr;
UCSR0A = (1 << U2X0);
UCSR0B = (1 << TXEN0);
UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

void UART0_TxChar(char c) {
while (!(UCSR0A & (1 << UDRE0)));
UDR0 = c;
}

void UART0_Print(char *str) {
while (*str) UART0_TxChar(*str++);
}

volatile uint16_t roll_us     = 1500;
volatile uint16_t pitch_us    = 1500;
volatile uint16_t throttle_us = 1000;
volatile uint16_t yaw_us      = 1500;

volatile uint8_t ibusIndex = 0;
volatile uint8_t ibusBuffer[32];

void UART1_iBUS_Init(void) {
uint16_t ubrr = 16;
UBRR1H = (ubrr >> 8);
UBRR1L = ubrr;
UCSR1A = (1 << U2X1);
UCSR1B = (1 << RXEN1) | (1 << RXCIE1);
UCSR1C = (1 << UCSZ11) | (1 << UCSZ10);
}

ISR(USART1_RX_vect) {
uint8_t data = UDR1;
if (ibusIndex == 0 && data != 0x20) return;
if (ibusIndex == 1 && data != 0x40) { ibusIndex = 0; return; }
ibusBuffer[ibusIndex++] = data;

if (ibusIndex == 32) {
    ibusIndex = 0;
    uint16_t checksum = 0xFFFF;
    for (int i = 0; i < 30; i++) checksum -= ibusBuffer[i];
    uint16_t rx_checksum = ibusBuffer[30] | (ibusBuffer[31] << 8);

    if (checksum == rx_checksum) {
        roll_us     = ibusBuffer[2] | (ibusBuffer[3] << 8);
        pitch_us    = ibusBuffer[4] | (ibusBuffer[5] << 8);
        throttle_us = ibusBuffer[6] | (ibusBuffer[7] << 8);
        yaw_us      = ibusBuffer[8] | (ibusBuffer[9] << 8);
    }
}
}

//=====================================================
// LOOP TIMER & TWI (I2C) WITH TIMEOUTS
//=====================================================
volatile uint8_t loopFlag = 0;

void Timer5_Init(void) {
TCCR5A = 0x00;
TCCR5B = (1 << WGM52) | (1 << CS51) | (1 << CS50);
OCR5A = 2499;
TIMSK5 |= (1 << OCIE5A);
}

ISR(TIMER5_COMPA_vect) { loopFlag = 1; }

void TWI_Init(void) {
TWSR = 0x00;
TWBR = 72;
TWCR = (1 << TWEN);
}

void TWI_Start(void) {
TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
uint16_t timeout = 10000;
while (!(TWCR & (1 << TWINT)) && timeout > 0) timeout--;
}

void TWI_Stop(void) {
TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWSTO);
uint16_t timeout = 10000;
while ((TWCR & (1 << TWSTO)) && timeout > 0) timeout--;
}

void TWI_Write(uint8_t data) {
TWDR = data;
TWCR = (1 << TWINT) | (1 << TWEN);
uint16_t timeout = 10000;
while (!(TWCR & (1 << TWINT)) && timeout > 0) timeout--;
}

uint8_t TWI_Read_ACK(void) {
TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWEA);
uint16_t timeout = 10000;
while (!(TWCR & (1 << TWINT)) && timeout > 0) timeout--;
return TWDR;
}

uint8_t TWI_Read_NACK(void) {
TWCR = (1 << TWINT) | (1 << TWEN);
uint16_t timeout = 10000;
while (!(TWCR & (1 << TWINT)) && timeout > 0) timeout--;
return TWDR;
}

//=====================================================
// IMU FUNCTIONS
//=====================================================
void MPU_Write(uint8_t reg, uint8_t data) {
TWI_Start();
TWI_Write((MPU_ADDR << 1) | 0);
TWI_Write(reg);
TWI_Write(data);
TWI_Stop();
}

int16_t MPU_Read16(uint8_t reg) {
int16_t value;
TWI_Start();
TWI_Write((MPU_ADDR << 1) | 0);
TWI_Write(reg);
TWI_Start();
TWI_Write((MPU_ADDR << 1) | 1);
value = ((int16_t)TWI_Read_ACK()) << 8;
value |= TWI_Read_NACK();
TWI_Stop();
return value;
}

void CalibrateGyro(void) {
long gx_sum = 0, gy_sum = 0, gz_sum = 0;
for (int i = 0; i < 1000; i++) {
gx_sum += MPU_Read16(GYRO_XOUT_H);
gy_sum += MPU_Read16(GYRO_YOUT_H);
gz_sum += MPU_Read16(GYRO_ZOUT_H);
_delay_ms(2);
}
gx_bias = gx_sum / 1000.0f;
gy_bias = gy_sum / 1000.0f;
gz_bias = gz_sum / 1000.0f;
}

//=====================================================
// MAIN
//=====================================================
int main(void) {
char buffer[150];
int16_t ax, ay, az, gx, gy, gz;
float accelRoll, accelPitch;
uint8_t printCounter = 0;

UART0_Init();       
UART1_iBUS_Init();  
TWI_Init();

MPU_Write(PWR_MGMT_1, 0x00);
_delay_ms(100);
PWM_Init();
UART0_Print("Keep drone still...\r\n");
CalibrateGyro();
UART0_Print("Gyro calibrated\r\n");


Timer5_Init();      
sei();              

while (1) {
    if (!loopFlag) continue;
    loopFlag = 0;

    uint16_t roll_cmd, pitch_cmd, throttle_cmd, yaw_cmd;

    // Safely pull the i-BUS data using an atomic block
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        roll_cmd     = roll_us;
        pitch_cmd    = pitch_us;
        throttle_cmd = throttle_us;
        yaw_cmd      = yaw_us;
    }

    // ---------------------------------------------------------
        // STANDALONE TEST MODE: Ignore i-BUS receiver
        // Hardcode the commands directly from the Arduino
        // ---------------------------------------------------------
        roll_cmd     = 1500; // Centered
        pitch_cmd    = 1500; // Centered
        throttle_cmd = 1050; // Fixed Arduino-generated test throttle
        yaw_cmd      = 1500; // Centered

    // Read IMU
    ax = MPU_Read16(ACCEL_XOUT_H);
    ay = MPU_Read16(ACCEL_YOUT_H);
    az = MPU_Read16(ACCEL_ZOUT_H);
    gx = MPU_Read16(GYRO_XOUT_H);
    gy = MPU_Read16(GYRO_YOUT_H);
    gz = MPU_Read16(GYRO_ZOUT_H);

    // Attitude calculation
    accelRoll  = atan2f((float)ay, (float)az) * 180.0f / M_PI;
    accelPitch = atan2f(-(float)ax, sqrtf((float)ay * ay + (float)az * az)) * 180.0f / M_PI;

    roll  = 0.98f * (roll + ((gx - gx_bias) / 131.0f) * DT) + 0.02f * accelRoll;
    pitch = 0.98f * (pitch + ((gy - gy_bias) / 131.0f) * DT) + 0.02f * accelPitch;

    // Target angles
    float desiredRoll  = -((float)roll_cmd - 1500.0f) * (20.0f / 500.0f);
    float desiredPitch = -((float)pitch_cmd - 1500.0f) * (20.0f / 500.0f);

    // Direct Proportional Mixer Response
    float rollOutput  = (desiredRoll - roll) * 2.0f;
    float pitchOutput = (desiredPitch - pitch) * 2.0f;
    
    // Motor Mixer (Quad X)
    if (throttle_cmd < 1020) {
        m1_pwm = 1000;
        m2_pwm = 1000;
        m3_pwm = 1000;
        m4_pwm = 1000;
    } else {
        int16_t m1_calc = throttle_cmd + rollOutput - pitchOutput; 
        int16_t m2_calc = throttle_cmd + rollOutput + pitchOutput; 
        int16_t m3_calc = throttle_cmd - rollOutput - pitchOutput; 
        int16_t m4_calc = throttle_cmd - rollOutput + pitchOutput; 
        
        m1_pwm = (m1_calc < 1000) ? 1000 : ((m1_calc > 2000) ? 2000 : m1_calc);
        m2_pwm = (m2_calc < 1000) ? 1000 : ((m2_calc > 2000) ? 2000 : m2_calc);
        m3_pwm = (m3_calc < 1000) ? 1000 : ((m3_calc > 2000) ? 2000 : m3_calc);
        m4_pwm = (m4_calc < 1000) ? 1000 : ((m4_calc > 2000) ? 2000 : m4_calc);
    }
    
    // Hard limits for safety during testing
    if (m1_pwm > 1050) m1_pwm = 1050;
    if (m2_pwm > 1050) m2_pwm = 1050;
    if (m3_pwm > 1050) m3_pwm = 1050;
    if (m4_pwm > 1050) m4_pwm = 1050;

    OCR3A = m1_pwm * 2;
    OCR4A = m2_pwm * 2;
    OCR4B = m3_pwm * 2;
    OCR4C = m4_pwm * 2;

    printCounter++;
    if (printCounter >= 50) {
        printCounter = 0; 
        sprintf(buffer, "THR=%u ATT_R=%d ATT_P=%d MOT: %u %u %u %u\r\n", 
            throttle_cmd, (int)roll, (int)pitch, m1_pwm, m2_pwm, m3_pwm, m4_pwm);
        UART0_Print(buffer);
    }
}
}