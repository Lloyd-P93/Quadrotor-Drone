#ifndef F_CPU
#define F_CPU 16000000UL // Arduino Mega runs at 16MHz
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdlib.h> // Required for itoa()

// Global variables for i-BUS parsing
volatile uint16_t rc_channels[14];
volatile uint8_t ibus_frame_ready = 0;

// ==========================================
// PWM Configuration for Pins 5, 6, 7, 8
// ==========================================
void pwm_init(void) {
    // Set Pin directions to Output
    // Pin 5 is PE3 (Timer 3, Channel A)
    DDRE |= (1 << PE3);
    
    // Pins 6, 7, 8 are PH3, PH4, PH5 (Timer 4, Channels A, B, C)
    DDRH |= (1 << PH3) | (1 << PH4) | (1 << PH5);

    // Timer 3 Configuration (Pin 5) - Fast PWM Mode 14, Prescaler 8
    TCCR3A = (1 << COM3A1) | (1 << WGM31);
    TCCR3B = (1 << WGM33) | (1 << WGM32) | (1 << CS31);
    ICR3 = 40000; // 50Hz

    // Timer 4 Configuration (Pins 6, 7, 8) - Fast PWM Mode 14, Prescaler 8
    TCCR4A = (1 << COM4A1) | (1 << COM4B1) | (1 << COM4C1) | (1 << WGM41);
    TCCR4B = (1 << WGM43) | (1 << WGM42) | (1 << CS41);
    ICR4 = 40000; // 50Hz

    // Initialize all motors to 1000us (Zero Throttle - 2000 ticks)
    OCR3A = 2000; // Pin 5
    OCR4A = 2000; // Pin 6
    OCR4B = 2000; // Pin 7
    OCR4C = 2000; // Pin 8
}

// ==========================================
// USART0 (USB Serial) for Debug Printing
// ==========================================
void uart0_init(void) {
    // 115200 Baud Rate at 16MHz (Double Speed Mode)
    uint16_t ubrr = 16;
    UBRR0H = (unsigned char)(ubrr >> 8);
    UBRR0L = (unsigned char)ubrr;
    
    UCSR0A = (1 << U2X0);
    UCSR0B = (1 << TXEN0); // Only need to transmit data out to the PC
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00); // 8 Data bits, 1 Stop bit
}

// Bare-metal function to send a single character to the PC
void uart0_transmit(char data) {
    // Wait for empty transmit buffer
    while (!(UCSR0A & (1 << UDRE0)));
    UDR0 = data;
}

// Bare-metal function to send a string to the PC
void uart0_print(const char* str) {
    while (*str) {
        uart0_transmit(*str++);
    }
}

// ==========================================
// USART1 (RX1) for i-BUS Receiver
// ==========================================
void uart1_init(void) {
    // i-BUS baud rate is 115200
    uint16_t ubrr = 16;
    UBRR1H = (unsigned char)(ubrr >> 8);
    UBRR1L = (unsigned char)ubrr;
    
    UCSR1A = (1 << U2X1);
    UCSR1B = (1 << RXEN1) | (1 << RXCIE1); // Enable receiver and RX interrupt
    UCSR1C = (1 << UCSZ11) | (1 << UCSZ10);
}

// USART1 RX Interrupt: Parses the i-BUS stream from the FS-iA6B
ISR(USART1_RX_vect) {
    static uint8_t ibus_buf[32];
    static uint8_t ibus_idx = 0;
    uint8_t c = UDR1; 

    if (ibus_idx == 0 && c != 0x20) return;
    if (ibus_idx == 1 && c != 0x40) { 
        ibus_idx = 0; 
        return; 
    }

    ibus_buf[ibus_idx++] = c;

    if (ibus_idx == 32) {
        uint16_t checksum = 0xFFFF;
        
        for (int i = 0; i < 30; i++) {
            checksum -= ibus_buf[i];
        }
        
        uint16_t rx_checksum = ibus_buf[30] | (ibus_buf[31] << 8);

        if (checksum == rx_checksum) {
            for (int i = 0; i < 14; i++) {
                rc_channels[i] = ibus_buf[2 + (i * 2)] | (ibus_buf[3 + (i * 2)] << 8);
            }
            ibus_frame_ready = 1;
        }
        ibus_idx = 0;
    }
}

// ==========================================
// Main Execution
// ==========================================
int main(void) {
    pwm_init();
    uart0_init(); // Initialize PC Serial output
    uart1_init(); // Initialize i-BUS input
    
    // Enable Global Interrupts
    sei();

    uint16_t throttle_val = 1000;
    char print_buffer[10];

    uart0_print("System Initialized.\r\n");

    while (1) {
        if (ibus_frame_ready) {
            ibus_frame_ready = 0;
            
            // Channel 3 is throttle on standard FlySky layout
            throttle_val = rc_channels[2]; 

            // Safety Constraint Bounds
            if (throttle_val < 1000) throttle_val = 1000;
            if (throttle_val > 2000) throttle_val = 2000;

            // Timer ticks = Microseconds * 2
            uint16_t timer_ticks = throttle_val * 2;

            // Apply throttle to Timer 3 (Pin 5) and Timer 4 (Pins 6, 7, 8)
            OCR3A = timer_ticks; 
            OCR4A = timer_ticks; 
            OCR4B = timer_ticks; 
            OCR4C = timer_ticks; 
            
            // Print the throttle value to the Serial Monitor
            uart0_print("Throttle CMD: ");
            itoa(throttle_val, print_buffer, 10); // Convert integer to string
            uart0_print(print_buffer);
            uart0_print(" us\r\n");
        }
    }
}