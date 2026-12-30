#ifndef F_CPU
#define F_CPU 16000000UL // Arduino Mega runs at 16MHz
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdlib.h> // Required for itoa() and atoi()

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
    OCR3A = 1000; // Pin 5
    OCR4A = 1000; // Pin 6
    OCR4B = 1000; // Pin 7
    OCR4C = 1000; // Pin 8
}

// ==========================================
// USART0 (USB Serial) for Debug & Input
// ==========================================
void uart0_init(void) {
    // 115200 Baud Rate at 16MHz (Double Speed Mode)
    uint16_t ubrr = 16;
    UBRR0H = (unsigned char)(ubrr >> 8);
    UBRR0L = (unsigned char)ubrr;
    
    UCSR0A = (1 << U2X0);
    // Enable both transmitting and receiving data
    UCSR0B = (1 << TXEN0) | (1 << RXEN0); 
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00); // 8 Data bits, 1 Stop bit
}

// Bare-metal function to send a single character to the PC
void uart0_transmit(char data) {
    // Wait for empty transmit buffer
    while (!(UCSR0A & (1 << UDRE0)));
    UDR0 = data;
}

// Bare-metal function to receive a single character from the PC
char uart0_receive(void) {
    // Wait for data to be received
    while (!(UCSR0A & (1 << RXC0)));
    return UDR0;
}

// Bare-metal function to send a string to the PC
void uart0_print(const char* str) {
    while (*str) {
        uart0_transmit(*str++);
    }
}

// Function to read a full line from the terminal until Enter is pressed
void uart0_read_line(char* buffer, uint8_t max_length) {
    uint8_t index = 0;
    char c;
    while (1) {
        c = uart0_receive();
        
        // Handle backspace/delete gracefully
        if (c == '\b' || c == 127) {
            if (index > 0) {
                index--;
                uart0_print("\b \b"); 
            }
            continue;
        }
        
        // Check for Carriage Return or Line Feed (Enter key)
        if (c == '\r' || c == '\n') {
            buffer[index] = '\0'; // Null-terminate the string
            uart0_print("\r\n");  
            break;
        }
        
        // Store the character if there is space in the buffer
        if (index < max_length - 1) {
            buffer[index++] = c;
            uart0_transmit(c); // Echo character back to the screen so you can see it
        }
    }
}

// ==========================================
// Main Execution
// ==========================================
int main(void) {
    pwm_init();
    uart0_init(); // Initialize PC Serial for both Input and Output
    
    uint16_t throttle_val;
    char input_buffer[16];
    char print_buffer[10];

    uart0_print("System Initialized. Awaiting Manual Input.\r\n\n");

    while (1) {
        // 1. Prompt for input
        uart0_print("Input throttle command (1000 - 2000): ");
        
        // 2. Read the string from the serial terminal
        uart0_read_line(input_buffer, sizeof(input_buffer));
        
        // 3. Convert the string to an integer
        throttle_val = atoi(input_buffer);
        
        // 4. Validate the number bounds
        if (throttle_val >= 1000 && throttle_val <= 2000) {
            // Timer ticks = Microseconds * 2
            uint16_t timer_ticks = throttle_val * 2;

            // Apply throttle to Timer 3 (Pin 5) and Timer 4 (Pins 6, 7, 8)
            OCR3A = timer_ticks; 
            OCR4A = timer_ticks; 
            OCR4B = timer_ticks; 
            OCR4C = timer_ticks; 
            
            // Print confirmation
            uart0_print("Success. Throttle CMD set to: ");
            itoa(throttle_val, print_buffer, 10);
            uart0_print(print_buffer);
            uart0_print(" us\r\n\n");
        } else {
            // Re-prompt if the input string is invalid or out of bounds
            uart0_print("invalid command\r\n\n");
        }
    }
}