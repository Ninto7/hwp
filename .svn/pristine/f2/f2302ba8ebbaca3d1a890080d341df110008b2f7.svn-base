#include "ISR.h"


#include <avr/io.h>                 // AVR IO ports
#include <avr/interrupt.h>          // AVR Interrupts
#include <avr/pgmspace.h>           // AVR Program Space Utilities
#include <math.h>                   // Math functions and constants
#include <inttypes.h>               // Integer type conversions for printf, scanf and alike
#include <stdint.h>

#include <avr/io.h>         // AVR IO ports
#include <avr/interrupt.h>  // AVR Interrupts
#include <util/atomic.h>

#include <stdbool.h>


volatile int8_t encoder1_dir = 0;   // +1 = forward, -1 = backward
volatile int8_t encoder2_dir = 0;
volatile uint8_t encoder1_lastState;
volatile uint8_t encoder2_lastState;
volatile uint32_t ink1 =0;
volatile uint32_t ink2 =0;
volatile int32_t total_distance_ticks = 0;  // total straight-line distance (ticks)

void ISR_init(void){
    encoder1_lastState = PINB & ((1 << PB0) | (1 << PB1));
    encoder2_lastState = PINJ & ((1 << PJ2) | (1 << PJ1));
     DDRK  &= ~((1 << PK0)| (1 << PK1) | (1 << PK2));     // Input
    DDRB &= ~((1 << PB0) | (1 << PB1));
    DDRJ &= ~((1 << PJ2) | (1 << PJ1));
    PORTK |= ((1 << PK0) | (1 << PK1) | (1 << PK2));     // Enable pull-up
    PCICR |=  (1 << PCIE2);   // Enable PCINT group 2 (PCINT[23:16])
    PCMSK2 |= (1 << PCINT16)              // Enable PCINT16 (PK0)
        | (1 << PCINT17)              // Enable PCINT17 (PK1)
        | (1 << PCINT18);  
    PCICR |= (1 << PCIE0);      // Enable PCINT group 0
    PCMSK0 |= (1 << PCINT0) | (1 << PCINT1);  // Enable PCINT0, PCINT1
    PCICR |= (1 << PCIE1);      // Enable PCINT group 1
    PCMSK1 |= (1 << PCINT10) | (1 << PCINT11); // Enable PCINT10, PCINT11
}
static inline void updateDistance(void) {
    // Only count if both encoders are moving in the same direction
   if (encoder1_dir == encoder2_dir && encoder1_dir != 0) {
        if (encoder1_dir == +1)
            total_distance_ticks++;    // forward
        else
            total_distance_ticks++;    // backward
    }
}

void left_encoder(void){
    uint8_t currentState = PINB & ((1 << PB0) | (1 << PB1));

    bool pe0_now  = currentState & (1 << PB0);
    bool pe1_now  = currentState & (1 << PB1);
    bool pe0_last = encoder1_lastState  & (1 << PB0);
    bool pe1_last = encoder1_lastState  & (1 << PB1);

    if (
        // PCINT0 goes LOW, PCINT1 currently HIGH
        ((!pe0_now && pe0_last) && pe1_now) ||
        // PCINT0 goes HIGH, PCINT1 currently LOW
        ((pe0_now && !pe0_last) && !pe1_now) ||
        // PCINT1 goes HIGH, PCINT0 currently HIGH
        ((pe1_now && !pe1_last) && pe0_now) ||
        // PCINT1 goes LOW, PCINT0 currently LOW
        ((!pe1_now && pe1_last) && !pe0_now)
    ) {
        ATOMIC_BLOCK(ATOMIC_FORCEON) {
            ink1--;
        }
        encoder1_dir = -1;
        updateDistance(); 
    }

    else if (
        // PCINT0 goes LOW, PCINT1 currently LOW
        ((!pe0_now && pe0_last) && !pe1_now) ||
        // PCINT0 goes HIGH, PCINT1 currently HIGH
        ((pe0_now && !pe0_last) && pe1_now) ||
        // PCINT1 goes LOW, PCINT0 currently HIGH
        ((!pe1_now && pe1_last) && pe0_now) ||
        // PCINT1 goes HIGH, PCINT0 currently LOW
        ((pe1_now && !pe1_last) && !pe0_now)
    ) {
        ATOMIC_BLOCK(ATOMIC_FORCEON) {
            ink1++;
        }
        encoder1_dir = +1;
        updateDistance(); 
    }

    encoder1_lastState = currentState;
}

void right_encoder(void){
    
    uint8_t currentState = PINJ & ((1 << PJ2) | (1 << PJ1));

    bool pj2_now  = currentState & (1 << PJ2);
    bool pj3_now  = currentState & (1 << PJ1);
    bool pj2_last = encoder2_lastState  & (1 << PJ2);
    bool pj3_last = encoder2_lastState  & (1 << PJ1);

    if (
        ((!pj2_now && pj2_last) && pj3_now) ||
        ((pj2_now && !pj2_last) && !pj3_now) ||
        ((pj3_now && !pj3_last) && pj2_now) ||
        ((!pj3_now && pj3_last) && !pj2_now)
    ) {
        ATOMIC_BLOCK(ATOMIC_FORCEON) {
        ink2++;
        }
        encoder2_dir = +1;
    }

    else if (
        ((!pj2_now && pj2_last) && !pj3_now) ||
        ((pj2_now && !pj2_last) && pj3_now) ||
        ((!pj3_now && pj3_last) && pj2_now) ||
        ((pj3_now && !pj3_last) && !pj2_now)
    ) {
        ATOMIC_BLOCK(ATOMIC_FORCEON) {
        ink2--;
        }
        encoder2_dir = -1;
    }

    encoder2_lastState = currentState;

}
