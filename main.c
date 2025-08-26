/*
 * Esclavo1_Proyecto1_Digt2.c  — SRF05 + Servo2 (I2C slave 0x20, ISR TWI)
 * Comandos:
 *   CMD_MEASURE (0x01)    -> prepara medición; luego Maestro lee 1 byte (cm)
 *   CMD_SET_SRV (0x10) + <0..180>  -> fija ángulo del servo2
 * Protocolo de lectura (SLA+R): devuelve 1 byte:
 *   0x00..0xFF (cm), donde 0xFF = error de medición, 0xFE = BUSY (ocupado)
 * Parche anti-atasco I2C: reset de rx_expect y busy en 0xA0 y default.
 */

#define F_CPU 16000000UL
#include <avr/io.h>
#include <util/delay.h>
#include <avr/interrupt.h>
#include <stdint.h>
#include "I2C.h"

// Direccion I2C
#define SLAVE_ADDRESS 0x20

// Comandos
#define CMD_MEASURE 0x01
#define CMD_SET_SRV 0x10

// --- Pines SRF05 ---
#define TRIG_PIN   PD7
#define ECHO_PIN   PD2
#define TRIG_DDR   DDRD
#define TRIG_PORT  PORTD
#define ECHO_DDR   DDRD
#define ECHO_PINR  PIND

// SERVO (D9 / PB1 / OC1A)
static void servo_init(void){
    DDRB |= (1<<PB1);
    TCCR1A = (1<<COM1A1) | (1<<WGM11);
    TCCR1B = (1<<WGM13)  | (1<<WGM12) | (1<<CS11);  // /8
    ICR1   = 39999; // 20 ms
}
static void servo_set_angle(uint8_t angle){
    const uint16_t min_ticks = 1200; // 0.6 ms
    const uint16_t max_ticks = 4800; // 2.4 ms
    if (angle > 180) angle = 180;
    uint16_t ticks = min_ticks + ((uint32_t)(max_ticks - min_ticks) * angle) / 180;
    OCR1A = ticks;
}

static void gpio_init(void){
    // TRIG salida
    TRIG_DDR  |=  (1<<TRIG_PIN);
    TRIG_PORT &= ~(1<<TRIG_PIN);
    // ECHO entrada
    ECHO_DDR  &= ~(1<<ECHO_PIN);
    // Timer2 clk/8
    TCCR2A=0; TCCR2B=(1<<CS21); TCNT2=0;
}

static uint8_t medir_distancia_cm(void){
    // Pulso TRIG
    TRIG_PORT &= ~(1<<TRIG_PIN); _delay_us(2);
    TRIG_PORT |=  (1<<TRIG_PIN); _delay_us(10);
    TRIG_PORT &= ~(1<<TRIG_PIN);

    // Esperar subida (timeout)
    uint32_t guard=0;
    while (!(ECHO_PINR & (1<<ECHO_PIN))) { if (++guard>60000UL) return 0xFF; }

    // Medir alto con Timer2 + OVF
    uint16_t ovf=0; TCNT2=0; TIFR2 |= (1<<TOV2);
    while (ECHO_PINR & (1<<ECHO_PIN)) {
        if (TIFR2 & (1<<TOV2)) { TIFR2 |= (1<<TOV2); if (++ovf>240) return 0xFF; }
    }
    uint16_t ticks = TCNT2 + (ovf*256U);
    uint32_t us = ticks/2U;           // 0.5 us/tick
    uint32_t cm = us / 58U;           // aproximación
    if (cm>255U) cm=255U;
    return (uint8_t)cm;
}

// -------------------- Estado I2C/ISR --------------------
volatile uint8_t tx_byte = 0xFF;     // último valor listo para SLA+R
volatile uint8_t ready   = 0;        // 1 = hay dato válido en tx_byte
volatile uint8_t busy    = 0;        // 1 = medición en curso
volatile uint8_t rx_expect = 0;      // 0: espera CMD, 1: espera payload de CMD_SET_SRV

ISR(TWI_vect){
    uint8_t st = TWSR & 0xF8;

    switch(st){
        // Addressed as slave for write
        case 0x60: // own SLA+W received; ACK returned
        case 0x68: // arb lost; own SLA+W received; ACK returned
        case 0x70: // general call received; ACK returned (no usado)
        case 0x78: // arb lost; general call received
            TWCR = (1<<TWEN)|(1<<TWIE)|(1<<TWINT)|(1<<TWEA);
            break;

        // Data received after own SLA+W
        case 0x80:
        case 0x90:
        {
            uint8_t d = TWDR;
            if (rx_expect == 0){
                if (d == CMD_MEASURE){
                    // marcar ocupando y limpiar ready; el loop hará la medición
                    busy = 1;
                    ready = 0;
                } else if (d == CMD_SET_SRV){
                    rx_expect = 1; // próximo byte será el ángulo
                }
                // otros comandos a futuro...
            } else {
                // payload para CMD_SET_SRV
                uint8_t deg = (d>180)?180:d;
                servo_set_angle(deg);
                rx_expect = 0;
            }
            TWCR = (1<<TWEN)|(1<<TWIE)|(1<<TWINT)|(1<<TWEA);
        } break;

        // Addressed as slave for read
        case 0xA8: // own SLA+R received; ACK returned
        case 0xB0: // arbitration lost; own SLA+R received; ACK returned
        {
            uint8_t out;
            if (busy)       out = 0xFE;     // ocupado midiendo
            else if (ready) out = tx_byte;  // dato listo
            else            out = 0xFF;     // no hay dato (o error previo)
            TWDR = out;
            TWCR = (1<<TWEN)|(1<<TWIE)|(1<<TWINT)|(1<<TWEA);
        } break;

        case 0xB8: // data byte transmitted; ACK received
            // solo 1 byte; nada más que enviar
            TWCR = (1<<TWEN)|(1<<TWIE)|(1<<TWINT)|(1<<TWEA);
            break;

        case 0xC0: // data transmitted; NACK received
        case 0xC8: // last data transmitted; ACK received
            TWCR = (1<<TWEN)|(1<<TWIE)|(1<<TWINT)|(1<<TWEA);
            break;

        // Parche anti-atasco: STOP o repeated START
        case 0xA0:
            rx_expect = 0;
            // no cambiamos busy/ready aquí; solo soltamos cualquier espera de payload
            TWCR = (1<<TWEN)|(1<<TWIE)|(1<<TWINT)|(1<<TWEA);
            break;

        default:
            // Reset defensivo de parser
            rx_expect = 0;
            TWCR = (1<<TWEN)|(1<<TWIE)|(1<<TWINT)|(1<<TWEA);
            break;
    }
}

int main(void){
    gpio_init();
    servo_init();

    // I2C slave init + ISR
    I2C_SlaveInit(SLAVE_ADDRESS);
    TWCR = (1<<TWEN)|(1<<TWEA)|(1<<TWIE)|(1<<TWINT);
    sei();

    while(1){
        // ¿Pidieron medición?
        if (busy){
            uint8_t cm = medir_distancia_cm();

            // Lógica local AUTO: <5 cm -> 90°, si no -> 0°
            if (cm != 0xFF && cm < 5) servo_set_angle(90);
            else                      servo_set_angle(0);

            tx_byte = cm;   // publicar resultado para la siguiente lectura (SLA+R)
            ready   = 1;
            busy    = 0;
        }

        _delay_ms(1);
    }
    return 0;
}

