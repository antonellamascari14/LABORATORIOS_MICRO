#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <util/atomic.h>
#include <util/delay.h>
#include <stdint.h>


// UART
#define BUF_N             32      // tiene que ser potencia de 2 para la mascara circular

// Protocolo BT y corte por perdida de senal
#define CMD_MOVER         0x01
#define CMD_PINZA         0x02
#define CMD_MODO          0x03
#define FAILSAFE_MS       300     // la app manda cada 50 ms, si se pierden 6 seguidas frena todo

// Motores (valores probados en el piso)
#define ZONA_MUERTA       10      // margen en el centro del mando (-100 a 100)
#define PWM_MIN_ARRANQUE  70      // minimo para que arranquen los motores amarillos y no solo zumben

// Servo pinza (en microsegundos)
#define SERVO_ABIERTO_US  1000
#define SERVO_CERRADO_US  1800    // agarra justo el cilindro de 3cm sin hacer fuerza contra el tope
#define SERVO_PASO_US     22      // sube/baja de a 22us cada 20ms para que cierre suave
#define T1_CUENTAS        40000U  // 20 ms a 0.5 us por cuenta


#define K_DV              1527UL
#define VBAT_BAJA_DV      66      // 6.6V (3.3V por celda en 2S)
#define LECTURAS_BAJA     5       // espero 5 seguidas (1 seg) por si cae el voltaje al acelerar

// Ultrasonico HC-SR04
#define TRIG_PIN          PB4     // D12
#define ECHO_PIN          PB0     // D8
#define US_MAX_CM         200
#define US_SIN_ECO        255     // valor por defecto si no rebota nada

// freno automatico: corta avance en modo rapido si hay algo cerca
// en modo lento se desactiva para poder acercarse a agarrar el cilindro
// finalmente lo dejamos en 0 porque nos detectaba la pinza :(
#define FRENO_ULTRASONICO 0 
#define DIST_FRENO_CM     10 
 
// VARIABLES GLOBALES

// Tiempo
static volatile uint32_t ms = 0;

// Buffer recepcion BT
static volatile uint8_t rx_buf[BUF_N];
static volatile uint8_t rx_head = 0;
static volatile uint8_t rx_tail = 0;

// Maquina de estados para leer las tramas
typedef enum { ESP_INICIO, ESP_CMD, ESP_D1, ESP_D2, ESP_CHK } rx_estado_t;
static rx_estado_t st_rx = ESP_INICIO;
static uint8_t cmd_rx, d1_rx, d2_rx;
static uint16_t errores_chk = 0;

// Consignas recibidas de la app
static int16_t v_cmd = 0;
static int16_t w_cmd = 0;
static uint8_t modo_lento = 0;
static uint8_t hubo_trama = 0;

// Failsafe
static uint32_t t_ultima_trama = 0;
static uint8_t en_failsafe = 0;
static uint8_t hubo_failsafe = 0;   // aviso para mandar una vez por telemetria

// Estado general del auto
typedef enum { INICIO, ESPERA_ENLACE, MANUAL, FAILSAFE, BATERIA_BAJA } robot_estado_t;
static robot_estado_t est_robot = INICIO;
static uint8_t reset_por_bor = 0;
static uint8_t obstaculo = 0;
static uint8_t cont_led = 0;

// Pinza
typedef enum { PINZA_ABIERTA, PINZA_CERRANDO, PINZA_CERRADA, PINZA_ABRIENDO } pinza_estado_t;
static pinza_estado_t est_pinza = PINZA_ABIERTA;
static uint16_t servo_actual_us = SERVO_ABIERTO_US;
static uint16_t servo_obj_us    = SERVO_ABIERTO_US;

// Bateria
static uint8_t vbat_dv = 80;
static uint8_t cont_baja = 0;
static uint8_t bat_baja = 0;

// Ultrasonico
static uint8_t distancia_cm = US_SIN_ECO;
static volatile uint16_t t_subida = 0;
static volatile uint16_t ancho_eco = 0;     // duracion del eco (cada cuenta = 0.5 us)
static volatile uint8_t  eco_listo = 0;


// BASE DE TIEMPO (TIMER 2)

// Interrumpe cada 1 ms: 16MHz / (64 * (1 + 249)) = 1000 Hz
ISR(TIMER2_COMPA_vect)
{
    ms++;
}

void reloj_init(void)
{
    TCCR2A = (1 << WGM21);      // modo CTC
    TCCR2B = (1 << CS22);       // prescaler 64
    OCR2A  = 249;
    TIMSK2 = (1 << OCIE2A);     // habilito interrupcion por comparacion A
}

uint32_t millis(void)
{
    uint32_t m;
    // apago interrupciones un instante para leer los 4 bytes de ms sin que se pisen
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        m = ms;
    }
    return m;
}

// UART (HC-05) Y BUFFER CIRCULAR

// Gurada el byte que llega y sale rapido, despues lo lee el parser en el main
ISR(USART_RX_vect)
{
    uint8_t c = UDR0;
    uint8_t next = (rx_head + 1) & (BUF_N - 1);

    if (next != rx_tail) {      // si se llena el buffer se descarta
        rx_buf[rx_head] = c;
        rx_head = next;
    }
}

void bluetooth_init(void)
{
    UBRR0  = 103;                                           // 9600 baudios a 16MHz
    UCSR0B = (1 << RXEN0) | (1 << TXEN0) | (1 << RXCIE0);   // prendo RX, TX e interrupcion RX
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);                 // 8N1
}

uint8_t bt_hay_dato(void)
{
    return rx_head != rx_tail;
}

uint8_t bt_leer(void)
{
    uint8_t c = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1) & (BUF_N - 1);
    return c;
}

void bt_enviar(uint8_t dato)
{
    // espero que se vacie el registro de salida (son solo 6 bytes cada 200ms, no molesta)
    while (!(UCSR0A & (1 << UDRE0)));
    UDR0 = dato;
}

// MOTORES Y MEZCLA DIFERENCIAL (TIMER 0)

// Fast PWM 8 bits con prescaler 64 -> ~976 Hz
// Puente H: IN1=1 IN2=0 adelante | IN1=0 IN2=1 atras | 0 0 suelto
void motores_init(void)
{
    // pines de PWM (PD6, PD5) y direccion (PD2, PD3, PD4, PD7) como salida
    DDRD |= (1 << PD6) | (1 << PD5) | (1 << PD2) | (1 << PD3) | (1 << PD4) | (1 << PD7);

    TCCR0A = (1 << COM0A1) | (1 << COM0B1) | (1 << WGM01) | (1 << WGM00);   // PWM no invertido
    TCCR0B = (1 << CS01) | (1 << CS00);     // prescaler 64

    OCR0A = 0;
    OCR0B = 0;
}

void set_motor_izq(int16_t pwm)
{
    if (pwm > 0) {
        PORTD |= (1 << PD2);
        PORTD &= ~(1 << PD3);
    } else if (pwm < 0) {
        PORTD &= ~(1 << PD2);
        PORTD |= (1 << PD3);
        pwm = -pwm;
    } else {
        PORTD &= ~((1 << PD2) | (1 << PD3));    // apagado
    }
    if (pwm > 255) pwm = 255;
    OCR0A = (uint8_t)pwm;
}

void set_motor_der(int16_t pwm)
{
    if (pwm > 0) {
        PORTD |= (1 << PD4);
        PORTD &= ~(1 << PD7);
    } else if (pwm < 0) {
        PORTD &= ~(1 << PD4);
        PORTD |= (1 << PD7);
        pwm = -pwm;
    } else {
        PORTD &= ~((1 << PD4) | (1 << PD7));
    }
    if (pwm > 255) pwm = 255;
    OCR0B = (uint8_t)pwm;
}

// si hay qeu moverse con muy poco PWM lo subo al minimo para que arranque
int32_t compensar_arranque(int32_t pwm)
{
    if (pwm > 0 && pwm < PWM_MIN_ARRANQUE)  return PWM_MIN_ARRANQUE;
    if (pwm < 0 && pwm > -PWM_MIN_ARRANQUE) return -PWM_MIN_ARRANQUE;
    return pwm;
}

void manejar(int16_t v, int16_t w, uint8_t lento)
{
    int32_t v_esc, w_esc, izq, der;

    if (v > -ZONA_MUERTA && v < ZONA_MUERTA) v = 0;
    if (w > -ZONA_MUERTA && w < ZONA_MUERTA) w = 0;

    // paso de -100..100 a -255..255 (uso 32 bits para no pasarme de rango en la cuenta)
    v_esc = ((int32_t)v * 255) / 100;
    w_esc = ((int32_t)w * 255) / 100;

    if (lento) {        // en modo lento bajmos potencia a la mitad para maniobrar fino
        v_esc = v_esc / 2;
        w_esc = w_esc / 2;
    }

    // mezcla para girar
    izq = v_esc + w_esc;
    der = v_esc - w_esc;

    // recorto por si la suma se pasa de 255
    if (izq > 255) izq = 255;
    if (izq < -255) izq = -255;
    if (der > 255) der = 255;
    if (der < -255) der = -255;

    izq = compensar_arranque(izq);
    der = compensar_arranque(der);

    set_motor_izq((int16_t)izq);
    set_motor_der((int16_t)der);
}

void motores_parar(void)
{
    set_motor_izq(0);
    set_motor_der(0);
}

// SERVO Y PINZA (TIMER 1)

// Fast PWM modo 14: 16MHz / (8 * 40000) = 50Hz -> 0.5 us por tick
void servo_set_us(uint16_t us)
{
    OCR1A = (2 * us) - 1;
}

void agarre_init(void)
{
    DDRB |= (1 << PB1);                                     // OC1A (D9) salida
    TCCR1A = (1 << COM1A1) | (1 << WGM11);                  // no invertido, modo 14
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);     // modo 14, TOP = ICR1, prescaler 8
    ICR1 = 39999;                                           // periodo de 20 ms
    servo_set_us(SERVO_ABIERTO_US);                         // arranca abierta
}

void pinza_pedir(uint8_t cerrar)
{
    if (cerrar) {
        if (est_pinza == PINZA_ABIERTA || est_pinza == PINZA_ABRIENDO) {
            est_pinza = PINZA_CERRANDO;
            servo_obj_us = SERVO_CERRADO_US;
        }
    } else {
        if (est_pinza == PINZA_CERRADA || est_pinza == PINZA_CERRANDO) {
            est_pinza = PINZA_ABRIENDO;
            servo_obj_us = SERVO_ABIERTO_US;
        }
    }
}

// va moviendo el servo de a poco cada 20 ms para no golpear
void agarre_tarea(void)
{
    if (servo_actual_us + SERVO_PASO_US <= servo_obj_us) {
        servo_actual_us += SERVO_PASO_US;
    } else if (servo_actual_us >= servo_obj_us + SERVO_PASO_US) {
        servo_actual_us -= SERVO_PASO_US;
    } else {
        servo_actual_us = servo_obj_us;     // ya llego
        if (est_pinza == PINZA_CERRANDO) est_pinza = PINZA_CERRADA;
        if (est_pinza == PINZA_ABRIENDO) est_pinza = PINZA_ABIERTA;
    }
    servo_set_us(servo_actual_us);
}

uint8_t pinza_cerrada(void)
{
    return (est_pinza == PINZA_CERRADA);
}

// SENSORES (BATERIA Y ULTRASONICO)

// Mide el pulso de ECHO usando el contador del Timer1.
// Como el Timer1 reinicia cada 40000 cuentas (20 ms), si dio la vuelta en el medio lo corrijo.
ISR(PCINT0_vect)
{
    uint16_t t = TCNT1;

    if (PINB & (1 << ECHO_PIN)) {
        t_subida = t;
    } else {
        if (t >= t_subida) {
            ancho_eco = t - t_subida;
        } else {
            ancho_eco = (T1_CUENTAS - t_subida) + t;
        }
        eco_listo = 1;
    }
}

void sensores_init(void)
{
    // ADC en A0, referencia 5V, prescaler 128 (125 kHz)
    ADMUX  = (1 << REFS0);
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);

    // pines ultrasonico
    DDRB |= (1 << TRIG_PIN);        // TRIG salida
    PORTB &= ~(1 << TRIG_PIN);
    DDRB &= ~(1 << ECHO_PIN);       // ECHO entrada
    PCMSK0 |= (1 << PCINT0);        // habilito interrupcion en PB0
    PCICR  |= (1 << PCIE0);
}

void bateria_tarea(void)
{
    uint16_t adc_val;

    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC));   // demora 0.1 ms, cada 200 ms no afecta
    adc_val = ADC;

    // cast a 32 bits porque la multiplicacion se pasa de 65535
    vbat_dv = (uint8_t)(((uint32_t)adc_val * K_DV) / 10000);

    // pido varias lecturas bajas seguidas para no saltar por un pico de consumo al arrancar
    if (vbat_dv < VBAT_BAJA_DV) {
        if (cont_baja < LECTURAS_BAJA) cont_baja++;
    } else {
        cont_baja = 0;
    }
    if (cont_baja >= LECTURAS_BAJA) bat_baja = 1;
}

// Se llama cada 60 ms: lee lo que midio antes y tira un pulso nuevo
void ultrasonico_tarea(void)
{
    uint16_t ancho;
    uint8_t listo;
    uint16_t cm;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        ancho = ancho_eco;
        listo = eco_listo;
        eco_listo = 0;
    }

    if (listo) {
        // cm = us / 58 -> como cada cuenta son 0.5 us, divido por 116
        cm = ancho / 116;
        if (cm > US_MAX_CM) {
            distancia_cm = US_SIN_ECO;
        } else {
            distancia_cm = (uint8_t)cm;
        }
    } else {
        distancia_cm = US_SIN_ECO;      // no volvio eco
    }

    // pulso de 10 us en TRIG
    PORTB |= (1 << TRIG_PIN);
    _delay_us(10);
    PORTB &= ~(1 << TRIG_PIN);
}

// PROTOCOLO Y FAILSAFE
// Tramaa entrante (5 bytes): 0xAA | CMD | D1 | D2 | CHK (XOR)
//  0x01 MOVER -> D1 = v+100, D2 = w+100
//  0x02 PINZA -> D1 = 0 abrir / 1 cerrar
//  0x03 MODO  -> D1 = 0 lento / 1 rapido
void ejecutar_comando(uint8_t cmd, uint8_t d1, uint8_t d2)
{
    switch (cmd) {
        case CMD_MOVER:
            if (d1 > 200 || d2 > 200) return;       // dato invalido, lo descarto
            v_cmd = (int16_t)d1 - 100;
            w_cmd = (int16_t)d2 - 100;
            break;

        case CMD_PINZA:
            pinza_pedir(d1);
            break;

        case CMD_MODO:
            modo_lento = (d1 == 0) ? 1 : 0;
            break;

        default:
            return;     // comando raro: no reinicio el failsafe
    }

    hubo_trama = 1;
    t_ultima_trama = millis();      // actualizo tiempo de ultima trama valida
}

void parser_tarea(void)
{
    uint8_t c;

    while (bt_hay_dato()) {
        c = bt_leer();

        switch (st_rx) {
            case ESP_INICIO:
                if (c == 0xAA) st_rx = ESP_CMD;
                break;

            case ESP_CMD:
                cmd_rx = c;
                st_rx = ESP_D1;
                break;

            case ESP_D1:
                d1_rx = c;
                st_rx = ESP_D2;
                break;

            case ESP_D2:
                d2_rx = c;
                st_rx = ESP_CHK;
                break;

            case ESP_CHK:
                if (c == (cmd_rx ^ d1_rx ^ d2_rx)) {
                    ejecutar_comando(cmd_rx, d1_rx, d2_rx);
                } else {
                    errores_chk++;      // fallo checksum, tiro la trama
                }
                st_rx = ESP_INICIO;
                break;
        }
    }
}

void failsafe_tarea(void)
{
    if (millis() - t_ultima_trama > FAILSAFE_MS) {
        if (!en_failsafe) {
            hubo_failsafe = 1;
            // pongo velocidades en 0 para que al volver la conexion no salga disparado
            v_cmd = 0;
            w_cmd = 0;
        }
        en_failsafe = 1;
    } else {
        en_failsafe = 0;
    }
}

// MAQUINA DE ESTADOS, LED Y TELEMETRIA (usamos solo la led del arduino)

int16_t freno_obstaculo(int16_t v, uint8_t lento)
{
    obstaculo = 0;
#if FRENO_ULTRASONICO
    if (!lento && v > 0 && distancia_cm < DIST_FRENO_CM) {
        obstaculo = 1;
        return 0;
    }
#endif
    return v;
}

void robot_fsm(void)
{
    int16_t v;

    switch (est_robot) {
        case INICIO:
            motores_parar();
            est_robot = ESPERA_ENLACE;
            break;

        case ESPERA_ENLACE:
            motores_parar();
            if (hubo_trama) est_robot = MANUAL;     // arranca apenas llega la primera orden
            break;

        case MANUAL:
            if (en_failsafe) {
                est_robot = FAILSAFE;
            } else if (bat_baja) {
                est_robot = BATERIA_BAJA;
            } else {
                v = freno_obstaculo(v_cmd, modo_lento);
                manejar(v, w_cmd, modo_lento);
            }
            break;

        case FAILSAFE:
            motores_parar();        // freno ruedas pero dejo la pinza como estaba para no soltar la pieza
            obstaculo = 0;
            if (!en_failsafe) est_robot = MANUAL;
            break;

        case BATERIA_BAJA:
            obstaculo = 0;
            if (en_failsafe) {
                est_robot = FAILSAFE;
            } else {
                manejar(v_cmd, w_cmd, 1);   // obligo le modo lento
            }
            break;
    }
}

// cada tick son 10 ms -> cuenta hasta 100 para hacer ciclos de 1 segundo
void led_tarea(void)
{
    uint8_t prender = 0;

    cont_led++;
    if (cont_led >= 100) cont_led = 0;

    switch (est_robot) {
        case INICIO:        prender = 1; break;
        case ESPERA_ENLACE: prender = (cont_led < 50); break;                 // parpadeo lento (0.5s)
        case MANUAL:        prender = 0; break;
        case FAILSAFE:      prender = ((cont_led / 10) % 2 == 0); break;      // parpadeo rapido (100ms)
        case BATERIA_BAJA:  prender = (cont_led < 10) || (cont_led >= 20 && cont_led < 30); break; // doble destello
    }

    if (prender) PORTB |= (1 << PB5);
    else         PORTB &= ~(1 << PB5);
}

// Mando telemetria a la app cada 200 ms (6 bytes):
// 0xBB | VBAT | EST | FLAGS | DIST | CHK
void telemetria_tarea(void)
{
    uint8_t flags;
    uint8_t trama[6];
    uint8_t i;

    flags = (pinza_cerrada() << 0)
          | ((est_robot == BATERIA_BAJA) << 1)
          | (hubo_failsafe << 2)
          | (reset_por_bor << 3)
          | (obstaculo << 4);

    trama[0] = 0xBB;
    trama[1] = vbat_dv;
    trama[2] = (uint8_t)est_robot;
    trama[3] = flags;
    trama[4] = distancia_cm;
    trama[5] = trama[1] ^ trama[2] ^ trama[3] ^ trama[4];

    for (i = 0; i < 6; i++) {
        bt_enviar(trama[i]);
    }

    hubo_failsafe = 0;
}


// MAIN Y SCHEDULER

int main(void)
{
    uint32_t ahora;
    uint32_t t10 = 0, t20 = 0, t60 = 0, t200 = 0;

    // me fijo por que se reinicio el micro la ultima vez
    uint8_t reset_causa = MCUSR;
    MCUSR = 0;
    wdt_disable();      // apago watchdog por si venimos de un reset suyo

    // verifico si fue caida de tension (brown-out) y no encendido normal
    if ((reset_causa & (1 << BORF)) && !(reset_causa & (1 << PORF))) {
        reset_por_bor = 1;
    }

    DDRB |= (1 << PB5);     // LED D13
    PORTB |= (1 << PB5);    // arranca prendido

    // inicializo perifericos
    motores_init();
    agarre_init();          // va antes que sensores_init porque el ultrasonico usa el Timer1
    bluetooth_init();
    reloj_init();
    sensores_init();

    wdt_enable(WDTO_250MS);
    sei();

    for (;;) {
        ahora = millis();

        if (ahora - t10 >= 10) {
            t10 += 10;          // sumo 10 en vez de igualar a ahora para no arrastrar atrasos
            parser_tarea();
            failsafe_tarea();
            robot_fsm();
            led_tarea();
        }

        if (ahora - t20 >= 20) {
            t20 += 20;
            agarre_tarea();     // rampa pinza
        }

        if (ahora - t60 >= 60) {
            t60 += 60;
            ultrasonico_tarea();
        }

        if (ahora - t200 >= 200) {
            t200 += 200;
            bateria_tarea();
            telemetria_tarea();
        }

        wdt_reset();
    }
}
