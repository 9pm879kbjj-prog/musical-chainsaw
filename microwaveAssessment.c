#include <stdbool.h>
#include <stdint.h>
#include <avr/io.h>
#include <avr/interrupt.h>

#define F_CPU 8000000UL
#define BUTTON_B2   PB2
#define BUTTON_B1   PB1
#define BUTTON_B0   PB0
#define LED0_PA   PA2
#define LED1_PA   PA3
#define LED2_PA   PA4
#define LED3_PA   PA5
#define LED_L5      PD5
#define LED_L6      PD6
#define LED_L7      PD7
#define DIGIT_SEL   PD2

const uint8_t seven_seg_digits[10] = {
	0b00111111, 0b00000110, 0b01011011, 0b01001111,
	0b01100110, 0b01101101, 0b01111101, 0b00000111,
	0b01111111, 0b01101111
};
const uint8_t seven_seg_letters[4] = {
	0b01100111,
	0b01110011,
	0b01111100,
	0b01011110
};

uint8_t count = 0;
bool    cc_state = false;
uint8_t current_left  = 0;
uint8_t current_right = 0;

volatile uint16_t overflow_counter = 0;
volatile bool     second_tick      = false;
volatile bool     sample_tick      = false;

typedef enum {
	MODE_QUICK,
	MODE_POPCORN,
	MODE_BEVERAGE,
	MODE_DEFROST
} Mode;

typedef enum {
	POWER_10,
	POWER_50,
	POWER_100
} PowerLevel;

Mode mode;
Mode last_mode;
uint8_t     time_remaining;
PowerLevel  power_level;
bool        is_running;
bool        is_paused;

static inline void update_right_digit(void) {
	if (time_remaining <= 9) {
		current_right = seven_seg_digits[time_remaining];
	}
}

typedef struct {
	uint8_t stable_cnt;
	uint8_t state;
	uint8_t press_event;
	uint8_t release_event;
} Debounce;

volatile Debounce db_b0 = {0,0,0,0};
volatile Debounce db_b1 = {0,0,0,0};
volatile Debounce db_b2 = {0,0,0,0};

#define DEBOUNCE_TICKS 10

static inline uint8_t raw_read_b0(void){ return (PINB & (1<<BUTTON_B0)) ? 1 : 0; }
static inline uint8_t raw_read_b1(void){ return (PINB & (1<<BUTTON_B1)) ? 1 : 0; }
static inline uint8_t raw_read_b2(void){ return (PINB & (1<<BUTTON_B2)) ? 1 : 0; }
static inline uint8_t to_pressed(uint8_t raw_level){ return raw_level ? 0 : 1; }

static inline void debounce_one(volatile Debounce* db, uint8_t raw_level) {
	uint8_t pressed = to_pressed(raw_level);
	if (pressed != db->state) {
		if (db->stable_cnt < 255) db->stable_cnt++;
		if (db->stable_cnt >= DEBOUNCE_TICKS) {
			db->state = pressed;
			db->stable_cnt = 0;
			if (pressed) db->press_event = 1;
			else         db->release_event = 1;
		}
		} else {
		db->stable_cnt = 0;
	}
}

static inline uint8_t take_press_event (volatile Debounce* db){ uint8_t e=db->press_event;  db->press_event=0;  return e; }
static inline uint8_t take_release_event(volatile Debounce* db){ uint8_t e=db->release_event;db->release_event=0;return e; }

void initialise_hardware(void) {
	DDRC  |= 0xFF;
	PORTC  = 0x00;
	DDRA  &= ~((1 << PA0) | (1 << PA1));
	PORTA |=  (1 << PA0) | (1 << PA1);
	DDRA  |= (1 << PA2) | (1 << PA3) | (1 << PA4) | (1 << PA5);
	PORTA &= ~((1 << PA2) | (1 << PA3) | (1 << PA4) | (1 << PA5));
	DDRB  &= ~((1 << BUTTON_B0) | (1 << BUTTON_B1) | (1 << BUTTON_B2));
	PORTB |=  (1 << BUTTON_B0) | (1 << BUTTON_B1) | (1 << BUTTON_B2);
	DDRD  |= (1 << LED_L5) | (1 << LED_L6) | (1 << LED_L7);
	DDRD  |= (1 << DIGIT_SEL);
	PORTD &= ~(1 << DIGIT_SEL);
	TCCR0A = 0x00;
	TCCR0B = (1 << CS01) | (1 << CS00);
	TCNT0  = 0;
	TIMSK0 = (1 << TOIE0);
	sei();
}

ISR(TIMER0_OVF_vect) {
	cc_state = !cc_state;
	if (cc_state) {
		PORTD |=  (1 << DIGIT_SEL);
		PORTC  =  current_left;
		} else {
		PORTD &= ~(1 << DIGIT_SEL);
		PORTC  =  current_right;
	}
	overflow_counter++;
	if (overflow_counter >= 488) {
		overflow_counter = 0;
		second_tick = true;
	}
	sample_tick = true;
}

void check_mode_change(void) {
	uint8_t s0 = (PINA & (1 << PA0)) ? 1 : 0;
	uint8_t s1 = (PINA & (1 << PA1)) ? 1 : 0;

	Mode new_mode;
	if (!s1 && !s0)      new_mode = MODE_QUICK;
	else if (!s1 && s0)  new_mode = MODE_POPCORN;
	else if (s1 && !s0)  new_mode = MODE_BEVERAGE;
	else                 new_mode = MODE_DEFROST;

	if (new_mode != last_mode) {
		last_mode = new_mode;
		mode      = new_mode;
		PORTA &= ~((1 << PA2) | (1 << PA3) | (1 << PA4) | (1 << PA5));
		switch (mode) {
			case MODE_QUICK:
			PORTA |=  (1 << PA2);
			PORTA &= ~((1 << PA3) | (1 << PA4) | (1 << PA5));
			current_left   = seven_seg_letters[0];
			time_remaining = 5;
			current_right  = seven_seg_digits[5];
			break;
			case MODE_POPCORN:
			PORTA |=  (1 << PA3);
			PORTA &= ~((1 << PA2) | (1 << PA4) | (1 << PA5));
			current_left   = seven_seg_letters[1];
			time_remaining = 7;
			current_right  = seven_seg_digits[7];
			break;
			case MODE_BEVERAGE:
			PORTA |=  (1 << PA4);
			PORTA &= ~((1 << PA2) | (1 << PA3) | (1 << PA5));
			current_left   = seven_seg_letters[2];
			time_remaining = 3;
			current_right  = seven_seg_digits[3];
			break;
			case MODE_DEFROST:
			PORTA |=  (1 << PA5);
			PORTA &= ~((1 << PA2) | (1 << PA3) | (1 << PA4));
			current_left   = seven_seg_letters[3];
			time_remaining = 9;
			current_right  = seven_seg_digits[9];
			break;
		}
	}
}

static inline uint8_t initial_time_for_mode(Mode m) {
	switch (m) {
		case MODE_QUICK:    return 5;
		case MODE_POPCORN:  return 7;
		case MODE_BEVERAGE: return 3;
		case MODE_DEFROST:  return 9;
		default:            return 5;
	}
}

static inline void reset_to_mode_initial(void) {
	time_remaining = initial_time_for_mode(mode);
	update_right_digit();
	is_running = false;
	is_paused  = false;
}

static inline void clear_leds(void) {
	PORTD &= ~((1 << LED_L5) | (1 << LED_L6) | (1 << LED_L7));
}
static inline void update_leds(void) {
	clear_leds();
	switch (count % 3) {
		case 1: PORTD |= (1 << LED_L5); break;
		case 2: PORTD |= (1 << LED_L6); break;
		case 0: PORTD |= (1 << LED_L7); break;
	}
}

void button_power(void) {
	if (take_press_event(&db_b2)) {
		count++;
		if (count > 9) count = 1;
		update_leds();
	}
}

void button_start(void) {
	if (take_release_event(&db_b0)) {
		if (is_running) {
			if (time_remaining < 9) {
				time_remaining++;
				update_right_digit();
			}
			} else if (is_paused) {
			is_paused  = false;
			is_running = true;
			} else {
			if (time_remaining == 0) {
				time_remaining = 1;
				update_right_digit();
			}
			is_running       = true;
			is_paused        = false;
			overflow_counter = 0;
			second_tick      = false;
		}
	}
}

void button_pause(void) {
	if (take_press_event(&db_b1)) {
		if (is_running && !is_paused) {
			is_paused = true;
		}
		else if ((is_running && is_paused) || (!is_running && time_remaining == 0)) {
			reset_to_mode_initial();
		}
	}
}

void countdown_update(void) {
	if (second_tick && is_running && !is_paused) {
		second_tick = false;
		if (time_remaining > 0) {
			time_remaining--;
			update_right_digit();
		}
		if (time_remaining == 0) {
			is_running  = false;
			is_paused   = false;
			update_right_digit();
		}
	}
}

void run_microwave(void) {
	if (sample_tick) {
		sample_tick = false;
		debounce_one(&db_b0, raw_read_b0());
		debounce_one(&db_b1, raw_read_b1());
		debounce_one(&db_b2, raw_read_b2());
	}
	if (!is_running) {
		check_mode_change();
	}
	button_power();
	button_start();
	button_pause();
	countdown_update();
}

int main(void) {
	initialise_hardware();
	mode           = MODE_QUICK;
	last_mode      = MODE_DEFROST;
	time_remaining = 5;
	power_level    = POWER_10;
	is_running     = false;
	is_paused      = false;
	update_leds();
	current_left   = seven_seg_letters[0];
	current_right  = seven_seg_digits[5];
	while (true) {
		run_microwave();
	}
}
