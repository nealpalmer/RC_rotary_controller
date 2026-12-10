#include <pic.h>
#include <xc.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

// ***********************************
// Hardware pin resources used:
// RB7:
// 	"PPM_IBUSIN_PGD_RX"
// 	CCP# input
// 	Uart RX (ibus 115.2k or sbus)
// RB6:
// 	"IBUSOUT_PGC_TX"
// 	Uart TX (ibus 115.2k or sbus)
// RB1:
// 	"VREF"
// 	OPA2OUT, DAC#
// RC7:
// 	"SCL_3.3V"
// 	I2C SCL pin
// 	NO pullup
// RC6:
// 	"SDA_3.3V"
// 	I2C SDA pin
// 	NO pullup
// RC5:
// 	"M0_2"
// 	PWM3 (10-bit pwm 3,4,9)
// 	GND or VCC output (depending on direction of the motor)
// RC4:
// 	"M0_1"
// 	PWM3 (10-bit pwm 3,4,9)
// 	GND or VCC output (depending on direction of the motor)
// RA0:
// 	"PWM3" for weapon motor
// 	PWM5 (16-bit pwm 5,6,11)
// RA1:
// 	"PWM4" for weapon motor
// 	PWM6 (16-bit pwm 5,6,11)
// RA2:
// 	"LED_GREEN"
// 	software register control
// RA5:
// 	"LED_BLUE"
// 	software register control
// RC1:
// 	"M1_1"
// 	PWM4 (10-bit pwm 3,4,9)
// 	GND or VCC output (depending on direction of the motor)
// RC2:
// 	"M1_2"
// 	PWM4 (10-bit pwm 3,4,9)
// 	GND or VCC output (depending on direction of the motor)
// RC3:
// 	"EN_1.22V"
// 	AN15 ADC voltage sampling to send over Ibus
// 		
// ***********************************

#define EMBED_UART_INTERRUPT
#include "uart_fifos.c"

//#define USE_WDT
#define WATCHDOG_1mS 0
#define WATCHDOG_2S 11
#define WATCHDOG_4S 12
#define WATCHDOG_8S 13
#define WATCHDOG_16S 14
#define WATCHDOG_32S 15
#define WATCHDOG_64S 16
#define WATCHDOG_128S 17
#define WATCHDOG_256S 18

#pragma config FCMEN = 0
#pragma config IESO = 0
#pragma config CLKOUTEN = 1 // disable the clock output
#pragma config BOREN = 3 // always enabled
#pragma config CP = 1 // no code protection
#pragma config MCLRE = 1 // keep MCLRN function
#pragma config PWRTE = 0 // enabled
#ifdef USE_WDT
	#pragma config WDTE = 3 // always enabled watch dog timer
#else
	#pragma config WDTE = 1 // software enabled watch dog timer
#endif
#pragma config FOSC = 4 // internal HF oscillator

#pragma config LVP = 1 // low voltage programming enabled
//#pragma config DEBUG = 1 // disabled
#pragma config LPBOR = 0 // use low power
#pragma config BORV = 0 // high trip point (2.7V)
#pragma config STVREN = 0 // no reset on stack overflow
#pragma config PLLEN = 0 // pll disabled
#pragma config ZCD = 1 // disabled
#pragma config PPS1WAY = 0 // software controlled
#pragma config WRT = 3 // flash write protection disabled

#define PIN_GLED LATA2 // output only
#define PIN_BLED LATA5 // output only

#define PIN_OUT0 LATB0 // output only
#define PIN_OUT1 LATB1 // output only
#define PIN_OUT2 LATA0 // output only
#define PIN_OUT3 LATA1 // output only

#define  PWR_DEFAULT 0 // default pin power is OFF

#define PPS_PORTA (0<<3)
#define PPS_PORTB (1<<3)
#define PPS_PORTC (2<<3)
#define PPS_PORTD (3<<3)

#define MHZ 16

#define PATTERN_BLACK 0x00 // 'b00rrggbb
#define PATTERN_WHITE 0x3f // 'b00rrggbb
#define PATTERN_ROTARY 0x40 // match the rotary encoder
#define PATTERN_FAST_ROTARY 0x41 // match the rotary encoder
#define PATTERN_SINGLE 0x80 // plus another 59 valid values after this one

//IRCF = 1111
//SCS = 10; // intosc

bool is_charger(void);
//uint8_t hex_to_int(char a,char b);
void handle_uart(void);
void reboot_now(void);
void kick_watchdog(void);
void send_neopixel_byte(uint8_t val);
void read_eeprom(void);
void update_eeprom(void);

struct st_eeprom_data {
	uint8_t st_size; // number of bytes in this structure

	 // receiver channels are [0..7] based
	uint8_t ch_rot1; // receiver channel for 1st rotary axis
	uint8_t ch_rot2; // receiver channel for 2nd rotary axis
	uint8_t ch_leftright; // receiver channel for joystick
	uint8_t ch_fwdrev; // receiver channel for joystick
	uint8_t ch_weapon1; // receiver channel
	uint8_t ch_weapon2; // receiver channel

	uint8_t inv_leftdrive; // invert the output for the left motor
	uint8_t inv_rightdrive; // invert the output for the right motor

	uint8_t st_magic; // always has a value of 0x35
} ee;

// *******************************************
// A/B decoder Interrupt routine
// *******************************************

#define NUM_POS (600*4)
#define JOY_MIN 236.0
#define JOY_RANGE 552.0
#define JOY_MAX (JOY_MIN+JOY_RANGE)

volatile int16_t position=0;
char prev_ab=0;
char changed=0;
int8_t last_direction=0;

// table[prev_ab][new_ab]
int8_t table[4][4] = {
	{0,-1,1,2}, // prev_ab==0
	{1,0,2,-1}, // prev_ab==1
	{-1,2,0,1}, // prev_ab==2
	{2,1,-1,0} // prev_ab==3
};


/*
__interrupt() void ISR(void)
{
 char new_ab;
 int8_t tbl;

 if (IOCAF) {
 	IOCAF = 0; // clear interrupt source

 		// read A/B input pins (pins RA2 and RA3)
 	new_ab = (PORTA>>2)&3;
 	tbl = table[prev_ab][new_ab];
 	if (2 == tbl) {
		position += last_direction+last_direction;
 	} else {
 		position += tbl;
 		if (tbl!=0)
			last_direction=tbl;
 	}
 	prev_ab = new_ab;
 		// make sure position is in the range of {0,NUM_POS-1}
 	if (position<0)
	 	position+=NUM_POS;
 	if (position>=NUM_POS)
	 	position-=NUM_POS;
 	changed = 1;
 }

 	// embed the uart interrupt code here
 UART_INTERRUPT
}
*/

/*
uint8_t hex_to_int(char a,char b)
{
 uint8_t retval;
 if ((a>='0') && (a<='9')) {
	retval = (a-'0')*16;
 } else if ((a>='A') && (a<='F')) {
	retval = (a-'A'+10)*16;
 } else if ((a>='a') && (a<='f')) {
	retval = (a-'a'+10)*16;
 } else 
	retval = 0;

 if ((b>='0') && (b<='9')) {
	retval |= (b-'0');
 } else if ((b>='A') && (b<='F')) {
	retval |= (b-'A'+10);
 } else if ((b>='a') && (b<='f')) {
	retval |= (b-'a'+10);
 } 
 return(retval);
}
*/


// ************************************************
// Code for rotary controller.
// ************************************************

#define OSC16MHZ
#define CH_ROT1 0
#define CH_ROT2 1
#define CH_FWDREV 2
#define CH_LEFTRIGHT 3
#define CH_EN_ROT 4
#define CH_WEAPON1 5
#define CH_WEAPON2 6
//#define CH_WEAPON3 7

#define I2C_DEV_GYRO 0xD0 // or could be 0xD2 depending on ADD0 pin.
#define I2C_DEV_MAG 0x18
#define I2C_DEV_EE 0xA0

void set_drive_pwm(int16_t left_motor, int16_t right_motor);
void set_weapon_pwms(int16_t pwr3,int16_t pwr4);

void set_drive_coast(void)
{
	// coast mode for both drive motors
 LATC1 = 0;
 LATC2 = 0;
 LATC4 = 0;
 LATC5 = 0;
 RC1PPS = 0x00; // software
 RC2PPS = 0x00; // software
 RC4PPS = 0x00; // software
 RC5PPS = 0x00; // software
}

void set_drive_pwm(int16_t left_motor, int16_t right_motor)
{
	// optionally invert the directions of the motors
 if (ee.inv_leftdrive!=0) left_motor = -left_motor;
 if (ee.inv_rightdrive!=0) right_motor = -right_motor;

	// *********************
	// DRV8231A H-Bridge driver chip:
	// IN1 and IN2 input control pins:
	// - IN1=0, IN2=0 => OUT1=Z, OUT2=Z (this is coasting, and low power sleep mode)
	// - IN1=1, IN2=0 => OUT1=H, OUT2=L
	// - IN1=0, IN2=1 => OUT1=L, OUT2=H
	// - IN1=1, IN2=1 => OUT1=L, OUT2=L (this is braking mode)
	//
	// The OUT1/OUT2 should alternate between L/H and L/L (braking mode)
	// *********************
#if 1
		// Make steering a priority.  Make sure the differential between the left and right is kept.
	if (left_motor - right_motor > 255) {
			left_motor = 255;
			right_motor = 0;
	}
	if (right_motor - left_motor > 255) {
			right_motor = 255;
			left_motor = 0;
	}
	if (left_motor > 255) {
				// make both of them lower
			right_motor -= (left_motor-255);
			left_motor = 255;
	}
	if (right_motor > 255) {
				// make both of them lower
			left_motor -= (right_motor-255);
			right_motor = 255;
	}
	if (left_motor < -255) {
				// make both of them higher
			right_motor -= (left_motor+255);
			left_motor = -255;
	}
	if (right_motor < -255) {
				// make both of them higher
			left_motor -= (right_motor+255);
			right_motor = -255;
	}
#endif
 if (left_motor > 255) left_motor=255;
 if (right_motor > 255) right_motor=255;
 if (left_motor < -255) left_motor=-255;
 if (right_motor < -255) right_motor=-255;

 PWM3DCL = 0xc0;
 PWM3DCH = (uint8_t) ((left_motor<0) ? -left_motor : left_motor);
 if (left_motor >= 0 ) {
 	RC5PPS = 0x19; // PWM3
 	RC4PPS = 0x00; // software
 	LATC4 = 1; // drive motor control high
 } else {
 	RC5PPS = 0x00; // software
 	RC4PPS = 0x19; // PWM3
 	LATC5 = 1; // drive motor control high
 }

 PWM4DCL = 0xc0;
 PWM4DCH = (uint8_t) ((right_motor<0) ? -right_motor : right_motor);
 if (right_motor >= 0 ) {
 	RC2PPS = 0x1a; // PWM4
 	RC1PPS = 0x00; // software
 	LATC1 = 1; // drive motor control high
 } else {
 	RC2PPS = 0x00; // software
 	RC1PPS = 0x1a; // PWM4
 	LATC2 = 1; // drive motor control high
 }
}

void set_weapon_pwms(int16_t pwr3,int16_t pwr4) // input is -128 to +127, multiplied by 4x, gives a range of 0.5ms to 2.5ms (should have wanted 1ms to 2ms, by spec).
{
 if (pwr3 > 127) pwr3 = 127;
 if (pwr3 < -128) pwr3 = -128;

 if (pwr4 > 127) pwr4 = 127;
 if (pwr4 < -128) pwr4 = -128;

 	// PWM6PR is 10,000 for 20,000us
	// The resolution of PWM#DC is 2us per value.
	// The center is 1,500us (i.e. 750)
	// The range from center is +/-500
 PWM5DC = (uint16_t) (750 + 4 * pwr3); // 1.0ms to 2.0ms (range of 'pwr3' is -128 to +127)
 PWM6DC = (uint16_t) (750 + 4 * pwr4); // 1.0ms to 2.0ms (range of 'pwr4' is -128 to +127)
 PWM5LDCONbits.LDA = 1;
 PWM6LDCONbits.LDA = 1;
}

void I2C_Init(void) {
    // 1. Configure RC7 (SCL) and RC6 (SDA) as digital inputs
    ANSC6 = 0;
    ANSC7 = 0;
    TRISC6 = 1;
    TRISC7 = 1;
    WPUC6 = 0;
    WPUC7 = 0;
    //ODC6 = 1;
    //ODC7 = 1;
    //LATC6 = 0;
    //LATC7 = 0;

    // 2. Map PPS inputs and outputs bidirectionally to RB3 & RB4
    SSPCLKPPS = 0x10 + 0x07;       // RC7 -> SCL input
    SSPDATPPS = 0x10 + 0x06;       // RC6 -> SDA input
    RC7PPS    = 0x21;   // MSSP SCK/SCL -> RC7 output (0x21)
    RC6PPS    = 0x22;   // MSSP SDO/SDA -> RC6 output (0x22)

    // 3. Configure MSSP1 for I2C Master Mode @ 100 kHz
    SSP1STAT = 0x80;        // SMP = 1 (Slew rate control disabled for 100 kHz)
    SSP1CON1 = 0x28;        // SSPEN = 1 (Enable MSSP), SSPM<3:0> = 1000 (I2C Master)
    SSP1CON2 = 0x00;
    SSP1CON3 = 0x00;
#ifdef OSC16MHZ
    SSP1ADD  = 39;          // 16 MHz / (4 * (39 + 1)) = 100 kHz
#else // OSC16MHZ
    SSP1ADD  = 79;          // 32 MHz / (4 * (79 + 1)) = 100 kHz
#endif // OSC16MHZ

 SSP1IF = 0; // clear interrupt status flag
}

void CCP1_Capture_Init(void) {
    // 1. Configure RB7 as digital input
    TRISB7 = 1;
    //ANSB7 = 0;
    CCP1PPS = 0x08 + 0x07; // Explicitly map RB7 to CCP1 (default)

#ifdef OSC16MHZ
    // 2. Configure Timer1: FOSC/4 (16/4=8 MHz), 1:4 Prescaler -> 1 MHz (1 us/tick)
    T1CONbits.CKPS = 0b10; // 1:4 Prescale value
#else // OSC16MHZ
    // 2. Configure Timer1: FOSC/4 (32/4=8 MHz), 1:8 Prescaler -> 1 MHz (1 us/tick)
    T1CONbits.CKPS = 0b11; // 1:4 Prescale value
#endif // OSC16MHZ
    T1CONbits.CS = 0b00; // Clock source = FOSC/4
    TMR1H = 0;
    TMR1L = 0;
    T1CONbits.TMR1ON = 1;    // Start free-running Timer1

    // 3. Configure CCP1 for Rising Edge Capture
    CCP1CONbits.MODE = 0b0101; // Capture mode: every rising edge
    CCP1CONbits.EN = 1;        // Enable CCP1

    // 4. Enable CCP1 Interrupts
    PIR1bits.CCP1IF = 0;
    PIE1bits.CCP1IE = 1;
    INTCONbits.PEIE = 1;
    INTCONbits.GIE = 1;
}

int16_t PPM_us[8];
uint8_t ppm_wr_index;

void __interrupt() ISR(void) {
    static uint16_t rising_edge_time = 0;
    static uint16_t falling_edge_time = 0;

    if (PIE1bits.CCP1IE && PIR1bits.CCP1IF) {
        uint16_t captured_val = ((uint16_t)CCPR1H << 8) | CCPR1L;

        if (CCP1CONbits.MODE == 0b0101) {
            // Rising edge detected: save timestamp and switch to falling edge
            uint16_t gap_width_us = captured_val - rising_edge_time;
				// There should be 20ms-8*2ms=4ms minimum pulse width before restarting the sequence.
			if (gap_width_us > 3000)
					ppm_wr_index = 0; // after the large gap, start at index PPM#=0.
            rising_edge_time = captured_val;
            CCP1CONbits.MODE = 0b0100; // Capture mode: every falling edge
        } else {
            // Falling edge detected: calculate width (unsigned math handles rollover)
            // pulse_width_us = captured_val - rising_edge_time;
            //PPM_us[(ppm_wr_index++)&7] = captured_val - rising_edge_time - 1500;
			if (ppm_wr_index<=7)
            	PPM_us[(ppm_wr_index++)&7] = (int16_t) (captured_val - falling_edge_time - 1500);
            //new_measurement = true;
            CCP1CONbits.MODE = 0b0101; // Switch back to rising edge
			falling_edge_time = captured_val;
        }

        PIR1bits.CCP1IF = 0; // Clear interrupt flag
    }

    	// UART code comes from "uart_fifos.c"
     EMBED_UART_INTERRUPT

}



void i2c_write(uint8_t dev, uint8_t addr,uint8_t dat)
{
 uint8_t retval;

 // start bit
 SSP1CON2bits.SEN = 1;
 while (SSP1IF == 0)
	 ; // wait for start bit to be sent
 SSP1IF = 0; // clear interrupt status flag

 // device address (write)
 SSP1BUF = dev & 0xfe;
 while (SSP1IF == 0)
		 ; // wait for interrupt
 SSP1IF = 0; // clear interrupt status flag

 	// no ack!
 if (SSP1CON2bits.ACKSTAT==1) {
		 SSP1CON2bits.PEN = 1; // send a stop
 		while (SSP1IF == 0)
		 		; // wait for interrupt
 		SSP1IF = 0; // clear interrupt status flag
		 return;
 }

 // send sub-address
 SSP1BUF = addr;
 while (SSP1IF == 0)
		 ; // wait for interrupt
 SSP1IF = 0; // clear interrupt status flag

 // data byte
 SSP1BUF = dat;
 while (SSP1IF == 0)
		 ; // wait for interrupt
 SSP1IF = 0; // clear interrupt status flag

 // stop bit
 SSP1CON2bits.PEN = 1; // send a stop
 while (SSP1IF == 0)
 		; // wait for interrupt
 SSP1IF = 0; // clear interrupt status flag
}

uint8_t i2c_rdata[16];
void i2c_burst_read(uint8_t dev, uint8_t addr,uint8_t len)
{
 // start bit
 SSP1CON2bits.SEN = 1;
 while (SSP1IF == 0) {
	 //PIN_GLED=0;PIN_GLED=1; // wait for start bit to be sent
 }
 SSP1IF = 0; // clear interrupt status flag

 // device address (write)
 SSP1BUF = dev & 0xfe;
 while (SSP1IF == 0) {
	 //PIN_GLED=0;PIN_GLED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag

 	// no ack!
 if (SSP1CON2bits.ACKSTAT==1) {
		 SSP1CON2bits.PEN = 1; // send a stop
 		while (SSP1IF == 0) {
	 		//PIN_GLED=0;PIN_GLED=1; // wait for interrupt
 		}
 		SSP1IF = 0; // clear interrupt status flag
		 return;
 }
 /*
 if (SSP1CON2bits.ACKSTAT==0) {
		 SSP1CON2bits.PEN = 1; // send a stop
 		while (SSP1IF == 0)
		 		; // wait for interrupt
 		SSP1IF = 0; // clear interrupt status flag
		 return(1);
 }
 */

 // send sub-address
 SSP1BUF = addr;
 while (SSP1IF == 0) {
	//PIN_GLED=0;PIN_GLED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag

 // re-start bit
 SSP1CON2bits.RSEN = 1; // send a restart
 while (SSP1IF == 0) {
	//PIN_GLED=0;PIN_GLED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag

 // device address (read)
 SSP1BUF = dev | 0x01;
 while (SSP1IF == 0) {
	//PIN_GLED=0;PIN_GLED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag

	// read 'len' data bytes
 for (uint8_t i=0;i<len;i++) {
 		// read data byte
 	SSP1CON2bits.RCEN = 1; // initiate reception of a byte
 	while (SSP1IF == 0) {
		//PIN_GLED=0;PIN_GLED=1; // wait for interrupt
 	}
 	SSP1IF = 0; // clear interrupt status flag
 	i2c_rdata[i] = SSP1BUF;

	if (i==len-1)
 		SSP1CON2bits.ACKDT = 1; // not ack (i.e. last byte)
	else
 		SSP1CON2bits.ACKDT = 0; // ack
 	SSP1CON2bits.ACKEN = 1; // send the ACK bit
 	while (SSP1IF == 0) {
		//PIN_GLED=0;PIN_GLED=1; // wait for interrupt
 	}
 	SSP1IF = 0; // clear interrupt status flag
 }

 // stop bit
 SSP1CON2bits.PEN = 1; // send a stop
 while (SSP1IF == 0) {
	//PIN_GLED=0;PIN_GLED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag
}

static inline void I2C1_WaitIdle(void) {
    // Wait until Start, Repeated Start, Stop, Receive, Ack, and R/W are all idle
    while ((SSP1CON2 & 0x1F) || (SSP1STATbits.R_nW));
}

void I2C1_Start(void) {
    I2C1_WaitIdle();
    SSP1CON2bits.SEN = 1;           // Initiate Start condition
    while (SSP1CON2bits.SEN);       // Wait for Start to complete
}

void I2C1_RepeatedStart(void) {
    I2C1_WaitIdle();
    SSP1CON2bits.RSEN = 1; // Initiate Repeated Start condition
}


void I2C1_Stop(void) {
    I2C1_WaitIdle();
    SSP1CON2bits.PEN = 1;           // Initiate Stop condition
    while (SSP1CON2bits.PEN);       // Wait for Stop to complete
}

// Writes one byte and returns true if the slave sent an ACK (ACKSTAT == 0)
bool I2C1_WriteByte(uint8_t data) {
    I2C1_WaitIdle();
    PIR1bits.SSP1IF = 0;            // Clear MSSP interrupt flag
    SSP1BUF = data;                 // Load buffer to start transmission
    while (!PIR1bits.SSP1IF) {
	    ;       // Wait for 9th clock cycle (ACK/NACK) to finish
	 PIN_GLED=1;PIN_GLED=0; // toggle a LED
    }
    PIR1bits.SSP1IF = 0;
    return !SSP1CON2bits.ACKSTAT;   // 0 = ACK received, 1 = NACK received
}

// Read a single byte; pass ack = 1 to send ACK (more bytes to read), ack = 0 to send NACK (last byte)
uint8_t I2C1_Read(uint8_t ack) {
    uint8_t data;
    
    I2C1_WaitIdle();
    SSP1CON2bits.RCEN = 1; // Enable Receive mode
    
    I2C1_WaitIdle();
    data = SSP1BUF;        // Read received byte from buffer
    
    I2C1_WaitIdle();
    SSP1CON2bits.ACKDT = (ack) ? 0 : 1; // 0 = ACK, 1 = NACK
    SSP1CON2bits.ACKEN = 1;             // Send ACK/NACK sequence
    
    return data;
}

uint8_t i2c_read(uint8_t dev, uint8_t addr)
{
 uint8_t retval;

 // start bit
 I2C1_Start();

 // device address (write)
 if (!I2C1_WriteByte(dev & 0xfe)) {
	 I2C1_Stop();
	 return(0);
 }

 // send sub-address
 if (!I2C1_WriteByte(addr)) {
	 I2C1_Stop();
	 return(0);
 }

 // re-start bit
 I2C1_RepeatedStart();

 // device address (read)
 if (!I2C1_WriteByte(dev | 0x01)) {
	 I2C1_Stop();
	 return(0);
 }

 // read data byte
 retval = I2C1_Read(0); // with NACK

 // stop bit
 I2C1_Stop();
 
 return(retval);
}
// Returns angle in degrees [-180, 180] 
// Ensure inputs fit within int16_t to prevent 32-bit overflow during multiplication 
int16_t fast_atan2_deg(int16_t y, int16_t x) {

 if (x == 0 && y == 0) 
	return 0; 
 int32_t abs_x = (x < 0) ? -(int32_t)x : x; 
 int32_t abs_y = (y < 0) ? -(int32_t)y : y; 
 int32_t num, den; 
 if (abs_x >= abs_y) { 
	num = abs_y; den = abs_x; 
 } else { 
	num = abs_x; den = abs_y; 
 } // Second-order polynomial approximation in 32-bit integer math 

 // Equivalent to: 45 * (num/den) + 16 * (num/den) * (1 - num/den) 
 int32_t angle = (45 * num + (16 * num * (den - num)) / den) / den; 
 // Unfold octant and quadrants 
 if (abs_x < abs_y) angle = 90 - angle; 
 if (x < 0) angle = 180 - angle; 
 if (y < 0) angle = -angle; 

 return (int16_t)angle; 
} 


#define HIST_DEPTH 8 // must be a power of 2
int16_t hist_deg[HIST_DEPTH]; 
uint8_t hist_index;

void delay_ms(int16_t ms)
{
 for (int16_t i=-1;i<=ms/33;i++) {
	 while (TMR2IF==0)
		 ;
	 TMR2IF=0;
 }
}

#define BNO055_ADDR_W 0x50  // 0x28 << 1
#define BNO055_ADDR_R 0x51  // (0x28 << 1) | 1

void init_bno055(void)
{
     delay_ms(700); // Wait for BNO055 POR boot

    i2c_write(BNO055_ADDR_W, 0x3D, 0x00); // OPR_MODE -> CONFIGMODE
    delay_ms(25);

    i2c_write(BNO055_ADDR_W, 0x3E, 0x00); // PWR_MODE -> Normal
    delay_ms(10);

    i2c_write(BNO055_ADDR_W, 0x07, 0x00); // PAGE_ID -> Page 0
    i2c_write(BNO055_ADDR_W, 0x3D, 0x0C); // OPR_MODE -> NDOF Fusion
    delay_ms(20);
}

int16_t bno055_ReadHeading(void) {
    uint8_t raw[6];
    // Burst read 6 bytes starting at EUL_HEADING_LSB (0x1A)
    i2c_burst_read(BNO055_ADDR_W, 0x1A, 6);

    //int16_t h = (int16_t)((i2c_rdata[1] << 8) | i2c_rdata[0]);
    return( (int16_t)((i2c_rdata[1] << 8) | i2c_rdata[0]) );
    //int16_t r = (int16_t)((raw[3] << 8) | raw[2]);
    //int16_t p = (int16_t)((raw[5] << 8) | raw[4]);

    // Default unit is degrees: 1 degree = 16 LSB
    //euler->heading = h / 16;
    //euler->roll    = (float)r / 16.0f;
    //euler->pitch   = (float)p / 16.0f;
}

int16_t rotary_offset = 0;

void run_rc_car(void)
{
 int16_t avg;
 int16_t rot_angle;
 int16_t compass_avg;

 // setup PWM3 and PWM4 to drive the motors
 // about 20ms period MFINTOSC (0.5Mhz / 16 / 50x = divider of 625, round up to 1024).
 // 1ms to 2ms high time
 // for a 10-bit PWM3/4: the resolution is about 100 out of 1023 clock cycles
 T2CONbits.OUTPS = 0; // divide by 1 (not used)
 T2HLTbits.MODE = 0; // simple free-running
 T2CLKCONbits.CS = 5; // MFINTOSC (500Khz)
 T2CONbits.CKPS = 6; // divide by 16: 500,000 Hz/50/16 = 625
 T2PR = (uint8_t) (625/4); // 155
 T2CONbits.ON = 1;

 PWM3CON = 0;
 PWM4CON = 0;
 PWM3CONbits.POL = 1; // invert so that a small PWM number will end up with H + mostlyH on IN# pins, and OUT# will end up with L+mostlyL.
 PWM4CONbits.POL = 1;
 CCPTMRS2bits.P3TSEL = 0; // use TMR2
 CCPTMRS2bits.P4TSEL = 0; // use TMR2
 set_drive_pwm(0,0);

 TMR2IF = 0;
 while (!TMR2IF)
	 ; // wait for 1 full cycle, then enable PWM3.
 PWM3CONbits.EN = 1;
 PWM4CONbits.EN = 1;

 /*
 ANSA0 = 0;
 RA0PPS = 0x19; // PWM3
 WPUA0 = 0;
 //PIN_OUT2 = PWR_DEFAULT; // turn on/off power
 TRISA0 = 0; // always drive

 ANSA1 = 0;
 RA1PPS = 0x1a; // PWM4
 WPUA1 = 0;
 //PIN_OUT3 = PWR_DEFAULT; // turn on/off power
 TRISA1 = 0; // always drive
*/



 
 PIN_GLED = 0;

 // wait 1s
 for (uint8_t i=0;i<20;i++) {
     	delay_ms(50);
 	PIN_GLED = i&1;
 }

 PIN_GLED = 0;
 PIN_GLED = 1;
 for (uint8_t i=0;i<20;i++) {
     	delay_ms(50);
 	PIN_BLED = i&1;
 }

 init_bno055();

#ifdef OLD_DEVICE_CANT_BUY_ANYMORE
 // Initialize 9-axis accel/gyro/compass
 i2c_read(I2C_DEV_GYRO,0);  // should return 0xEA
 i2c_write(I2C_DEV_GYRO, 0x06, 0x80); // full device reset
 delay_ms(100); // wait 50-100ms;

 i2c_write(I2C_DEV_GYRO, 0x06, 0x01); // clear SLEEP bit, and select PLL
 delay_ms(10); // wait 10ms
 i2c_write(I2C_DEV_GYRO, 0x07, 0x00); // Enable 3 accel, 3 gyro axes

#define BANK_SEL 0x7f
 i2c_write(I2C_DEV_GYRO, BANK_SEL, 0x20); // bank 0x20
 i2c_write(I2C_DEV_GYRO, 0x00, 0x0a); // 100Hz sample rate
 i2c_write(I2C_DEV_GYRO, 0x01, 0x01); // 250degrees/second, 196Hz bandwidth
 i2c_write(I2C_DEV_GYRO, 0x11, 0x0A); // Accel 102Hz sample rate divider
 i2c_write(I2C_DEV_GYRO, 0x14, 0x01); // Accel +/-2g, 246Hz bandwidth

 i2c_write(I2C_DEV_GYRO, BANK_SEL, 0x0); // bank 0x0
 i2c_write(I2C_DEV_GYRO, 0x03, 0x0); // disable internal i2c master
 i2c_write(I2C_DEV_GYRO, 0x0f, 0x2); // enable BYPASS_EN
 delay_ms(10); // wait 10ms

 i2c_read(I2C_DEV_MAG, 0x01); // should return 0x09
 i2c_write(I2C_DEV_MAG, 0x31, 0x08); // continuous measurement mode 4 (100Hz)
 delay_ms(10); // wait 10ms
#endif

 set_drive_pwm(0,0);
 	// wait in the centered position for 4s (4*50hz)
 PIN_GLED = 1; // on
 PIN_BLED = 0; // off
 for (uint16_t i=0;i<4*50;i++) {
	 while (TMR2IF==0)
		 ;
	 TMR2IF=0;
 	PIN_GLED = i&1;
 	 set_drive_pwm(0,0);
	 set_weapon_pwms((i/50)*(128/10),0); // move every second to a new position
 }
 set_drive_pwm(10,10); // slow forwards
 PIN_GLED = 0; // off
 for (uint16_t i=0;i<1*50;i++) {
	 while (TMR2IF==0)
		 ;
	 TMR2IF=0;
 	 set_drive_pwm(10,10); // slow forwards
	 //set_weapon_pwms(64,0);
	 set_weapon_pwms((i/50)*(128/10),0); // move every second to a new position
 }

 /*
  	// test eeprom value changes
 ee.inv_leftdrive = 1;
 ee.inv_rightdrive = 1;
 update_eeprom();
 */


 	// test the HBridge motor drivers and weapon PWM outputs
 while (1) {
	 set_drive_pwm(0,0);
	 delay_ms(1000);

	 PIN_BLED = 1;
	 for (int i=0;i<255;i+=1) {
	 	set_drive_pwm(i,i);  // go from 0 power to full power forwards
		delay_ms(30);
		PIN_GLED = (i/50)&1;
	 	set_weapon_pwms(i-128,-(i-128)); // increment/decrement pwm
	 	//set_weapon_pwms(0,10);
	 }
	 PIN_BLED = 0;
	 for (int i=0;i<255;i+=1) {
	 	set_drive_pwm(-i,-i);  // go from 0 power to full power reverse
		delay_ms(30);
		PIN_GLED = (i/50)&1;
	 	set_weapon_pwms(i-128,-(i-128)); // increment/decrement pwm
	 	//set_weapon_pwms(-10,0);
	 }
 }

 uint8_t cntr=0;
 uint8_t pos=0;
 while (1) {
	 if (TMR2IF==1) {
		 cntr++;
		 TMR2IF = 0; // clear ISR
		if (0) {
			//set_lr_pwm(128,128); // don't drive
				// Drive the robot from the left joystick only.
			//set_lr_pwm((-PPM_us[CH_FWDREV]-PPM_us[CH_LEFTRIGHT])/4+128,(-PPM_us[CH_FWDREV]+PPM_us[CH_LEFTRIGHT])/4+128);

		} 
		/*else {
			if (cntr!=255) {
				if (cntr < 128)
 					set_lr_pwm(cntr*2,cntr*2);
				else
 					set_lr_pwm(((uint8_t)255-cntr)*2,((uint8_t)255-cntr)*2);
			}
		}
		*/
		if (0) { 
				// SG90 servo wiggle back and forth slowly
			if (cntr < 128)
				set_weapon_pwms((int16_t)cntr*2-(int16_t) 128,0);
			else
				set_weapon_pwms(((int16_t)255-cntr)*2-(int16_t) 128,0);
		} 
		if (0) {
			set_weapon_pwms((PPM_us[CH_FWDREV])/4,0); // use the first joystick to control the SG90 servo
		}
		//pos += (PIN_GLED = i2c_read(I2C_DEV_GYRO,0));
		/*
		uint8_t mag_readings[8];
		for (uint8_t i=0;i<8;i++)
			mag_readings[i] = i2c_read(I2C_DEV_MAG, 0x11+i);
		*/
			// ************************
			// Read the current magnetic heading.
			// ************************
		i2c_burst_read(I2C_DEV_MAG,0x11,8);
		int16_t magx = (i2c_rdata[1]<<8) + i2c_rdata[0] - 99; // 99 and 38 are center offsets, so that the 4 compass points are close to 90degrees off from each other.
		int16_t magy = (i2c_rdata[3]<<8) + i2c_rdata[2] + 38; // Neal, todo, fixme: there is also X vs Y scaling that should be done.
		hist_deg[(hist_index++)&(HIST_DEPTH-1)] = fast_atan2_deg(magy, magx);
			// calculate the average angle over the last 8 samples, including that they may be off by 359 degrees from each other.
		compass_avg=0;
		for (uint8_t i=0;i<HIST_DEPTH;i++) {
			if (hist_deg[0] > hist_deg[i]+180)
					compass_avg += hist_deg[i]+360;
			else if (hist_deg[0] < hist_deg[i]-180)
					compass_avg += hist_deg[i]-360;
			else
					compass_avg += hist_deg[i];
		}
		compass_avg = (compass_avg+HIST_DEPTH/2)/HIST_DEPTH; // round to nearest degree after division
		if (compass_avg > 180) compass_avg-=360;
		if (compass_avg < -180) compass_avg+=360;
		//set_weapon_pwms(compass_avg/2,-compass_avg/2);

			// ************************
			// get the desired rotary joystick angle
			// ************************
		rot_angle = fast_atan2_deg(PPM_us[CH_ROT2],PPM_us[CH_ROT1]);
			// get the difference
		int16_t diff = rot_angle - compass_avg - rotary_offset;
		if (diff < -180) diff+=360;
		if (diff > 180) diff-=360;
		//set_weapon_pwms(rot_angle,0);
		//set_weapon_pwms(PPM_us[CH_ROT1]/10,PPM_us[CH_ROT2]/10);
		//set_weapon_pwms(128,0);
		set_weapon_pwms(PPM_us[CH_LEFTRIGHT]/4,0);
	
		//set_weapon_pwms(diff,0); // have servo show steering direction and amplitude.
		//if (diff > 90) diff=90;
		//if (diff < -90) diff=-90;
		if (abs(diff)<10) diff = 0; // no steering below 10degrees off
		else if (diff < -45) diff = -90;
		else if (diff < 0) diff = -45;
		else if (diff > 45) diff = 90;
		else if (diff > 0) diff = 45;
		
			// The switch WILL be disabled initially when the FLYSKY radio turns on (firmware requirement)
		if (PPM_us[CH_EN_ROT] < -250) { // rotary controller disabled => use LEFT/RIGHT joystick for steering
			set_drive_pwm((-PPM_us[CH_FWDREV]+PPM_us[CH_LEFTRIGHT]/2)/4,(-PPM_us[CH_FWDREV]-PPM_us[CH_LEFTRIGHT]/2)/4);
			rotary_offset += diff;
			if (rotary_offset > 180) rotary_offset -= 360;
			if (rotary_offset < -180) rotary_offset += 360;
		//} else if (PPM_us[CH_EN_ROT] > 250) { // rotary controller enabled with compass => ignore LEFT/RIGHT joystick
		// Neal, todo, fixme: add code for using the compass here!!!
		} else { // rotary controller enabled without compass => ignore LEFT/RIGHT joystick
			set_drive_pwm((-PPM_us[CH_FWDREV]+diff*2)/4,(-PPM_us[CH_FWDREV]-diff*2)/4);
		}

		//set_weapon_pwms(cntr-(int16_t) 128,0);
 		//set_lr_pwm(cntr,255-cntr);
 		//set_lr_pwm(cntr/4+128-32,255-(cntr/4+128-32));
	 }
	 PIN_GLED = ((cntr >> 4)&1); // blink the LED several times a second
	 //PIN_GLED = ((rot_angle < 0) ? 1 : 0) ^ (abs(rot_angle)<90 ? 1 : 0); // show which magnetic quadrant
	 //PIN_GLED = ((compass_avg < 0) ? 1 : 0) ^ (abs(compass_avg)<90 ? 1 : 0); // show which magnetic quadrant


 	 //if (((cntr>>5)&1) == 0)
 		//set_lr_pwm(0,0);
	 //else
 		//set_lr_pwm(255,255);
 }
}

int main(void)
{
	// ***************
	// setup cpu clock to 16 or 32Mhz
	// ***************
 //PRIMUX = 1; // clock from HF
 //PLLMUX = 0; // disable 4x pll

#ifdef OSC16MHZ // at 32Mhz, the MCU needs > 4.5V.   At 16MHZ, the MCU needs > 2.0V.
 OSCCONbits.IRCF = 0xf; // 16Mhz
 //OSCCONbits.SPLLEN = 1; // enable 4x pll
 OSCCONbits.SCS = 2; // DON'T use pll
#else
 OSCCONbits.IRCF = 0xe; // 8Mhz
 OSCCONbits.SPLLEN = 1; // enable 4x pll
 OSCCONbits.SCS = 0; // use pll
#endif

 PPSLOCK = 0;

	// ***************
	// Setup Watchdog Timer
	// ***************
#ifdef USE_WDT
 WDTCONbits.WDTPS = WATCHDOG_256S; // set initial 256s timeout
 WDTCONbits.SWDTEN = 1;
#endif

OPTION_REGbits.nWPUEN = 0; // enable global Weak Pull Ups by individual WPUx# registers

 	// ***************
 	// setup I2C
 	// ***************
 I2C_Init();
 	//read_eeprom();

	// ***************
	// setup IO pins
	// ***************
	
 	// ICSPCLK/DAT RB6/RB7
	// These are also shared by buttons, so don't drive them.
	// Neal, todo, fixme: should be used as IBUS and Uart.
LATB6 = 0;
LATB7 = 0;
TRISB7 = 1;
WPUB6 = 1;
WPUB7 = 1;
	
	// GreenLED
ANSA2 = 0;
TRISA2 = 0; // always drive
PIN_GLED = 1; // turn on the LED
RA2PPS = 0; // software direct pin control
WPUA2 = 0;

	// BlueLED
ANSA5 = 0;
TRISA5 = 0; // always drive
PIN_BLED = 1; // turn on the LED
RA5PPS = 0; // software direct pin control
WPUA5 = 0;

 	// ****************************
	// "PWM3","PWM4" pins for weapon motors (uses 16-bit pwm5,6)
 	// setup RA0/RA1,PWM5/6 to output for a servo/ESC for the weapon motor
 	// 20ms period (50Hz)
 	// 1ms-2ms duty cycle
 	// ****************************
 ANSA0 = 0;
 RA0PPS = 0x1d; // PWM5
 WPUA0 = 0;
 TRISA0 = 0; // always drive

 ANSA1 = 0;
 RA1PPS = 0x1e; // PWM6
 WPUA1 = 0;
 TRISA1 = 0; // always drive

#ifdef OSC16MHZ
 PWM5CLKCON = 0x50; // CS=Fosc (16MHz), prescaler 32:1
#else // OSC16MHZ
 PWM5CLKCON = 0x60; // CS=Fosc (32MHz), prescaler 64:1
#endif // OSC16MHZ
 PWM5PR = 9999; // 20ms
 PWM5PH = 0; // zero phase offset
 PWM5CON = 0; // clear control register

#ifdef OSC16MHZ
 PWM6CLKCON = 0x50; // CS=Fosc (16MHz), prescaler 32:1 => 500khz
#else // OSC16MHZ
 PWM6CLKCON = 0x60; // CS=Fosc (32MHz), prescaler 64:1 => 500khz
#endif // OSC16MHZ
       // 500,000Hz / 50Hz (20ms) = 10,000
 PWM6PR = 9999; // 20ms
 PWM6PH = 0; // zero phase offset
 PWM6CON = 0; // clear control register

 set_weapon_pwms(0,0); // centered power output (i.e. should be idle at 1.5ms)
 PWM5CONbits.EN = 1; // Enable PWM.
 PWM6CONbits.EN = 1; // Enable PWM.

	// **************************
 	// setup CCP1 to receive the PPM signal from the receiver
	// **************************
 CCP1_Capture_Init();

	// **************************
	// Setup PWM3/PWM4 to drive the H-bridge.
	// 20kHz to 40kHz is ideal (out of hearing range, and doesn't add much heat to hbridge)
	// Fosc / 256 / 30kHz = 2.08
	// Fosc/4 / 30kHz = 4,000/30 = 133 => 
	// **************************
 T2CONbits.OUTPS = 0; // divide by 1 (not used)
 T2HLTbits.MODE = 0; // simple free-running
 T2CLKCONbits.CS = 5; // MFINTOSC
 T2CONbits.CKPS = 1; // divide by 2: 16MHz/256/30kHz = 2
 T2PR = 255; // give lots of resolution
 T2CONbits.ON = 1;

 PWM3CON = 0;
 PWM4CON = 0;
 //PWM3CONbits.POL = 0;
 //PWM4CONbits.POL = 0;
 CCPTMRS2bits.P3TSEL = 0; // use TMR2
 CCPTMRS2bits.P4TSEL = 0; // use TMR2

 LATC5 = 1; // drive motor control high (or PWM)
 LATC4 = 1; // drive motor control high (or PWM)
 set_drive_pwm(255,255);

 ANSC5 = 0;
 //RC5PPS = 0x1d; // PWM3 or software
 WPUC5 = 0;
 TRISC5 = 0; // always drive

 ANSC4 = 0;
 //RC4PPS = 0x1d; // PWM3 or software
 WPUC4 = 0;
 TRISC4 = 0; // always drive

 //ANSC1 = 0;
 //RC1PPS = 0x1d; // PWM3 or software
 WPUC1 = 0;
 TRISC1 = 0; // always drive

 ANSC2 = 0;
 //RC2PPS = 0x1d; // PWM3 or software
 WPUC2 = 0;
 TRISC2 = 0; // always drive

 TMR2IF = 0;
 while (!TMR2IF)
	 ; // wait for 1 full cycle, then enable PWM3/4.
 PWM3CONbits.EN = 1;
 PWM4CONbits.EN = 1;

	// **************************
	// Set VREF for HBRIDGE to 5V (this should probably disable it)
	// Neal, todo, fixme: probably should set this to a reasonable value to do some current limiting.  And read the setting from the eeprom.
	// Should use an ADC+OPAMP as output.
	// **************************
 LATB1 = 1; // drive to 5V
 ANSB1 = 0;
 RB1PPS = 0; // software
 WPUB1 = 0;
 TRISB1 = 0; // always drive

 // *****************************************
 // Setup uart to decode ibus protocol (115.2kbaud).
 // *****************************************

	// RX input Pin (pin RB7)
//ANSB7 = 0;
TRISB7 = 1;
RXPPS = 0x08 | 0x7; // source is pin RB7
WPUB7 = 0;

	// TX output (pin RB6)
//ANSB6 = 0;
LATB6 = 0; // drive 0, because it won't clobber the UART
//TRISB6 = 0;
RB6PPS = 0x24; // TX/CK
WPUB6 = 0;

#ifdef OSC16MHZ
uart_setup_hz(B115200, (uint32_t) 16000000);
#else
uart_setup_hz(B115200, (uint32_t) 32000000);
#endif

I2C_Init();
 while (1) {
	 PIN_GLED = 0;
	 PIN_BLED = 1;
 	read_eeprom();
	for (uint32_t i=0;i<10000;i++) 
		;
	 //delay_ms(100);
	 PIN_GLED = 1;
	 PIN_BLED = 0;
	for (uint32_t i=0;i<10000;i++) 
		;
	 //delay_ms(100);
 }

run_rc_car();



while (1) {
	PIN_GLED = (__bit) (position&1);

		// send the updated position over the uart
	if (changed && is_uart_write_empty()) {
		changed = 0;

			// copy the position variable with interrupts disabled
 		INTCONbits.GIE = 0; // dis-able all interrupts
		int16_t pos = position;
 		INTCONbits.GIE = 1; // enable all interrupts

		write_uart_hex((unsigned long)position,3);
		write_uart('\n');
		//sleep_ms(100);
	}

	handle_uart();
 }
}

		// *************************************
		// receive uart commands from Arduino:
		// "n#" - set number of neopixels (0==disable the output pin)
		// "p#" - set neopixel color pattern
		// *************************************
char uart_command;
uint8_t uart_value=0;
void handle_uart(void) {
	int16_t ch = read_uart();
	if (ch!=-1) {
		//PIN_GLED = RC5^1;
		if ((ch>='0') && (ch<='9'))
			uart_value = (uint8_t) ((uart_value<<4) + (uint8_t)ch-(uint8_t)'0');
		else if ((ch>='A') && (ch<='F'))
			uart_value = (uint8_t) ((uart_value<<4) + (uint8_t)ch-(uint8_t)'A'+(uint8_t)10);
		else if ((ch>='a') && (ch<='f'))
			uart_value = (uint8_t) ((uart_value<<4) + (uint8_t)ch-(uint8_t)'a'+(uint8_t)10);
		else if (ch=='\r') {
		} else if (ch=='\n') {
			char led;
			switch (uart_command) {
				case 'v': // voltage enables
					PIN_OUT0 = (uart_value>>0)&1;
					PIN_OUT1 = (uart_value>>1)&1;
					PIN_OUT2 = (uart_value>>2)&1;
					PIN_OUT3 = (uart_value>>3)&1;
				break;
			}
			uart_command = 0;
			uart_value = 0;
		} else {
			uart_command = (uint8_t)ch;
		}
	}
}

void read_eeprom(void)
{
 i2c_read(I2C_DEV_EE, 0);
 return;
	// Read all bytes from the on-board i2c eeprom 24c01
 for (uint8_t i=0;i<sizeof(struct st_eeprom_data);i++) {
 	((uint8_t*)&ee)[i] = i2c_read(I2C_DEV_EE, i);
 }

 	// eeprom data structure doesn't match, so re-write it with reasonable values.
 if ((ee.st_size != sizeof(struct st_eeprom_data)) || (ee.st_magic!=0x35)) {
	 ee.st_size = sizeof(struct st_eeprom_data);

	 ee.ch_rot1 = CH_ROT1;
	 ee.ch_rot2 = CH_ROT2;
	 ee.ch_leftright = CH_LEFTRIGHT;
	 ee.ch_fwdrev = CH_FWDREV;
	 ee.ch_weapon1 = CH_WEAPON1;
	 ee.ch_weapon2 = CH_WEAPON2;

	 ee.inv_leftdrive = 0;
	 ee.inv_rightdrive = 0;

	 ee.st_magic = 0x35;
	 update_eeprom();
 }
}

void update_eeprom(void)
{
 for (uint8_t i=0;i<sizeof(struct st_eeprom_data);i++) {
	 	// Only write to the eeprom when the data doesn't match (yes this takes significantly longer, but writes are done in human time).
 	uint8_t val = i2c_read(I2C_DEV_EE, i);
 	uint8_t sw_val = ((uint8_t*)&ee)[i];
	if (val != sw_val)
 		i2c_write(I2C_DEV_EE, i, ((uint8_t*)&ee)[i] );
 }
}

/*
void reboot_now(void)
{
 INTCONbits.GIE = 0; // disable all interrupts
 WDTCONbits.WDTPS = WATCHDOG_1mS; // set 1ms timeout
 WDTCONbits.SWDTEN = 1;
 while (1) ; // wait till the PIC reboots (should be ~1ms)
}

void kick_watchdog(void)
{
#ifdef USE_WDT
 //WDTCONbits.WDTPS = WATCHDOG_64S; // set 64s timeout
 WDTCONbits.WDTPS = WATCHDOG_8S; // set 8s timeout
 WDTCONbits.SWDTEN = 1;
 CLRWDT();
#endif
}
*/
