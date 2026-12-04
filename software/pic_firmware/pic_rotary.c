#include <pic.h>
#include <xc.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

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

#define PIN_LED LATC5 // output only

#define PIN_OUT0 LATB0 // output only
#define PIN_OUT1 LATB1 // output only
#define PIN_OUT2 LATA0 // output only
#define PIN_OUT3 LATA1 // output only

#define  PWR_DEFAULT 0 // default pin power is OFF

#if 1
	#define PIN_NEO LATB6 // PGC pin
	#define TRIS_NEO TRISB6 // PGC pin
#else
	#define PIN_NEO LATB5 // unconnected pin - necessary for debugging
	#define TRIS_NEO TRISB5 // unconnected pin - necessary for debugging
#endif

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

uint8_t neopixel_count=0;
uint8_t neopixel_pattern=PATTERN_BLACK+0x08;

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

void enable_AB_decoder(void)
{
 position = 0;
 changed = 0;
 	// enable pullup on A/B pins
 WPUA2 = 1;
 WPUA3 = 1;
 TRISA2 = 1;
 TRISA3 = 1;
 ANSA2 = 0;
 ANSA3 = 0;
 	// Enable ISR
 IOCAN = 0x0c; // enable interrupt on Negative change
 IOCAP = 0x0c; // enable interrupt on Positive change
 INTCONbits.IOCIE = 1; // enable interrupt on change
 INTCONbits.PEIE = 1; // enable all interrupts
 INTCONbits.GIE = 1; // enable all interrupts
}

/*
void sleep_ms(int16_t i)
{
 uint16_t j;
 while ((i--) > 0)
	 for (j=0;j<612;j++)
		 ;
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
#define CH_WEAPON 5
#define CH_WEAPON2 6
#define CH_WEAPON3 7

#define I2C_DEV_GYRO 0xD0 // or could be 0xD2 depending on ADD0 pin.
#define I2C_DEV_MAG 0x18

void set_lr_pwm(int16_t left_motor, int16_t right_motor);
void set_weapon_pwm(int16_t pwr);

void set_lr_pwm(int16_t left_motor, int16_t right_motor)
{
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
	if (left_motor < 0) {
				// make both of them higher
			right_motor -= left_motor;
			left_motor = 0;
	}
	if (right_motor < 0) {
				// make both of them higher
			left_motor -= right_motor;
			right_motor = 0;
	}
#endif
 if (left_motor > 255) left_motor=255;
 if (right_motor > 255) right_motor=255;
 if (left_motor < 0) left_motor=0;
 if (right_motor < 0) right_motor=0;
 uint8_t val;
 val = (left_motor>>3) + 31; // want midpoint to be 47, range of 31-62
 PWM3DCL = ((val&3)<<6);
 PWM3DCH = (val>>2);
 //PWM3DCH = 0;

 val = (right_motor>>3) + 31;
 PWM4DCL = ((val&3)<<6);
 PWM4DCH = (val>>2);
 //PWM4DCL = 0;
 //PWM4DCH = 0;
}

void set_weapon_pwm(int16_t pwr) // input is -128 to +127, multiplied by 4x, gives a rangd of 0.5ms to 2.5ms (should have wanted 1ms to 2ms, by spec).
{
 if (pwr > 127) pwr = 127;
 if (pwr < -128) pwr = -128;
 PWM11DC = 750 + 4 * pwr; // 1.0ms to 2.0ms (range of 'pwr' is -128 to +127)
 PWM11LDCONbits.LDA = 1;
}

void I2C_Init(void) {
    // 1. Configure RC4 (SCL) and RC3 (SDA) as digital inputs
    ANSB3 = 0;
    ANSB4 = 0;
    TRISB3 = 1;
    TRISB4 = 1;
	WPUB3 = 0;
	WPUB4 = 0;

    // 2. Map PPS inputs and outputs bidirectionally to RB3 & RB4
    SSPCLKPPS = 0x08 + 0x04;       // RB4 -> SCL input
    SSPDATPPS = 0x08 + 0x03;       // RB3 -> SDA input
    RB4PPS    = 0b100001;   // MSSP SCK/SCL -> RB3 output (0x21)
    RB3PPS    = 0b100010;   // MSSP SDO/SDA -> RB4 output (0x22)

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
            	PPM_us[(ppm_wr_index++)&7] = captured_val - falling_edge_time - 1500;
            //new_measurement = true;
            CCP1CONbits.MODE = 0b0101; // Switch back to rising edge
			falling_edge_time = captured_val;
        }

        PIR1bits.CCP1IF = 0; // Clear interrupt flag
    }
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
	 //PIN_LED=0;PIN_LED=1; // wait for start bit to be sent
 }
 SSP1IF = 0; // clear interrupt status flag

 // device address (write)
 SSP1BUF = dev & 0xfe;
 while (SSP1IF == 0) {
	 //PIN_LED=0;PIN_LED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag

 	// no ack!
 if (SSP1CON2bits.ACKSTAT==1) {
		 SSP1CON2bits.PEN = 1; // send a stop
 		while (SSP1IF == 0) {
	 		//PIN_LED=0;PIN_LED=1; // wait for interrupt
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
	//PIN_LED=0;PIN_LED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag

 // re-start bit
 SSP1CON2bits.RSEN = 1; // send a restart
 while (SSP1IF == 0) {
	//PIN_LED=0;PIN_LED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag

 // device address (read)
 SSP1BUF = dev | 0x01;
 while (SSP1IF == 0) {
	//PIN_LED=0;PIN_LED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag

	// read 'len' data bytes
 for (uint8_t i=0;i<len;i++) {
 		// read data byte
 	SSP1CON2bits.RCEN = 1; // initiate reception of a byte
 	while (SSP1IF == 0) {
		//PIN_LED=0;PIN_LED=1; // wait for interrupt
 	}
 	SSP1IF = 0; // clear interrupt status flag
 	i2c_rdata[i] = SSP1BUF;

	if (i==len-1)
 		SSP1CON2bits.ACKDT = 1; // not ack (i.e. last byte)
	else
 		SSP1CON2bits.ACKDT = 0; // ack
 	SSP1CON2bits.ACKEN = 1; // send the ACK bit
 	while (SSP1IF == 0) {
		//PIN_LED=0;PIN_LED=1; // wait for interrupt
 	}
 	SSP1IF = 0; // clear interrupt status flag
 }

 // stop bit
 SSP1CON2bits.PEN = 1; // send a stop
 while (SSP1IF == 0) {
	//PIN_LED=0;PIN_LED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag
}

uint8_t i2c_read(uint8_t dev, uint8_t addr)
{
 uint8_t retval;

 // start bit
 SSP1CON2bits.SEN = 1;
 while (SSP1IF == 0) {
	 //PIN_LED=0;PIN_LED=1; // wait for start bit to be sent
 }
 SSP1IF = 0; // clear interrupt status flag

 // device address (write)
 SSP1BUF = dev & 0xfe;
 while (SSP1IF == 0) {
	 //PIN_LED=0;PIN_LED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag

 	// no ack!
 if (SSP1CON2bits.ACKSTAT==1) {
		 SSP1CON2bits.PEN = 1; // send a stop
 		while (SSP1IF == 0) {
	 		//PIN_LED=0;PIN_LED=1; // wait for interrupt
 		}
 		SSP1IF = 0; // clear interrupt status flag
		 return(0);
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
	//PIN_LED=0;PIN_LED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag

 // re-start bit
 SSP1CON2bits.RSEN = 1; // send a restart
 while (SSP1IF == 0) {
	//PIN_LED=0;PIN_LED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag

 // device address (read)
 SSP1BUF = dev | 0x01;
 while (SSP1IF == 0) {
	//PIN_LED=0;PIN_LED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag

 // read data byte
 SSP1CON2bits.RCEN = 1; // initiate reception of a byte
 while (SSP1IF == 0) {
	//PIN_LED=0;PIN_LED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag
 retval = SSP1BUF;

 SSP1CON2bits.ACKDT = 1; // not ack (i.e. last byte)
 SSP1CON2bits.ACKEN = 1; // send the ACK bit
 while (SSP1IF == 0) {
	//PIN_LED=0;PIN_LED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag

 // stop bit
 SSP1CON2bits.PEN = 1; // send a stop
 while (SSP1IF == 0) {
	//PIN_LED=0;PIN_LED=1; // wait for interrupt
 }
 SSP1IF = 0; // clear interrupt status flag
 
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
 for (int16_t i=-1;i<=ms/20;i++) {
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
 T2CLKCONbits.CS = 5; // MFINTOSC
#ifdef OSC16MHZ
 T2CONbits.CKPS = 6; // divide by 16: 500,000Hz/50/16 = 625
#else // OSC16MHZ
 T2CONbits.CKPS = 6; // divide by 16: 500,000Hz/50/16 = 625
#endif // OSC16MHZ
 T2PR = (uint8_t) (625/4); // 155
 T2CONbits.ON = 1;

 PWM3CON = 0;
 PWM4CON = 0;
 //PWM3CONbits.POL = 0;
 //PWM4CONbits.POL = 0;
 CCPTMRS2bits.P3TSEL = 0; // use TMR2
 CCPTMRS2bits.P4TSEL = 0; // use TMR2
 set_lr_pwm(128,128);

 TMR2IF = 0;
 while (!TMR2IF)
	 ; // wait for 1 full cycle, then enable PWM3.
 PWM3CONbits.EN = 1;
 PWM4CONbits.EN = 1;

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

 // setup RB0/PWM11 to output for a servo/ESC for the weapon motor
 // 20ms period
 // 1ms-2ms duty cycle

 ANSB0 = 0;
 RB0PPS = 0x1f; // PWM11
 WPUB0 = 0;
 //PIN_OUT3 = PWR_DEFAULT; // turn on/off power
 TRISB0 = 0; // always drive

#ifdef OSC16MHZ
 PWM11CLKCON = 0x50; // CS=Fosc (16MHz), prescaler 32:1
#else // OSC16MHZ
 PWM11CLKCON = 0x60; // CS=Fosc (32MHz), prescaler 64:1
#endif // OSC16MHZ
 PWM11PR = 9999; // 20ms
 PWM11PH = 0; // zero phase offset
 PWM11CON = 0; // clear control register

 set_weapon_pwm(0);
 //PWM11DC = 750; // 1.5ms
 //PWM11LDCONbits.LDA = 1; // load PR, DC, PH registers

 PWM11CONbits.EN = 1; // Enable PWM.

 // setup CCP1 to receive the PPM signal from the receiver
 CCP1_Capture_Init();

 // setup I2C
 I2C_Init();

 
 PIN_LED = 0;

 // wait 1s
 for (uint16_t i=0;i<1*50;i++) {
	 while (TMR2IF==0)
		 ;
	 TMR2IF=0;
 	PIN_LED = i&1;
 }

 // Initialize 9-axis accel/gyro/compass
 i2c_read(I2C_DEV_GYRO,0);  // should return 0xEA
 i2c_write(I2C_DEV_GYRO, 0x06, 0x80); // full device reset
 // wait 50-100ms;
 for (uint16_t i=0;i<5;i++) {
	 while (TMR2IF==0)
		 ;
	 TMR2IF=0;
 }
 i2c_write(I2C_DEV_GYRO, 0x06, 0x01); // clear SLEEP bit, and select PLL
 for (uint16_t i=0;i<1;i++) { // 10ms delay
	 while (TMR2IF==0)
		 ;
	 TMR2IF=0;
 }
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
 for (uint16_t i=0;i<1;i++) { // 10ms delay
	 while (TMR2IF==0)
		 ;
	 TMR2IF=0;
 }

 i2c_read(I2C_DEV_MAG, 0x01); // should return 0x09
 i2c_write(I2C_DEV_MAG, 0x31, 0x08); // continuous measurement mode 4 (100Hz)

 TMR2IF=0;
 while (TMR2IF==0)
	 ;
 TMR2IF=0;
 set_lr_pwm(128,128);
 	// wait in the centered position for 10s (10*50hz)
 PIN_LED = 1; // on
 for (uint16_t i=0;i<4*50;i++) {
	 while (TMR2IF==0)
		 ;
	 TMR2IF=0;
 	 set_lr_pwm(128,128);
	 set_weapon_pwm((i/50)*(128/10)); // move every second to a new position
 }
 set_lr_pwm(64,64);
 PIN_LED = 0; // off
 for (uint16_t i=0;i<1*50;i++) {
	 while (TMR2IF==0)
		 ;
	 TMR2IF=0;
 	 set_lr_pwm(127,127);
	 //set_weapon_pwm(64);
	 set_weapon_pwm((i/50)*(128/10)); // move every second to a new position
 }

 uint8_t cntr=0;
 uint8_t pos=0;
 while (1) {
	 if (TMR2IF==1) {
		 cntr++;
		 TMR2IF = 0; // clear ISR
		 //for (int i=0;i<1000;i++)
			 //;
 		//set_lr_pwm(cntr,128);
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
				set_weapon_pwm((int16_t)cntr*2-(int16_t) 128);
			else
				set_weapon_pwm(((int16_t)255-cntr)*2-(int16_t) 128);
		} 
		if (0) {
			set_weapon_pwm((PPM_us[CH_FWDREV])/4); // use the first joystick to control the SG90 servo
		}
		//pos += (PIN_LED = i2c_read(I2C_DEV_GYRO,0));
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
		//set_weapon_pwm(compass_avg/2);

			// ************************
			// get the desired rotary joystick angle
			// ************************
		rot_angle = fast_atan2_deg(PPM_us[CH_ROT2],PPM_us[CH_ROT1]);
			// get the difference
		int16_t diff = rot_angle - compass_avg - rotary_offset;
		if (diff < -180) diff+=360;
		if (diff > 180) diff-=360;
		//set_weapon_pwm(rot_angle);
		//set_weapon_pwm(PPM_us[CH_ROT1]/10);
		//set_weapon_pwm(PPM_us[CH_ROT2]/10);
		//set_weapon_pwm(128);
		set_weapon_pwm(PPM_us[CH_LEFTRIGHT]/4);
	
		//set_weapon_pwm(diff); // have servo show steering direction and amplitude.
		//if (diff > 90) diff=90;
		//if (diff < -90) diff=-90;
		if (abs(diff)<10) diff = 0; // no steering below 10degrees off
		else if (diff < -45) diff = -90;
		else if (diff < 0) diff = -45;
		else if (diff > 45) diff = 90;
		else if (diff > 0) diff = 45;
		
			// The switch WILL be disabled initially when the FLYSKY radio turns on (firmware requirement)
		if (PPM_us[CH_EN_ROT] < -250) { // rotary controller disabled => use LEFT/RIGHT joystick for steering
			set_lr_pwm((-PPM_us[CH_FWDREV]+PPM_us[CH_LEFTRIGHT]/2)/4+128,(-PPM_us[CH_FWDREV]-PPM_us[CH_LEFTRIGHT]/2)/4+128);
			rotary_offset += diff;
			if (rotary_offset > 180) rotary_offset -= 360;
			if (rotary_offset < -180) rotary_offset += 360;
		//} else if (PPM_us[CH_EN_ROT] > 250) { // rotary controller enabled with compass => ignore LEFT/RIGHT joystick
		// Neal, todo, fixme: add code for using the compass here!!!
		} else { // rotary controller enabled without compass => ignore LEFT/RIGHT joystick
			set_lr_pwm((-PPM_us[CH_FWDREV]+diff*2)/4+128,(-PPM_us[CH_FWDREV]-diff*2)/4+128);
		}

		//set_weapon_pwm(cntr-(int16_t) 128);
 		//set_lr_pwm(cntr,255-cntr);
 		//set_lr_pwm(cntr/4+128-32,255-(cntr/4+128-32));
	 }
	 PIN_LED = ((cntr >> 4)&1); // blink the LED several times a second
	 //PIN_LED = ((rot_angle < 0) ? 1 : 0) ^ (abs(rot_angle)<90 ? 1 : 0); // show which magnetic quadrant
	 //PIN_LED = ((compass_avg < 0) ? 1 : 0) ^ (abs(compass_avg)<90 ? 1 : 0); // show which magnetic quadrant


 	 //if (((cntr>>5)&1) == 0)
 		//set_lr_pwm(0,0);
	 //else
 		//set_lr_pwm(255,255);
 }
}

int main(void)
{
	// ***************
	// setup cpu clock to 32Mhz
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

	// ***************
	// setup IO pins
	// ***************
	
OPTION_REGbits.nWPUEN = 0; // enable global Weak Pull Ups by individual WPUx# registers
	
 	// ICSPCLK/DAT RB6/RB7
	// These are also shared by buttons, so don't drive them.
LATB6 = 0;
LATB7 = 0;
TRIS_NEO = 1;
TRISB7 = 1;
WPUB6 = 1;
WPUB7 = 1;
	
	// LED
ANSC5 = 0;
TRISC5 = 0; // always drive
PIN_LED = 1; // turn on the LED
RC5PPS = 0;
WPUC5 = 0;

run_rc_car();

	// ENC_A,ENC_B as inputs from the AB encoder
ANSA2 = 0;
TRISA2 = 1; // always an input
RA2PPS = 0;
WPUA2 = 1; // pullup on board also

ANSA3 = 0;
TRISA3 = 1; // always an input
RA3PPS = 0;
WPUA3 = 1; // pullup on board also

	// OUT[0:3] to enable power to LED/BUTTON connectors
ANSB0 = 0;
TRISB0 = 0; // always drive
PIN_OUT0 = PWR_DEFAULT; // turn on/off power
RB0PPS = 0;
WPUB0 = 0;

ANSB1 = 0;
TRISB1 = 0; // always drive
PIN_OUT1 = PWR_DEFAULT; // turn on/off power
RB1PPS = 0;
WPUB1 = 0;

ANSA0 = 0;
TRISA0 = 0; // always drive
PIN_OUT2 = PWR_DEFAULT; // turn on/off power
RA0PPS = 0;
WPUA0 = 0;

ANSA1 = 0;
TRISA1 = 0; // always drive
PIN_OUT3 = PWR_DEFAULT; // turn on/off power
RA1PPS = 0;
WPUA1 = 0;

//uart_setup(B9600, MHZ32);
uart_setup(B57600, MHZ32);

	// RX input Pin (pin RC3)
ANSC3 = 0;
TRISC3 = 1;
RXPPS = 0x10 | 0x3; // source is pin RC3
WPUC3 = 0;

	// TX output (pin RC1)
//ANSC1 = 0;
LATC1 = 0; // drive 0, because it won't clobber the UART
//TRISC1 = 0;
RC1PPS = 0x24; // TX/CK
WPUC1 = 0;

TRISB7 = 1; // ICSPDAT (can have a jumper to GND)
WPUB7 = 1;
TRIS_NEO = 1; // ICSPCLK/NeoPixel (can have a jumper to GND)
WPUB6 = 1;

enable_AB_decoder();
uint8_t rotary_led;

uint8_t neopixel_index=0xff;
while (1) {
	PIN_LED = (__bit) (position&1);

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

	if (neopixel_count != 0) {
			neopixel_index++;
			if (neopixel_index>=neopixel_count) {
				// send a stop (wait a while)
				for (int16_t i=0;i<1000;i++)
					NOP();
				neopixel_index = 0;
				if (neopixel_pattern==PATTERN_ROTARY)
					rotary_led = neopixel_count-1-(position/(int)(NUM_POS/neopixel_count));
				if (neopixel_pattern==PATTERN_FAST_ROTARY)
					rotary_led = neopixel_count-1-(position%neopixel_count);
				//rotary_led = 3;
				//neopixel_pattern = (neopixel_pattern+1)%PATTERN_WHITE;
					// set the first pixel to black
				if (0) {
					send_neopixel_byte(0x00); // G
					send_neopixel_byte(0x00); // R
					send_neopixel_byte(0x00); // B
				}
			}

			TRIS_NEO = 0; // drive the pin
			//neopixel_count = 12;
			//neopixel_pattern = PATTERN_BLACK+4;
			for (neopixel_index=0;neopixel_index<neopixel_count;neopixel_index++) {
				uint8_t r = neopixel_pattern&0x30;
				uint8_t g = (neopixel_pattern<<2)&0x30;
				uint8_t b = (neopixel_pattern<<4)&0x30;
 //INTCONbits.GIE = 0; // disable all interrupts
				if (neopixel_pattern<=PATTERN_WHITE) {
					send_neopixel_byte(g); // G
					send_neopixel_byte(r); // R
					send_neopixel_byte(b); // B
				} else if (neopixel_pattern>=PATTERN_SINGLE) {
					if ((neopixel_pattern-PATTERN_SINGLE)==neopixel_index) {
						send_neopixel_byte(0x3f); // G
						send_neopixel_byte(0x3f); // R
						send_neopixel_byte(0x3f); // B
				    } else {
						send_neopixel_byte(0); // G
						send_neopixel_byte(0); // R
						send_neopixel_byte(0); // B
					}
				} else if ((neopixel_pattern==PATTERN_ROTARY) || (neopixel_pattern==PATTERN_FAST_ROTARY)) {
					if (rotary_led==neopixel_index) {
						send_neopixel_byte(0x3f); // G
						send_neopixel_byte(0x3f); // R
						send_neopixel_byte(0x3f); // B
				    } else {
						send_neopixel_byte(0); // G
						send_neopixel_byte(0); // R
						send_neopixel_byte(0); // B
					}
				} else {
					switch (neopixel_pattern) {
						case PATTERN_BLACK:
							send_neopixel_byte(0x00); // G
							send_neopixel_byte(0x00); // R
							send_neopixel_byte(0x00); // B
						break;
						case PATTERN_WHITE:
							send_neopixel_byte(0x40); // G
							send_neopixel_byte(0x40); // R
							send_neopixel_byte(0x40); // B
						break;
					}
				}
 //INTCONbits.GIE = 1; // enable all interrupts
 
					// get out of this loop if there are any bytes being received
 				if (!is_uart_read_empty()) {
					neopixel_index = neopixel_count;
				}
			}
	} else {
			TRIS_NEO = 1; // float the pin
	}
 }
}

void send_neopixel_byte(uint8_t val)
{
 INTCONbits.GIE = 0; // disable all interrupts
 for (int8_t i=8;i!=0;i--) {
	if ((val&0x80)==0) {
		PIN_NEO = 1;
		//NOP();
		PIN_NEO = 0;
	} else {
		PIN_NEO = 1;
		NOP();
		NOP();
		NOP();
		NOP();
		//NOP();
		//NOP();
		PIN_NEO = 0;
	}
	val = (uint8_t) (val<<1);
 }
 INTCONbits.GIE = 1; // enable all interrupts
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
		//PIN_LED = RC5^1;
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
				case 'n':
					neopixel_count = uart_value;
					//neopixel_pattern = PATTERN_BLACK+0x10;
					if (neopixel_count == 0) {
						TRIS_NEO = 1;
					} else {
						TRIS_NEO = 0;
						//PIN_NEO = 0;
					}
				break;
				case 'p':
					neopixel_pattern = uart_value;
				break;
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
