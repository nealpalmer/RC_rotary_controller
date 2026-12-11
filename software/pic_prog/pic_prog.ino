// Make sure to edit arduino\avr\variants\leonards\pins_arduino.h and change LED_BUILT_RX and LED_BUILTIN_TX to 13
// And: TXLED0 to PORTD |= 0
// And: TXLED1 to PORTD &= 0xff
// And: RXLED0 to PORTB |= 0
// And: RXLED1 to PORTB &= 0xff
#include <Arduino.h>
#include <EEPROM.h>
#include <FastGPIO.h>
#include "Joystick.h"
#include "PluggableUSB.h"

#undef LED_BUILTIN_RX
#undef LED_BUILTIN_TX
#define LED_BUILTIN_myRX 17
#define LED_BUILTIN_myTX 30

uint8_t prog_pic = 0;  // stop driving upper 2 button outputs

#define BUTTON_COUNT 12
#define IDBUTTON_COUNT 4
#define TOGGLING_BUTTON_COUNT 1 // can be set to 1 or 0
#define ENCODER_LIMIT (600*4)
#define SAMPLES 25 // how many samples to grab to determine value(duration) of bit - 25 seems to work really well

struct {
	uint8_t len;
	uint8_t id; // 4-bits to set upper 4 id_buttons
	uint8_t led_mode[BUTTON_COUNT];
	uint8_t inv[5]; // invert the direction of the 4 analog inputs, and the encoder
	uint8_t pwren;
	uint8_t sb_mid[BUTTON_COUNT];
	uint16_t center[4]; // 512 is usually the center, if set to 0, then centering isn't used
	uint16_t scale[4]; // 512 means 1:1 scaling
} ee;

enum { // list of LED states for smart buttons
	LED_ON_100MS, // on for 100ms when pressed
	LED_NONE
};

uint8_t buttons[BUTTON_COUNT] = {2,3,4,5,6,7,8,9,10,16,14,15};
uint8_t analogin[4] = {A0,A1,A2,A3};

uint8_t led_state[BUTTON_COUNT];
int8_t smartbutton_test=0;
uint8_t responselen_min[BUTTON_COUNT];
uint8_t responselen_max[BUTTON_COUNT];
uint8_t debug = 0;
uint8_t last_count = 0;
uint8_t voltage_enables;

#define PGC 15
#define PGD 14
#define MCLR 9
#define BUFF_ENn 6
#define UART_ENn 2

Joystick_ joystick(
	JOYSTICK_DEFAULT_REPORT_ID, JOYSTICK_TYPE_JOYSTICK,
	BUTTON_COUNT + IDBUTTON_COUNT + TOGGLING_BUTTON_COUNT, 0, 
	true, true, true, // X and Y and Z axis
	true, true, true, // Rx and Ry axis, Rz axis (for higher resolution encoder)
	false, false, // no rudder nor throttle
	false, false, false // no accel, brake, steering
	);

uint8_t data[32];
int previousStates[6];

void ee_read(void);
void ee_update(void);

// *******************************
// Start of USBRename
// *******************************

class USBRename : public PluggableUSBModule {
  public:
    USBRename(void);
    int getInterface(uint8_t* interfaceCount);
    int getDescriptor(USBSetup& setup);
    bool setup(USBSetup& setup);

  private:
	char serial_num[16];
    uint8_t epType[0];
};

static
bool SendControl(u8 d)
{
  return USB_SendControl(0, &d, 1) == 1;
}

// Send a USB descriptor string. The string is stored in PROGMEM as a
// plain ASCII string but is sent out as UTF-16 with the correct 2-byte
// prefix
// taken from Arduino's USBCore.cpp
static bool USB_SendStringDescriptor(const char*string_P, size_t string_len, uint8_t flags) {
        SendControl(2 + string_len * 2);
        SendControl(3);
        bool pgm = flags & TRANSFER_PGM;
        for(size_t i = 0; i < string_len; i++) {
                bool r = SendControl(pgm ? pgm_read_byte(&string_P[i]) : (u8)string_P[i]);
                r &= SendControl(0); // high byte
                if(!r) {
                        return false;
                }
        }
        return true;
}

USBRename::USBRename(void) : PluggableUSBModule(1, 1, epType) 
{
    PluggableUSB().plug(this);
}

int USBRename::getInterface(uint8_t* interfaceCount) {
    return 0;
}

int USBRename::getDescriptor(USBSetup& setup)
{
    if(setup.wValueH != USB_STRING_DESCRIPTOR_TYPE) {
        return 0;
    }

    //if(setup.wValueL == IMANUFACTURER && manufacturer_name) {
        //return USB_SendStringDescriptor(manufacturer_name, strlen(manufacturer_name), 0);
    //} else if (setup.wValueL == IPRODUCT && product_name) {
        //return USB_SendStringDescriptor(product_name, strlen(product_name), 0);
    //} else 
	if (setup.wValueL == ISERIAL) {
		serial_num[0] = 'S';
		serial_num[1] = 'e';
		serial_num[2] = 'r';
		serial_num[3] = 'i';
		serial_num[4] = 'a';
		serial_num[5] = 'l';
		serial_num[6] = '_';
		ee_read();
		serial_num[7] = ee.id + 'A';
		serial_num[8] = 0;
        return USB_SendStringDescriptor(serial_num, strlen(serial_num), 0);
    }

    return 0;
}

bool USBRename::setup(USBSetup& setup)
{
    return false;
}

USBRename dummy = USBRename();

// *******************************
// End of USBRename
// *******************************

void setup() {
  // put your setup code here, to run once:
  Serial.begin(57600); // USB-uart
  Serial1.begin(115200); // RX/TX pins - uart
  pinMode(LED_BUILTIN_myTX, OUTPUT);
  pinMode(LED_BUILTIN_myRX, OUTPUT);
  joystick.begin(false); // auto=false
  joystick.setXAxisRange(0,1023);
  joystick.setYAxisRange(0,1023);
  joystick.setZAxisRange(0,ENCODER_LIMIT-1); // rotary encoder
  joystick.setRxAxisRange(0,1023);
  joystick.setRyAxisRange(0,1023);
  joystick.setRzAxisRange(0,199); // rotary encoder LSB values only (for FRC controller which has a range of -1.00 to 1.00 = 200 values total)
  DynamicHID().prepareOutput(data, sizeof(data));

  ee_read(); // fetch the parameters from the internal eeprom


  for (uint8_t btn=0;btn<BUTTON_COUNT;btn++) {
	pinMode(buttons[btn],INPUT_PULLUP);
	led_state[btn] = ee.led_mode[btn];
		// set a reasonable value in the eeprom, if it was out of range
	if (led_state[btn]>=LED_NONE) {
		ee.led_mode[btn] = LED_ON_100MS;
		led_state[btn] = LED_ON_100MS;
	}
		// set a reasonable value in the eeprom
	if ((ee.sb_mid[btn]<3) || (ee.sb_mid[btn]>=SAMPLES-2)) {
			// the expected response lengths vary by pin (arduino library speeds)
		ee.sb_mid[btn] = ((((0xe65 >> btn)&1)==0) ? 7 : 11);
	}
  }
  for (uint8_t i=0;i<4;i++) {
	pinMode(analogin[i],INPUT_PULLUP);
  }

	// Set the Green connector's power enables
  Serial1.write('v');
  Serial1.println(voltage_enables = (ee.pwren&0xf),HEX);

		// set the static ID buttons (this should only have to happen upon startup, but it doesn't cost much here)
  for (uint8_t id_btn=0;id_btn<IDBUTTON_COUNT;id_btn++) {
	joystick.setButton(id_btn+BUTTON_COUNT, (ee.id>>id_btn)&1);
  }

  ee_update();
}

int16_t encoder = 0; // accumulator for PIC UART data
int8_t uart_value=0; // accumulator for UART data
int32_t uart_value32=0; // accumulator for UART data
char uart_command;

char txled = 0;
char rxled = 0;

uint32_t time_last_debug_print;

long readVcc() {
  // Read 1.1V reference against AVcc
  ADMUX = (_BV(REFS0) | _BV(MUX4) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1));
  
  delay(2); // Wait for Vref to settle
  ADCSRA |= _BV(ADSC); // Start conversion
  while (bit_is_set(ADCSRA, ADSC)); // Measuring

  uint8_t low  = ADCL; // must read ADCL first - it then locks ADCH
  uint8_t high = ADCH;

  long result = (high << 8) | low;

  // Calculate Vcc (in mV); 1125300 = 1100 * 1023 (with optional fine-tuning multiplier)
  result = 1125300L / result; 
  return result; // Vcc in millivolts
}

uint16_t adjust_1v_4v_vcc(uint16_t adc,long vcc_mv,uint8_t index)
{
 // joystick centered at 2.5V
 // adjust for VCC variation: adc * 5000 / vcc_mv (should have an accurate voltage measurement now)
 // Adjust for 1V min and 4V max: adjusted - 512

 long retval =  ( (((long) adc) * (2560*2) / vcc_mv - ee.center[index]) * 512 / ee.scale[index] + 512 );
 if (retval < 0) retval = 0;
 if (retval > 1023) retval = 1023;
 return retval;
}


  // *******************************************
  // put your main code here, to run repeatedly:
  // *******************************************
void loop() {
	digitalWrite(LED_BUILTIN_myTX, txled); // mostly override other libraries's driving of the LED
	digitalWrite(LED_BUILTIN_myRX, (millis()>>8)&1);

		// toggle one of the virtual buttons so that you can see it is updating in any joystick gui.
		// Should press about 4x/second.  Or about 8 changes/second (important for detecting that the joystick isn't connected to FRC robot anymore).
	if (TOGGLING_BUTTON_COUNT>0)
		joystick.setButton(BUTTON_COUNT + IDBUTTON_COUNT, ((millis()>>7)&1) ^ 1); // make the upper joystick input toggle

	txled = 1;
	
		// **************************
		// count down the number of iterations for the smartbutton_test (set to 100)
		// take the average of the min and max responselengths as the mid point to detect short vs long.
		// **************************
	smartbutton_test--;
	if (smartbutton_test==0) {
		for (uint8_t btn=0;btn<BUTTON_COUNT;btn++) {
	Serial.print(led_state[btn]);
	Serial.print(", ");
			Serial.print(responselen_min[btn]);
			Serial.print(" to ");
			Serial.print(responselen_max[btn]);
			if ((responselen_min[btn]>0) && (responselen_max[btn]>responselen_min[btn]+4)) {
				ee.sb_mid[btn] = (responselen_min[btn]+responselen_max[btn])/2; // average of min&max
				Serial.print(" -> ");
				Serial.print(ee.sb_mid[btn]);
				ee_update();
			} else {
				Serial.print(" (EE ");
				Serial.print(ee.sb_mid[btn]);
				Serial.print(")");
			}
			Serial.println(' ');
		}
	} else if (smartbutton_test<=0) {
		smartbutton_test = 0;
	}

	// 6.1mm 0x3ff
	// 5.0mm 0x3e0
	// 4.0mm 0x350
	// 3.0mm 0x204
	// 2.0mm 0x92
	// 1.0mm 0x2e
	// 0.0mm 0xe
	
		// *************************
		// receive the encoder update from the PIC
		// *************************
	while (Serial1.available()>0) {
		char ch = Serial1.read();
		//Serial.write(ch); // echo it to the PC for debug purposes
		if ((ch>='0') && (ch<='9'))
			encoder = (encoder<<4) + ch-'0';
		if ((ch>='A') && (ch<='F'))
			encoder = (encoder<<4) + ch-'A'+10;
		if (ch=='\n') {
			//Serial.println(encoder);
			joystick.setZAxis(ee.inv[4] ? (ENCODER_LIMIT-1 - encoder) : encoder);
			joystick.setRzAxis((ee.inv[4] ? (ENCODER_LIMIT-1 - encoder) : encoder)%200);
			encoder = 0;
		}
		encoder %= ENCODER_LIMIT;
	}

	//Serial1.write('\n');  // send a stream of bytes to the PIC
	//Serial.write('x');
		// *************************
		// Process UART data from the host PC
		// *************************
			// *************************
			// First character is the command.
			// Remainder of the line is a hex number followed by '\n'.
			// *************************
	while (Serial.available()>0) {
		char ch = Serial.read();
		//Serial.write(ch);
		if ((ch>='0') && (ch<='9')) {
			uart_value = (uart_value<<4) + ch-'0';
			uart_value32 = (uart_value32<<4) + ch-'0';
		} else if ((ch>='A') && (ch<='F')) {
			uart_value = (uart_value<<4) + ch-'A'+10;
			uart_value32 = (uart_value32<<4) + ch-'A'+10;
		} else if ((ch>='a') && (ch<='f')) {
			uart_value = (uart_value<<4) + ch-'a'+10;
			uart_value32 = (uart_value32<<4) + ch-'a'+10;
		} else if (ch=='\n') {
			char led;
			switch (uart_command) {
				case 'z':
					Serial.println("UsbJoy");
					break;
				case '.': { // set senter of joystick
					long vcc_mv = readVcc();
					ee.scale[uart_value] = 512;
					ee.center[uart_value] = 512; // have to adjust the center before calculating a new center
					ee.center[uart_value] = adjust_1v_4v_vcc(analogRead(analogin[uart_value]),vcc_mv,uart_value);

					Serial.println("Move joystick axis to limits for 2s.");
					uint16_t min_val = 1023;
					uint16_t max_val = 0;
						// find min/max values over 2 seconds
					for (int i=0;i<2000;i++) {
						vcc_mv = readVcc();
						uint16_t val = adjust_1v_4v_vcc(analogRead(analogin[uart_value]),vcc_mv,uart_value);
						if (val < min_val) min_val = val;
						if (val > max_val) max_val = val;
						delay(1);
					}
					max_val -= 512;
					min_val = 512 - min_val;
					if (max_val < min_val)
						max_val = min_val;
					ee.scale[uart_value] = max_val;
					ee_update();
					Serial.println("Done");
					break;
					}
				case '?': // clear centering to 512 and disable scaling
					ee.center[uart_value] = 512;
					ee.scale[uart_value] = 0;
					ee_update();
					break;
				case 'm':
				case 'l': // set the desired smart-led LED setting "lX#" X=which led, #=led pattern
					led = (uart_value>>4)&0xf;
					if ((led < BUTTON_COUNT) && ((uart_value&0xf)<LED_NONE))
						led_state[led] = (uart_value&0xf);
					if (uart_command=='m') {
						ee.led_mode[led] = led_state[led];
						ee_update();
						//Serial.println("Saved");
					}
					break;
				case 'i': // Invert joystick axis
					if (uart_value>4)
						break;
					ee.inv[uart_value] = (1^ee.inv[uart_value])&1;
					ee_update(); // save the new value to the EEPROM
					break;
				case 'u': // set iD of this USB device using buttons 12-15
					ee.id = (uart_value&0xf);
					ee_update(); // save the new value to the EEPROM
					for (uint8_t id_btn=0;id_btn<IDBUTTON_COUNT;id_btn++) {
						joystick.setButton(id_btn+BUTTON_COUNT, (ee.id>>id_btn)&1);
					}
					break;
				case 'V':
					ee.pwren = (uart_value & 0xf);
					ee_update();
					// no break, continue on to 'v'
				case 'v':
					voltage_enables = (uart_value&0xf);
					Serial1.print('v');
					Serial1.println(voltage_enables,HEX); // send the voltage enables to the PIC
					break;
				case 'g':
					debug = !debug;
					for (uint8_t btn=0;btn<BUTTON_COUNT;btn++) {
						Serial.print(btn);
						Serial.print(":");
						Serial.println(led_state[btn]);
					}
					break;
				case 's':
					smartbutton_test = 100;
					for (uint8_t i=0;i<BUTTON_COUNT;i++) {
						responselen_min[i] = 0xff;
						responselen_max[i] = 0;
					}
					break;
				case 'q':
					prog_pic = uart_value;
					switch (uart_value) {
						case 0: // go back to normal operation
							//pinMode(MCLR,INPUT_PULLUP);
								// driving MCLRn high must be done before driving BUFF_ENn=0
							pinMode(MCLR,OUTPUT);
							digitalWrite(MCLR, 1); // Drive MCLRn high

								// tri-state PGC & PGD before enabling BUFF_ENn
							pinMode(PGC,INPUT_PULLUP);
							pinMode(PGD,INPUT_PULLUP);
							pinMode(BUFF_ENn,OUTPUT);
							digitalWrite(BUFF_ENn, 0); // Enable IBUS/PPM buffers
							pinMode(UART_ENn,OUTPUT);
							digitalWrite(UART_ENn, 1); // Disable UART buffers
							break;
						case 1: // start programming operation
							pinMode(BUFF_ENn,OUTPUT);
							digitalWrite(BUFF_ENn, 1); // Disable IBUS buffers
							pinMode(UART_ENn,OUTPUT);
							digitalWrite(UART_ENn, 1); // Disable UART buffers
							pinMode(PGC,OUTPUT);
							digitalWrite(PGC, 0); // Drive PGC low
							pinMode(MCLR,OUTPUT);
							digitalWrite(MCLR, 0); // Drive MCLRn low
							break;
					}
					break;
				case 'r': { // LSB first
						// "r#", #=hex number of bits to read back (1 to 16)
						// response: "r#" hex value read
					uint16_t val=0;
					Serial.print("r");
					pinMode(PGC,OUTPUT);
					digitalWrite(PGC, 0);
					pinMode(PGD,INPUT_PULLUP);
						// shift in the bits LSB first
					for (int index=0;index<uart_value;index++) {
						digitalWrite(PGC, 1);
						digitalWrite(PGC, 0);
						val |= ((digitalRead(PGD)&1) << index);
					}
					Serial.println(val,HEX);
					break;
				}
				case 'R': { // MSB first
						// "r#", #=hex number of bits to read back (1 to 16)
						// response: "r#" hex value read
					uint16_t val=0;
					Serial.print("r");
					pinMode(PGC,OUTPUT);
					digitalWrite(PGC, 0);
					pinMode(PGD,INPUT_PULLUP);
						// shift in the bits LSB first
					for (int index=uart_value-1;index>=0;index--) {
						digitalWrite(PGC, 1);
						digitalWrite(PGC, 0);
						val |= ((digitalRead(PGD)&1) << index);
					}
					Serial.println(val,HEX);
					break;
				}
				case 'w': // send LSB first
						// "w#val16", #=hex number of bits to transfer (1 to 16), val16=16-bit hex number to write
					pinMode(PGC,OUTPUT);
					pinMode(PGD,OUTPUT);
					digitalWrite(PGC, 0);
						// shift out the bits LSB first
					for (int index=0;index<(uart_value32>>16);index++) {
						digitalWrite(PGD,(uart_value32>>index)&1);
						digitalWrite(PGC, 1);
						digitalWrite(PGC, 0);
					}
					pinMode(PGD,INPUT_PULLUP);
					break;
				case 'W': // send MSB first
						// "w#val16", #=hex number of bits to transfer (1 to 16), val16=16-bit hex number to write
					pinMode(PGC,OUTPUT);
					pinMode(PGD,OUTPUT);
					digitalWrite(PGC, 0);
						// shift out the bits MSB first
					for (int index=(uart_value32>>16)-1;index>=0;index--) {
						digitalWrite(PGD,(uart_value32>>index)&1);
						digitalWrite(PGC, 1);
						digitalWrite(PGC, 0);
					}
					pinMode(PGD,INPUT_PULLUP);
					break;
				case '-':
					ee_update(); // save the new value to the EEPROM
					break;
				case '+':
					ee_update(); // save the new value to the EEPROM
					break;
				case '/':
					ee_update(); // save the new value to the EEPROM
					break;
				case 'h':
				default:
					Serial.println("https://github.com/nealpalmer/UsbJoy");
					Serial.println("commands:");
					Serial.println("'lX#'=set smart-led X (volatile) #={off,on,100ms,on pressed,flashing,sin(),flashing pressed,toggle_ON,toggle_FLASH,toggle_OFF}");
					Serial.println("'mX#'=set smart-led X to EEPROM #={0=off,1=on,2=100ms,3=on pressed,4=flashing,5=sin(),6=flashing pressed,7=toggle_ON,8=toggle_FLASH,9=toggle_OFF}");
					Serial.println("'v#'=Set Volage Enables (green conn) voltatile");
					Serial.println("'V#'=Set Volage Enables (green conn) EEPROM");
					Serial.println("'u#'=Set Button 12-15 constant Unique-ID pattern EEPROM");
					Serial.println("'iQ'=invert joystick 'Q' axis {X,Y,Rx,Ry,Rotary} EEPROM");
					Serial.println("'s'=detect and save smartbutton response len EEPROM (use if a smartbutton has button issues)");
					Serial.println("'/#'=linearize_pots - #=hex enables");
					Serial.println("'-#'=is dumb button - #=button num EEPROM");
					Serial.println("'+#'=is smart button - #=button num EEPROM");
					Serial.print("'.#'=center 2.5V joystick {");
					for (int i=0;i<4;i++) {
						Serial.print(ee.center[i]); Serial.print(",");
						Serial.print(ee.scale[i]); Serial.print(", ");
					} Serial.println("}");
					Serial.println("'?#'=clear center 2.5V joystick values");
					Serial.println("'g'=Debug Data");
					//Serial.println("'q'=PIC program assert MCLRn (J8)");
					//Serial.println("'w'=PIC program write Data");
					//Serial.println("'r'=PIC program read Data");
			}
			uart_value = 0;
			uart_value32 = 0;
			uart_command = 0;
		} else {
			uart_command = ch;
		}
	}


	joystick.sendState();
	digitalWrite(LED_BUILTIN_myTX, txled);
}

void ee_read(void)
{
 for (int i=0;i<sizeof(ee);i++)
	((uint8_t*)(&ee))[i] = EEPROM.read(i);
}

void ee_update(void)
{
 ee.len = sizeof(ee);
 for (int i=0;i<sizeof(ee);i++) {
		// only write when the value has changed
	if ( ((uint8_t*)(&ee))[i] != EEPROM.read(i))
		EEPROM.write(i, ((uint8_t*)(&ee))[i]);
 }
}
