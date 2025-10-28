/*
 * File:   lcd utilities.cpp
 *
 */
#undef __ARM_FP

#include "mbed.h"
#include "lcd.h"	// Include file is located in the project directory

#define DISPLAY_LCD_MASK 0x00000F00 //PORT A1: PA_15 : PA_8, 4-bit mode, using PA_11 : PA_8
#define DISPLAY_LCD_RESET 0x00000000

PortOut lcdPort(PortA, DISPLAY_LCD_MASK);
DigitalOut LCD_RS(PA_14);   //  Register Select on LC
DigitalOut LCD_EN(PA_12);   //  Enable on LCD controller
DigitalOut LCD_WR(PA_13);   //  Write on LCD controller

void lcd_strobe(void);

//--- Function for writing a command byte to the LCD in 4 bit mode -------------

void lcd_write_cmd(unsigned char cmd)
{
    unsigned char temp2;
    int tempLCDPort = 0;

    LCD_RS = 0;					// Select LCD for command mode
    wait_us(1000);				// Increased delay to 1000us = 1ms
    temp2 = cmd;
    temp2 = temp2 >> 4;			// Output upper 4 bits, by shifting out lower 4 bits
    temp2 = temp2 & 0x0F;
                        		// Output to PORTD which is connected to LCD
    tempLCDPort = (int) temp2;
    tempLCDPort =  tempLCDPort << 8;
    tempLCDPort = tempLCDPort & 0x00000F00;
    lcdPort = tempLCDPort;


    wait_us(1000);			// 1ms delay before strobe
    lcd_strobe();
    
	wait_us(1000);			// 1ms delay after strobe

    temp2 = cmd;				// Re-initialise temp2 
    temp2 = temp2 & 0x0F;		// Mask out upper 4 bits
    
    tempLCDPort = (int) temp2;
    tempLCDPort =  tempLCDPort << 8;
    tempLCDPort = tempLCDPort & 0x00000F00;
    lcdPort = tempLCDPort;

    wait_us(1000);			// 1ms delay before strobe
    lcd_strobe();
    wait_us(1000);			// 1ms delay after strobe

}

//---- Function to write a character data to the LCD ---------------------------

void lcd_write_data(char data)
{
  	char temp1;
    int tempLCDPort = 0;

    LCD_RS = 1;					// Select LCD for data mode
    wait_us(1000);				// 1ms delay

    temp1 = data;
    temp1 = temp1 >> 4;
    temp1 = temp1 & 0x0F;

    tempLCDPort = (int) temp1;
    tempLCDPort =  tempLCDPort << 8;
    tempLCDPort = tempLCDPort & 0x00000F00;
    lcdPort = tempLCDPort;

	wait_us(1000); 
   	LCD_RS = 1;
    wait_us(1000);			// 1ms delay before strobe

    lcd_strobe();
    wait_us(1000);           // 1ms delay after strobe

    temp1 = data;
    temp1 = temp1 & 0x0F;
    tempLCDPort = (int) temp1;  
    tempLCDPort =  tempLCDPort << 8;
    tempLCDPort = tempLCDPort & 0x00000F00;
    lcdPort = tempLCDPort;

    wait_us(1000);
	LCD_RS = 1;
    wait_us(1000); 			// 1ms delay before strobe

    lcd_strobe();	
    wait_us(1000);           // 1ms delay after strobe
}


//-- Function to generate the strobe signal for command and character----------

void lcd_strobe(void)			// Generate the E pulse
{
    LCD_EN = 1;					// E = 1
    wait_us(1000);			// 1ms delay for LCD_EN to settle
    LCD_EN = 0;					// E = 0
    wait_us(1000);			// 1ms delay for LCD_EN to settle
}


//---- Function to initialise LCD module ----------------------------------------

void lcd_init(void)
{
    lcdPort = DISPLAY_LCD_RESET;				// lcd port (portA, PA8 - PA15) is connected to LCD data pin
    LCD_EN = 0;
    LCD_RS = 0;					// Select LCD for command mode
    LCD_WR = 0;					// Select LCD for write mode
   
    // Delay a total of 1 s for LCD module to
	// finish its own internal initialisation

    thread_sleep_for(50);  // Increased from 10 to 50 ms

    lcd_write_cmd(0x33);
    lcd_write_cmd(0x32);
      
    lcd_write_cmd(0x28);		// 4-bit interface, 2 lines, 5x7 dots
   
    lcd_write_cmd(0x0E);		// Display ON, cursor ON, blink OFF
   
    lcd_write_cmd(0x06);		// Increment cursor, no display shift
   
    lcd_write_cmd(0x01);		// Clear display
 
    thread_sleep_for(10);			// Increased from 2 to 10 ms delay
}

void lcd_Clear(void)
{
    lcd_write_cmd(0x01);		// Clear Display instruction
    thread_sleep_for(10);			// Increased from 2 to 10 ms delay
}