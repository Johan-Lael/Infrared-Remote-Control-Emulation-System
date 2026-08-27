//Johan Lael KAPNANG KETCHEUZEU
//Term Project

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include "tm4c123gh6pm.h"
#include "clock.h"
#include "wait.h"
#include "uart0.h"

//Defines
#define LEADING_MIN 530000
#define LEADING_MAX 550000
#define ZERO_MIN 40000
#define ZERO_MAX 50000
#define ONE_MIN 80000
#define ONE_MAX 100000

#define TX_OFF  0
#define TX_LEADING_ON  1
#define TX_LEADING_OFF 2
#define TX_BIT_ON 3
#define TX_BIT_OFF  4
#define TX_TAIL  5

//Variables and flags
uint32_t RemoteCommands[16];

volatile bool receiving = false;
//volatile bool transmitting = false;
volatile uint8_t currentIndex = 0;

volatile uint32_t rcvData = 0;
volatile uint8_t rcvBitCount = 0;

volatile uint32_t lastEdgeTime = 0;
volatile bool firstEdgeDetect = true;

volatile uint8_t txState = TX_OFF;
volatile uint32_t txData = 0;
volatile int txBitIndex = 0;


void GPIO_PORTC_ISR(void)
{
    if(GPIO_PORTC_MIS_R & 0x40)
    {
        GPIO_PORTC_ICR_R = 0x40;

        if(receiving){

            uint32_t elapsed = TIMER1_TAV_R;
            TIMER1_TAV_R = 0;   // reset for next measurement

            // -------- IGNORE FIRST EDGE --------
            if(firstEdgeDetect)
            {
                firstEdgeDetect = false;
                return;
            }

            // ---------- LEADING DETECTION ----------
            if(rcvBitCount == 0)
            {
                if(elapsed > LEADING_MIN && elapsed < LEADING_MAX)
                {
                    // Valid leader detected
                    rcvBitCount = 1;
                    rcvData = 0;
                }else{

                    // invalid leader
                    rcvBitCount = 0;
                    return;
                }
            }

            // ---------- DATA BITS ----------
            else if(rcvBitCount <= 32)
            {
                if(elapsed > ZERO_MIN && elapsed < ZERO_MAX)
                {
                    // Logic 0
                    rcvData <<= 1;                  // add 0 at the LSB
                }
                else if(elapsed > ONE_MIN && elapsed < ONE_MAX)
                {
                    // Logic 1
                    rcvData = (rcvData << 1) | 1;   // add 1 at the LSB
                }

                rcvBitCount++;

                // ---------- DONE ----------
                if(rcvBitCount > 32)
                {
                    RemoteCommands[currentIndex] = rcvData;
                    receiving = false;
                    firstEdgeDetect = true;               // reset for next recv
                    TIMER1_CTL_R &= ~TIMER_CTL_TAEN;
                    TIMER1_TAV_R = 0;

                    putsUart0("Recorded!\n\r");

                    //Print signal in HEX on the terminal
                    char hexStr[9];  // 8 chars + null
                    uint32ToASCIIString(rcvData, hexStr);

                    putsUart0("Signal Stored: 0x");
                    putsUart0(hexStr);
                    putsUart0("\n\r\n\r");
                }
            }
        }
    }
}

void TIMER2_ISR(void)
{
    TIMER2_ICR_R |= 0x1;                                 // clear interrupt

    // ---------- LEADING OFF (4.5ms) ----------
    if(txState == TX_LEADING_OFF)
    {
        GPIO_PORTB_DEN_R &= ~0x40;
        TIMER0_CTL_R &= ~TIMER_CTL_TAEN;                 // carrier OFF

        //TIMER2_CTL_R &= ~TIMER_CTL_TAEN;               ??
        TIMER2_TAILR_R = 180000-1;
        //TIMER2_TAV_R = 360000-1;
        //TIMER2_CTL_R |= TIMER_CTL_TAEN;

        txBitIndex = 0;
        txState = TX_BIT_ON;
    }

    // ---------- BIT ON (560us carrier) ----------
    else if(txState == TX_BIT_ON)
    {
        GPIO_PORTB_DEN_R |= 0x40;                        //Re-enable PB6
        TIMER0_CTL_R |= TIMER_CTL_TAEN;                  // carrier ON

        //TIMER2_CTL_R &= ~TIMER_CTL_TAEN;               ??
        TIMER2_TAILR_R = 22400-1;
        //TIMER2_TAV_R = 360000-1;
        //TIMER2_CTL_R |= TIMER_CTL_TAEN;

        txState = TX_BIT_OFF;
    }

    // ---------- BIT OFF (data dependent) ----------
    else if(txState == TX_BIT_OFF)
    {
        GPIO_PORTB_DEN_R &= ~0x40;
        TIMER0_CTL_R &= ~TIMER_CTL_TAEN;                 // carrier OFF

        uint8_t bit = (txData >> (31 - txBitIndex)) & 1;

        if(bit){

            //TIMER2_CTL_R &= ~TIMER_CTL_TAEN;               ??
            TIMER2_TAILR_R = 67600-1;          // logic 1
            //TIMER2_TAV_R = 360000-1;
            //TIMER2_CTL_R |= TIMER_CTL_TAEN;
        }
        else{

            //TIMER2_CTL_R &= ~TIMER_CTL_TAEN;               ??
            TIMER2_TAILR_R = 22400-1;           // logic 0
            //TIMER2_TAV_R = 360000-1;
            //TIMER2_CTL_R |= TIMER_CTL_TAEN;
        }

        txBitIndex++;

        if(txBitIndex >= 32)
            txState = TX_TAIL;
        else
            txState = TX_BIT_ON;
    }

    // ---------- FINAL TAIL (560us ON) ----------
    else if(txState == TX_TAIL)
    {
        GPIO_PORTB_DEN_R |= 0x40;                        //Re-enable PB6
        TIMER0_CTL_R |= TIMER_CTL_TAEN;                  // carrier ON

        //TIMER2_CTL_R &= ~TIMER_CTL_TAEN;               ??
        TIMER2_TAILR_R = 22400-1;
        //TIMER2_TAV_R = 360000-1;
        //TIMER2_CTL_R |= TIMER_CTL_TAEN;

        txState = TX_OFF;
        //transmitting = false;

        putsUart0("Transmitted!\n\r\n\r");
    }

    // ---------- TIMER 2 OFF ----------
    else
    {
        TIMER2_CTL_R &= ~TIMER_CTL_TAEN;                 // stop timer
        GPIO_PORTB_DEN_R &= ~0x40;
        TIMER0_CTL_R &= ~TIMER_CTL_TAEN;                 // carrier OFF
    }
}


/**
 * main.c
 */
int main(void)
{

    //Initializing system clock
    initSystemClockTo40Mhz();

    // initialize Uart0
    initUart0();

    //Enabling Clocks to GPIO Ports and GPTM Timers
    SYSCTL_RCGCGPIO_R |= SYSCTL_RCGCGPIO_R1 | SYSCTL_RCGCGPIO_R2;    //Enabling bit mask SYSCTL_RCGCGPIO_R1 and SYSCTL_RCGCGPIO_R2 for Port B and C to run
    SYSCTL_RCGCTIMER_R |= SYSCTL_RCGCTIMER_R0 | SYSCTL_RCGCTIMER_R1 | SYSCTL_RCGCTIMER_R2;  //ORing with 0x07 to initialize timer 0, 1, 2
    _delay_cycles(5);


    //Setting up the GPIO pins
    GPIO_PORTC_DIR_R &= ~0x40;                  // Clearing bit 6 so that  PC6 is set to input
    GPIO_PORTB_DIR_R |= 0x40;                   // Setting bit 6 so that PB6 is set to output

    //GPIO_PORTB_DR2R_R |= ????
    GPIO_PORTB_AFSEL_R |= 0x40;
    GPIO_PORTB_PCTL_R &= ~0x0F000000;
    GPIO_PORTB_PCTL_R |= 0x07000000;

    GPIO_PORTC_DEN_R |= 0x40;                   //Enabling pin PC6
    //GPIO_PORTB_DEN_R |= 0x40;                 //Enabling pin PB6

    //Setting up the GPTM timers (timer 0 set to PWM, timer 1 set normally)
    TIMER0_CTL_R &= ~TIMER_CTL_TAEN;            //Disable the timer before making changes
    TIMER0_CFG_R &= ~0x07;                      //Clearing bit field 2:0 to choose 32 bit timer mode (this is 0 by default)
    TIMER0_CFG_R |= 0x04;                       //Setting bit 2 (0x04) to choose 16 bit mode

    TIMER0_TAMR_R &= ~0x03;
    TIMER0_TAMR_R |= 0x02;                      //Clear bit field 1:0 and set bit 1 to set timer to periodic mode
    TIMER0_TAMR_R |= 0x08;                      //Set bit 3 to enable PWM mode
    TIMER0_TAMR_R &= ~0x10;                     //Clear bit 4 to count down

    TIMER0_TAILR_R = 1053-1;                    //Set the timer to No of clicks for a 38kHz signal, i.e: 40MHz/38kHz = 1053 - 1 ticks
    TIMER0_TAMATCHR_R = 527 - 1;                //For a 50% duty cycle, set the match register to No ticks of period - time high, i.e: 40MHz(1/38kHz)(1/2) => 1053 - 526 -1
                                                //because the signal will go down and that value of time from the TAILR value not from that value to 0.

    //TIMER0_IMR_R |= 0x11;                     //Set bit 1 and bit 4 to enable timer A time out and match interrupt ???
    //TIMER0_CTL_R |= TIMER_CTL_TAEN;           //Re-enable the timer ???

    //Timer 1
    TIMER1_CTL_R &= ~TIMER_CTL_TAEN;            //Disable the timer before making changes
    TIMER1_CFG_R &= ~0x07;                      //Clearing bit field 2:0 to choose 32 bit timer mode (this is 0 by default)
    TIMER1_TAMR_R &= ~0x03;
    TIMER1_TAMR_R |= 0x02;                      //Clear bit field 1:0 and set bit 1 to set timer to periodic mode
    TIMER1_TAMR_R |= 0x10;                      //Set bit 4 to count up

    TIMER1_TAILR_R = 0xFFFFFFFF;                //Set the timer to max value
    //TIMER1_IMR_R |= 0x01;                     //Set bit 1 to enable timer A time out interrupt ???
    //TIMER1_CTL_R |= TIMER_CTL_TAEN;           //Re-enable the timer ???


    //Timer 2
    TIMER2_CTL_R &= ~TIMER_CTL_TAEN;            //Disable the timer before making changes
    TIMER2_CFG_R &= ~0x07;                      //Clearing bit field 2:0 to choose 32 bit timer mode (this is 0 by default)
    TIMER2_TAMR_R &= ~0x03;
    TIMER2_TAMR_R |= 0x02;                      //Clear bit field 1:0 and set bit 1 to set timer to periodic mode
    TIMER2_TAMR_R &= ~0x10;                     //Clear bit 4 to count down

    TIMER2_TAILR_R = 22400-1;                   //Set the timer to No of clicks for a 560us period signal, i.e: 40MHz(560us) = 22400 ticks, 40MHz(1690us) = 67600 ticks,
                                                //                                                              40MHz(9ms) = 360000 ticks, 40MHz(4.5ms) = 180000 ticks
    TIMER2_IMR_R |= 0x01;                       //Set bit 1 to enable timer A time out interrupt
    //TIMER2_CTL_R |= TIMER_CTL_TAEN;           //Re-enable the timer ???


    //Setting up GPIO Interrupts
    GPIO_PORTC_IS_R  &= ~0x40;                  // edge triggered
    GPIO_PORTC_IBE_R &= ~0x40;                  // not both edges
    GPIO_PORTC_IEV_R &= ~0x40;                  // Falling edge
    GPIO_PORTC_ICR_R |= 0x40;                   // clear interrupt
    GPIO_PORTC_IM_R  |= 0x40;                   // arm interrupt

    //Setting the PRIO registers


    //Enabling the interrupts in NVIC
    NVIC_EN0_R |= 0x00A80004;

    //Setting up complete! | Main section:

    //Hard coding On/Off signal
    RemoteCommands[0] = 0x20DF10EF;                 // 0b 00100000 11011111 00010000 11101111

    //initializing user data
    USER_DATA data;

/*  //PWM test
    while(1){
        TIMER0_CTL_R |= TIMER_CTL_TAEN;
        GPIO_PORTB_DEN_R |= 0x40;
        waitMicrosecond(1000000);
        TIMER0_CTL_R &= ~TIMER_CTL_TAEN;
        GPIO_PORTB_DEN_R &= ~0x40;
        waitMicrosecond(1000000);
    }
*/

    while(1)
    {
        if(kbhitUart0())
        {
            getsUart0(&data);
            putsUart0(data.buffer);
            putsUart0("\n\r");

            char *cmd = strtok(data.buffer, " ");
            char *num = strtok(NULL, " ");

            if(cmd && num)
            {
                int idx = atoi(num);

                // ---------- RECV ----------
                if(!(strcmp(cmd, "recv")))
                {
                    if(idx == 0)
                    {
                        putsUart0("Error: User cannot overwrite Remote command 0 (On/Off)\n\r");
                    }
                    else if(idx < 16)
                    {
                        receiving = true;
                        currentIndex = idx;

                        rcvData = 0;
                        rcvBitCount = 0;

                        putsUart0("Waiting for IR signal...\n\r");
                        firstEdgeDetect = true;
                        TIMER1_CTL_R &= ~TIMER_CTL_TAEN;
                        TIMER1_TAV_R = 0;
                        TIMER1_CTL_R |= TIMER_CTL_TAEN;
                    }
                }

                // ---------- XMIT ----------
                else if(!(strcmp(cmd, "xmit")))
                {
                    if(idx < 16)
                    {
                        currentIndex = idx;
                        //transmitting = true;

                        txData = RemoteCommands[idx];
                        txBitIndex = 0;
                        txState = TX_LEADING_ON;

                        //Print signal in HEX on the terminal
                        char hexStr[9];  // 8 chars + null
                        uint32ToASCIIString(txData, hexStr);

                        putsUart0("Transmitting signal...: 0x");
                        putsUart0(hexStr);
                        putsUart0("\n\r");

                        // ---------- LEADING ON (9ms) ----------
                        if(txState == TX_LEADING_ON)
                        {
                            TIMER2_CTL_R &= ~TIMER_CTL_TAEN;
                            TIMER2_TAILR_R = 360000 - 1;         //40MHz(9ms) = 360000 ticks
                            TIMER2_TAV_R = 360000 - 1;

                            GPIO_PORTB_DEN_R |= 0x40;                        //Re-enable PB6
                            TIMER0_CTL_R |= TIMER_CTL_TAEN;                  // carrier ON
                            TIMER2_CTL_R |= TIMER_CTL_TAEN;

                            txState = TX_LEADING_OFF;
                        }
                    }
                }
            }
        }
    }

	return 0;
}
