// Serial Example
// Jason Losh

//-----------------------------------------------------------------------------
// Hardware Target
//-----------------------------------------------------------------------------

// Target Platform: EK-TM4C123GXL Evaluation Board
// Target uC:       TM4C123GH6PM
// System Clock:    40 MHz

// Hardware configuration:
// Red LED:
//   PF1 drives an NPN transistor that powers the red LED
// Green LED:
//   PF3 drives an NPN transistor that powers the green LED
// UART Interface:
//   U0TX (PA1) and U
//--------------------------------------0RX (PA0) are connected to the 2nd controller
//   The USB on the 2nd controller enumerates to an ICDI interface and a virtual COM port
//   Configured to 115,200 baud, 8N1
//---------------------------------------
// Device includes, defines, and assembler directives
//-----------------------------------------------------------------------------

#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include "clock.h"
#include "uart0.h"
#include "tm4c123gh6pm.h"
#include "wait.h"

//Global variables
uint32_t left_interrupts = 0;
uint32_t right_interrupts = 0;
float num_of_rotations;

uint32_t detectedCode = 0;
int flag = 0;
uint32_t out = 0;
int bit = 0;
uint32_t obtained_value = 0;

uint32_t distance_read;
uint32_t value;
uint32_t value_calc;
int putty = 0;
uint32_t distance_detected;
int auto_nav = 0;

//Global functions
void stop();
void forward(PWM_value);
void reverse(PWM_value);
void cw();
void ccw();
void autonomous();



#define forward_button 1871740545
#define reverse_button 1871724225
#define right_button 1871728560
#define left_button 1871712240
#define stop_button 1871736465
#define navigation_on 1871727285
#define navigation_off 1871733405


#define preamble_low 520000
#define preamble_high 560000

#define zero_low 33600
#define zero_high 56000
#define one_low 78400
#define one_high 100800

#define pattern_size 32

#define MAX_CHARS 80
#define MAX_FIELDS 5
typedef struct _USER_DATA
{
    char buffer[MAX_CHARS+1];
    uint8_t fieldCount;
    uint8_t fieldPosition[MAX_FIELDS];
    char fieldType[MAX_FIELDS];

} USER_DATA;


// Bitband aliases


//Motor pins
#define Motor1_pin1  (*((volatile uint32_t *)(0x42000000 + (0x400063FC-0x40000000)*32 + 5*4)))
#define Motor1_pin2  (*((volatile uint32_t *)(0x42000000 + (0x400063FC-0x40000000)*32 + 4*4)))
#define Motor2_pin1  (*((volatile uint32_t *)(0x42000000 + (0x400043FC-0x40000000)*32 + 7*4)))
#define Motor2_pin2  (*((volatile uint32_t *)(0x42000000 + (0x400043FC-0x40000000)*32 + 6*4)))
#define Sleep_pin    (*((volatile uint32_t *)(0x42000000 + (0x400243FC-0x40000000)*32 + 1*4)))

//Wheels
#define LEFT_WHEEL   (*((volatile uint32_t *)(0x42000000 + (0x400243FC-0x40000000)*32 + 3*4)))
#define RIGHT_WHEEL  (*((volatile uint32_t *)(0x42000000 + (0x400243FC-0x40000000)*32 + 2*4)))

//LEDs
#define RED_LED      (*((volatile uint32_t *)(0x42000000 + (0x400253FC-0x40000000)*32 + 1*4)))
#define BLUE_LED     (*((volatile uint32_t *)(0x42000000 + (0x400253FC-0x40000000)*32 + 2*4)))
#define GREEN_LED    (*((volatile uint32_t *)(0x42000000 + (0x400253FC-0x40000000)*32 + 3*4)))


//Push  buttons
#define SW1          (*((volatile uint32_t *)(0x42000000 + (0x400253FC-0x40000000)*32 + 4*4)))
#define SW2          (*((volatile uint32_t *)(0x42000000 + (0x400253FC-0x40000000)*32 + 0*4)))

//IR_PIN
#define IR_PIN       (*((volatile uint32_t *)(0x42000000 + (0x400073FC-0x40000000)*32 + 3*4)))

//Ultrasonic Sensor
#define ECHO_PIN     (*((volatile uint32_t *)(0x42000000 + (0x400063FC-0x40000000)*32 + 6*4)))
#define TRIGGER_PIN  (*((volatile uint32_t *)(0x42000000 + (0x400243FC-0x40000000)*32 + 4*4)))

//PIR sensor
#define PIR_PIN      (*((volatile uint32_t *)(0x42000000 + (0x400053FC-0x40000000)*32 + 0*4)))


//masks

//PortC Masks
#define Motor1_pin1_mask 32
#define Motor1_pin2_mask 16
#define ECHO_PIN_MASK 64

//PortA Masks
#define Motor2_pin1_mask 128
#define Motor2_pin2_mask 64

//PortE Maks
#define Sleep_pin_mask 2
#define Left_wheel_mask 8
#define Right_wheel_mask 4
#define TRIGGER_PIN_MASK 16

//PortF Masks
#define Red_led_mask 2
#define Blue_led_mask 4
#define GREEN_LED_MASK 8

#define SW1_mask 16
#define SW2_mask 1

//PortD Masks
#define IR_PIN_MASK 8

//PortB Masks
#define PIR_PIN_MASK 1


char testingarray2[100];

//-----------------------------------------------------------------------------
// Subroutines
//-----------------------------------------------------------------------------




// Initialize Hardware
void initHw()
{
    // Initialize system clock to 40 MHz
    initSystemClockTo40Mhz();

    // Enable clocks
    SYSCTL_RCGCGPIO_R |= SYSCTL_RCGCGPIO_R0 | SYSCTL_RCGCGPIO_R1 | SYSCTL_RCGCGPIO_R2 | SYSCTL_RCGCGPIO_R3 | SYSCTL_RCGCGPIO_R4 | SYSCTL_RCGCGPIO_R5;
    SYSCTL_RCGCPWM_R |= SYSCTL_RCGCPWM_R1 | SYSCTL_RCGCPWM_R0;
    SYSCTL_RCGCTIMER_R |= SYSCTL_RCGCTIMER_R1 | SYSCTL_RCGCTIMER_R2;
    SYSCTL_RCGCWTIMER_R |= SYSCTL_RCGCWTIMER_R3 | SYSCTL_RCGCWTIMER_R1;
    _delay_cycles(3);

    //Configure the LEDs
    GPIO_PORTF_DIR_R |= Red_led_mask | Blue_led_mask | GREEN_LED_MASK;
    GPIO_PORTF_DEN_R |= Red_led_mask | Blue_led_mask | GREEN_LED_MASK;

    //Configure the pushbuttons
    GPIO_PORTF_DIR_R &= ~(SW1_mask | SW2_mask);
    GPIO_PORTF_DEN_R |= SW1_mask | SW2_mask;
    GPIO_PORTF_PUR_R |= SW1_mask | SW2_mask;



    //Configure the motor pins

    GPIO_PORTE_DIR_R |= Sleep_pin_mask;
    GPIO_PORTA_DEN_R |= Motor2_pin1_mask | Motor2_pin2_mask;
    GPIO_PORTC_DEN_R |= Motor1_pin1_mask | Motor1_pin2_mask;
    GPIO_PORTE_DEN_R |= Sleep_pin_mask;

    GPIO_PORTA_AFSEL_R |= Motor2_pin1_mask | Motor2_pin2_mask;
    GPIO_PORTA_PCTL_R &= ~(GPIO_PCTL_PA6_M | GPIO_PCTL_PA7_M);
    GPIO_PORTA_PCTL_R |= GPIO_PCTL_PA6_M1PWM2 | GPIO_PCTL_PA7_M1PWM3;

    GPIO_PORTC_AFSEL_R |= Motor1_pin1_mask | Motor1_pin2_mask;
    GPIO_PORTC_PCTL_R &= ~(GPIO_PCTL_PC4_M | GPIO_PCTL_PC5_M);
    GPIO_PORTC_PCTL_R |= GPIO_PCTL_PC4_M0PWM6 | GPIO_PCTL_PC5_M0PWM7;

    //Configure PWM Module 0 to drive PC4 and PC5
    SYSCTL_SRPWM_R = SYSCTL_SRPWM_R0;    //reset PWM0 module
    SYSCTL_SRPWM_R = 0;                    //leave reset state
    PWM0_3_CTL_R = 0;                    //turn-off PWM0 generator 3(drives outs 6 and 7)
    PWM0_3_GENA_R = PWM_3_GENA_ACTCMPAD_ZERO | PWM_3_GENA_ACTLOAD_ONE;   //out 6 on PWM0
    PWM0_3_GENB_R = PWM_3_GENB_ACTCMPBD_ZERO | PWM_3_GENB_ACTLOAD_ONE;   //out 7 on PWM0

    PWM0_3_LOAD_R = 1024;
    PWM0_3_CMPA_R = 0;
    PWM0_3_CMPB_R = 0;

    PWM0_3_CTL_R = PWM_0_CTL_ENABLE;
    PWM0_ENABLE_R = PWM_ENABLE_PWM6EN | PWM_ENABLE_PWM7EN;


    //Configure PWM Module 1 to drive PA6 and PA7
    SYSCTL_SRPWM_R = SYSCTL_SRPWM_R1;    //reset PWM0 module
    SYSCTL_SRPWM_R = 0;                    //leave reset state
    PWM1_1_CTL_R = 0;                    //turn-off PWM0 generator 1(drives outs 2 and 3)
    PWM1_1_GENA_R = PWM_1_GENA_ACTCMPAD_ZERO | PWM_1_GENA_ACTLOAD_ONE;   //out 2 on PWM0
    PWM1_1_GENB_R = PWM_1_GENB_ACTCMPBD_ZERO | PWM_1_GENB_ACTLOAD_ONE;   //out 3 on PWM0

    PWM1_1_LOAD_R = 1024;
    PWM1_1_CMPA_R = 0;
    PWM1_1_CMPB_R = 0;

    PWM1_1_CTL_R = PWM_1_CTL_ENABLE;
    PWM1_ENABLE_R = PWM_ENABLE_PWM2EN | PWM_ENABLE_PWM3EN;

    //Enable the sleep pin
    Sleep_pin = 1;



}

void enableTimerMode()
{

    //Configure GPI PD3 as a compare capture input for timer
    //Configure PD3 as an input pin
    GPIO_PORTD_DEN_R |= IR_PIN_MASK;
    //Configure PD3 as a capture pin
    GPIO_PORTD_AFSEL_R |= IR_PIN_MASK;
    GPIO_PORTD_PCTL_R &= ~GPIO_PCTL_PD3_WT3CCP1;
    GPIO_PORTD_PCTL_R |= GPIO_PCTL_PD3_WT3CCP1;


    //Configure wide timer in edge time mode to increment at a 40MHz rate
    WTIMER3_CTL_R &= ~TIMER_CTL_TBEN; //Disable Timer 3B to configure it
    WTIMER3_CFG_R = 4;  //Configure Timer 3A as a 32-bit counter
    WTIMER3_TBMR_R = TIMER_TBMR_TBMR_CAP | TIMER_TBMR_TBCDIR | TIMER_TBMR_TBCMR;
    WTIMER3_CTL_R |= TIMER_CTL_TBEVENT_NEG;  //Configure Timer 3A to count negative edges
    WTIMER3_IMR_R = 0;  // Turn off interrupts
    WTIMER3_IMR_R |= TIMER_IMR_CBEIM; //Enable capture mode interrupt
    WTIMER3_TBV_R = 0;  //Zero counter for first period
    WTIMER3_ICR_R = TIMER_ICR_CBECINT;  //Clear any interrupts
    WTIMER3_CTL_R |= TIMER_CTL_TBEN;  //Enable Timer 3B (turn on counter)
    NVIC_EN3_R |= 1 << (INT_WTIMER3B-16-96);  //Enable NVIC interrupt for wide timer 3B

    //Configure Trigger pin
    GPIO_PORTE_DIR_R |= TRIGGER_PIN_MASK;
    GPIO_PORTE_DEN_R |= TRIGGER_PIN_MASK;
    //GPIO_PORTE_AFSEL_R &= ~TRIGGER_PIN_MASK;
    //GPIO_PORTE_PCTL_R &= ~TRIGGER_PIN_MASK;


    //Configure Echo pin
    //GPIO_PORTC_DIR_R &= ~ECHO_PIN_MASK;
    GPIO_PORTC_DEN_R |= ECHO_PIN_MASK;
    GPIO_PORTC_AFSEL_R |= ECHO_PIN_MASK;
    //GPIO_PORTC_PCTL_R = (GPIO_PORTC_PCTL_R & ~GPIO_PCTL_PC6_M) | GPIO_PCTL_PC6_WT1CCP0;
    GPIO_PORTC_PCTL_R &= ~GPIO_PCTL_PC6_WT1CCP0;
    GPIO_PORTC_PCTL_R |= GPIO_PCTL_PC6_WT1CCP0;


    //Configure wide timer 1A
    WTIMER1_CTL_R &= ~TIMER_CTL_TAEN; //Disable Timer 1A to configure it
    WTIMER1_CFG_R = 4;  //Configure Timer 1A as a 32-bit counter
    WTIMER1_TAMR_R = TIMER_TAMR_TAMR_CAP | TIMER_TAMR_TACDIR | TIMER_TAMR_TACMR;
    WTIMER1_CTL_R |= TIMER_CTL_TAEVENT_BOTH;  //Configure Timer 1A to count both edges
    WTIMER1_IMR_R = 0;  // Turn off interrupts
    WTIMER1_IMR_R |= TIMER_IMR_CAEIM; //Enable capture mode interrupt
    WTIMER1_TAV_R = 0;  //Zero counter for first period
    WTIMER1_ICR_R = TIMER_ICR_CAECINT;  //Clear any interrupts
    WTIMER1_CTL_R |= TIMER_CTL_TAEN;  //Enable Timer 1A (turn on counter)
    NVIC_EN3_R |= 1 << (INT_WTIMER1A-16-96);  //Enable NVIC interrupt for wide timer 1A

    //Configure PIR GPI pin
    GPIO_PORTB_DIR_R &= ~PIR_PIN_MASK;
    GPIO_PORTB_DEN_R |= PIR_PIN_MASK;





}
void disableTimerMode()
{
    WTIMER3_CTL_R &= ~TIMER_CTL_TAEN;           //turn-off counter
    NVIC_DIS3_R = 1 << (INT_WTIMER3B-16-96);   //turn-off interrupts 116(WTIMER3A)
}





void initKb(void)

{
    //Wheels
    //Configuring falling edge interrupt

    GPIO_PORTE_DIR_R &= ~(Left_wheel_mask | Right_wheel_mask);
    GPIO_PORTE_DEN_R |= Left_wheel_mask | Right_wheel_mask;
    GPIO_PORTE_PUR_R |= Left_wheel_mask | Right_wheel_mask;

    //(edge mode, single edge, falling edge, clear any interrupts, turn on)
    GPIO_PORTE_IS_R &= ~(Left_wheel_mask| Right_wheel_mask);   //Edge-sensitive
    GPIO_PORTE_IBE_R &= ~(Left_wheel_mask | Right_wheel_mask); //Single edge
    GPIO_PORTE_IEV_R &= ~(Left_wheel_mask | Right_wheel_mask);  //Falling edge
    GPIO_PORTE_ICR_R = Left_wheel_mask | Right_wheel_mask;     //Clear flags for PE3 and PE2
    GPIO_PORTE_IM_R |= Left_wheel_mask | Right_wheel_mask;
    NVIC_EN0_R = 1 << (INT_GPIOE-16);                          //turn-on interrupt 20 (GPIOE)

    //configure timer 1 (for left wheel)
    TIMER1_CTL_R &= ~TIMER_CTL_TAEN;         //turn-off timer before configuring
    TIMER1_CFG_R = TIMER_CFG_32_BIT_TIMER;   //configure as 32-bit timer (A+B)
    TIMER1_TAMR_R = TIMER_TAMR_TAMR_1_SHOT;  //Configure for one shot timer mode
    TIMER1_TAILR_R = 1000000;                 // (load value for 25ms period ) 40MHz clock/(1/25ms)Hz
    TIMER1_IMR_R = TIMER_IMR_TATOIM;
    TIMER1_CTL_R |= TIMER_CTL_TAEN;          //turn-on timer (enable timer)
    NVIC_EN0_R = 1 << (INT_TIMER1A-16);      //turn on interrupt vector 37 (timer 1A) (enable timer 1a interrupt)




    //configure timer 2 (for right wheel)
    TIMER2_CTL_R &= ~TIMER_CTL_TAEN;         //turn-off timer before configuring
    TIMER2_CFG_R = TIMER_CFG_32_BIT_TIMER;   //configure as 32-bit timer (A+B)
    TIMER2_TAMR_R = TIMER_TAMR_TAMR_1_SHOT;  //Configure for one shot timer mode
    TIMER2_TAILR_R = 1000000;                 // (load value for 25ms period )
    TIMER2_IMR_R = TIMER_IMR_TATOIM;
    TIMER2_CTL_R |= TIMER_CTL_TAEN;          //turn-on timer (enable timer)
    NVIC_EN0_R = 1 << (INT_TIMER2A-16);      //turn on interrupt vector 39 (timer 0A) (enable timer 0a interrupt)

    //configure NVIC to require debounce before key press detection
    // selectDebounceMode();


}





void GPIOE_Wheels_Handler(void)
{
    if(GPIO_PORTE_RIS_R & Left_wheel_mask)   //Left wheel interrupt
    {
        left_interrupts ++;
        if ((left_interrupts >= (int)(20*num_of_rotations)))
        {
            if (putty)
            {
                stop();
            }
        }
        RED_LED ^= 1;                       //Toggle RED LED
        GPIO_PORTE_IM_R &= ~Left_wheel_mask;  //disable timer
        TIMER1_CTL_R &= ~ TIMER_CTL_TAEN;
        TIMER1_CTL_R |= TIMER_CTL_TAEN; // start the one-shot timer
        GPIO_PORTE_ICR_R = Left_wheel_mask; // Clear interrupt flag for PE3

    }

    if(GPIO_PORTE_RIS_R & Right_wheel_mask) //Right wheel interrupt
    {
        right_interrupts ++;
        if ((left_interrupts >= (int)(20*num_of_rotations)))
        {
            if (putty)
            {
                stop();
            }
        }
        BLUE_LED ^= 1;    //Toggle the Blue LED
        GPIO_PORTE_IM_R &= ~Right_wheel_mask; //disable timer
        TIMER2_CTL_R &= ~TIMER_CTL_TAEN;
        TIMER2_CTL_R |= TIMER_CTL_TAEN; // Enable Timer 0A
        GPIO_PORTE_ICR_R = Right_wheel_mask; // Clear interrupt flag for PE2
    }
}




void Timer2A_func(void)
{
    GPIO_PORTE_ICR_R = Right_wheel_mask;
    TIMER2_ICR_R = TIMER_ICR_TATOCINT; // Clear Timer 0A timeout flag
    GPIO_PORTE_IM_R |= Right_wheel_mask; // Re-enable interrupt on PE3
}

void Timer1A_func(void)
{
    GPIO_PORTE_ICR_R = Left_wheel_mask;
    TIMER1_ICR_R = TIMER_ICR_TATOCINT; // Clear Timer 1A timeout flag
    GPIO_PORTE_IM_R |= Left_wheel_mask; // Re-enable interrupt on PE2
}

void IR_ISR(void)
{
    WTIMER3_ICR_R = TIMER_ICR_CBECINT;  //acknowledge timer3B capture match
    detectedCode = WTIMER3_TBV_R;  //read the capture value
    char testingarray[100];
    ltoa(WTIMER3_TBV_R, testingarray, 10);

    WTIMER3_TBV_R = 0;   //zero counter for next edge


    if (detectedCode > preamble_low && detectedCode < preamble_high)
    {
        //preamble bit is detected, resetting bit and out
        bit = pattern_size;
        out = 0;

    }
    //checking if the obtained bit is 0 or 1
    if(bit >=0)
    {
        if (detectedCode > zero_low && detectedCode < zero_high)
        {
            //0 is detected. set the bit to 0
            out |= (1 << (bit - 1));
        }

        if (detectedCode > one_low && detectedCode < one_high)
        {
            //1 is detected. set the bit to 1
            out &= ~(1 << (bit - 1));
        }
        obtained_value = out;
        bit --;
        flag = 1;
        if(obtained_value == navigation_off)
        {
            auto_nav = 0;
            stop();
        }
    }
}



void checkingIR(uint32_t obtained_value)
{
    /*ltoa(obtained_value, testingarray2, 10);
    putsUart0(testingarray2);
    putcUart0('\n');*/
    if (obtained_value == forward_button)
    {
        left_interrupts = 0;
        right_interrupts = 0;
        putty = 0;
        int32_t PWM_value = 1023;
        forward(PWM_value);
    }
    else if (obtained_value == reverse_button)
    {
        left_interrupts = 0;
        right_interrupts = 0;
        putty = 0;
        int32_t PWM_value = 1023;
        reverse(PWM_value);
    }
    else if (obtained_value == right_button)
    {
        left_interrupts = 0;
        right_interrupts = 0;
        putty = 0;
        cw();
    }
    else if (obtained_value == left_button)
    {
        left_interrupts = 0;
        right_interrupts = 0;
        putty = 0;
        ccw();
    }
    else if (obtained_value == stop_button)
    {
        left_interrupts = 0;
        right_interrupts = 0;
        putty = 0;
        stop();
    }
    else if (obtained_value == navigation_on)
    {
        auto_nav = 1;
        autonomous();
    }
    else if (obtained_value == navigation_off)
    {
        auto_nav = 0;
    }
}

void ECHO_ISR(void)
{
    WTIMER1_ICR_R = TIMER_ICR_CAECINT;
    measure_mm();
    if(GPIO_PORTC_DATA_R & ECHO_PIN_MASK)
    {
        WTIMER1_TAV_R = 0;
    }
    if(!(GPIO_PORTC_DATA_R & ECHO_PIN_MASK))
    {
        value = WTIMER1_TAV_R;
    }

    float time = (((float)(value-0)*0.001)*0.001);
    float doubledistance = (time * (34000))/(2*4);
    int distance_read = (int)doubledistance;


    /*char buffer[100];
    ltoa(distance_read, buffer, 10);
    putsUart0("dist value : ");
    putsUart0(buffer);
    putcUart0('\n');*/
    distance_detected = distance_read;
    /*if(distance_detected <= 150)
    {
        stop();

    }*/


}

uint32_t measure_mm()
{

    TRIGGER_PIN = 1;
    waitMicrosecond(10);
    TRIGGER_PIN = 0;
}



int compare(char a[], char b[])
{
    int flag=0, i=0;
    while(a[i]!='\0' && b[i]!='\0')
    {
        if(a[i]!=b[i])
        {
            flag=1;
            break;

        }
        i++;
    }
    if (flag==0)
    {
        return 0;
    }
    else
    {
        return 1;
    }

}

void getsUart0(USER_DATA *data)
{
    int count = 0;
    while(true)
    {
        char c = getcUart0();
        if(c == 8 || c == 127 && count > 0) //backspace
        {
            count--;

        }
        else if (c == 13)   //carriage return
        {
            data->buffer[count] = '\0';

            return;
        }
        else if (c >= 32) //space or printable character
        {
            if (count < MAX_CHARS)
            {
                data->buffer[count] = c;
                count++;

            }
            else
            {
                data->buffer[count] = '\0';

                return;
            }
        }
    }
}


void parseFields(USER_DATA *data)
{
    uint32_t j=0;
    data ->fieldCount = 0;
    char previous = 'd';
    while (data->buffer[j] != '\0')
    {
        char current = data->buffer[j];
        char currType;

        // classifying as alpha, numeric and delimiter
        if ((current >= 'a' && current <= 'z') || (current >= 'A' && current <= 'Z'))
        {
            currType = 'a';
        }

        else if ((current >= '0' && current <= '9' ) || (current == '-' || current == '.'))
        {
            currType = 'n';

        }
        else
        {
            currType = 'd';
        }

        //Looking for a transition from delimiter to alpha or numeric
        if (previous == 'd' && (currType == 'a' || currType == 'n'))
        {
            data ->fieldType[data ->fieldCount] = currType;
            data ->fieldPosition[data ->fieldCount] = j;
            data ->fieldCount++;

            if (data->fieldCount >= MAX_FIELDS)  // If maximum field count is reached, then stop
            {
                break;
            }
         }

        // Converting all delimiters to null characters
        if (currType == 'd')
        {
            data->buffer[j] = '\0';
        }


        previous = currType;
        j++;



    }
}


char *getFieldString(USER_DATA *data, uint8_t fieldNumber)
{
    if (fieldNumber < data->fieldCount)
    {
        uint8_t place = data->fieldPosition[fieldNumber];
        return &data->buffer[place];
    }
    else
    {
        return NULL;    // Given fieldnumber is out of range
    }
}

int32_t getFieldInteger(USER_DATA *data, uint8_t fieldNumber)
{
    if (fieldNumber < data->fieldCount)
    {
        char typeoffield = data->fieldType[fieldNumber];
        uint32_t result;
        char* fieldString = getFieldString(data, fieldNumber);

        if (typeoffield == 'n')
        {
            result = atoi(fieldString);
        }
        return result;
    }
    else
    {
        return 0;
    }

}




bool isCommand(USER_DATA *data, const char strCommand[], uint8_t minArguments)
{
    if (data->fieldCount < 1)
    {
        return false;
    }


    int comp = compare(strCommand, getFieldString(data,0));
    if (comp == 1)
    {
        return false;
    }
    uint8_t numofargs = data->fieldCount -1;
    if (numofargs >= minArguments)
    {
        return true;
    }
    else
    {
        return false;
    }


}





void forward(uint32_t PWM_value)
{

    PWM0_3_CMPB_R = 0;
    PWM0_3_CMPA_R = PWM_value;
    PWM1_1_CMPB_R = 0;
    PWM1_1_CMPA_R = PWM_value;
}

void reverse(uint32_t PWM_value)
{

    PWM0_3_CMPB_R = PWM_value;
    PWM0_3_CMPA_R = 0;
    PWM1_1_CMPB_R = PWM_value;
    PWM1_1_CMPA_R = 0;

}

void ccw()
{
    PWM0_3_CMPB_R = 0;
    PWM0_3_CMPA_R = 1023;
    PWM1_1_CMPB_R = 1023;
    PWM1_1_CMPA_R = 0;
}

void cw()
{
    PWM0_3_CMPB_R = 1023;
    PWM0_3_CMPA_R = 0;
    PWM1_1_CMPB_R = 0;
    PWM1_1_CMPA_R = 1023;
}

void stop()
{
    PWM0_3_CMPB_R = 0;
    PWM0_3_CMPA_R = 0;
    PWM1_1_CMPB_R = 0;
    PWM1_1_CMPA_R = 0;
}

void autonomous()
{
    while(auto_nav)
    {
        int i;
        int a[10];
        a[0]=1;
        putty = 1;
        //waitMicrosecond(1000000);
        for(i=1;i<10;i++)
        {
            left_interrupts = 0;
            right_interrupts = 0;
            uint32_t angle = 45;
            uint32_t distance = (angle * 3.14 * 135)/360;
            num_of_rotations = distance/(3.14*90);
            cw();
            waitMicrosecond(500000);
            a[i]=distance_detected;
            /*char buffer2[100];
            ltoa(distance_detected, buffer2, 10);
            putsUart0("dist value : ");
            putsUart0(buffer2);
            putcUart0('\n');*/
        }
        //waitMicrosecond(400000);
        int largest = a[1];
        int second_largest = a[1];
        int second_largest_index = 0;

        int index;
        for(i=2;i<10;i++)
        {
            if(a[i] > largest)
            {
                second_largest = largest;
                largest = a[i];
                second_largest_index = i;
            }
            else if (a[i] > second_largest && a[i] != largest)
            {
                second_largest = a[i];
                second_largest_index = i;
            }
        }
        uint32_t max_detected_index = second_largest_index;
        uint32_t max_distance = second_largest;
        uint32_t max_distance_to_move = 0.9*(max_distance);
        /*char buffer3[100];
        ltoa(max_detected_index, buffer3, 10);
        putsUart0("maximum detected distance: ");
        putsUart0(buffer3);
        putcUart0('\n');*/
        left_interrupts = 0;
        right_interrupts = 0;
        uint32_t final_angle = 45*index;
        uint32_t final_distance = (final_angle*3.14*135)/360;
        num_of_rotations = final_distance/(3.14*90);
        cw();
        waitMicrosecond(1000000);
        left_interrupts = 0;
        right_interrupts = 0;
        uint32_t distance_to_move = max_distance_to_move;
        num_of_rotations = distance_to_move/(3.14 * 90);
        forward(1023);
        waitMicrosecond(4000000);
    }
}
void set(int32_t add, int32_t data)
{
    if (add == 1)
    {
        RED_LED = 1;
    }
    else if (add == 2)
    {
        GREEN_LED = 1;
    }

}

void alert(const char* str)
{
    int a = compare(str,"on");
    int b = compare(str,"off");
    if (a == 0)
    {
        RED_LED = 1;
    }
    else if (b == 0)
    {
        GREEN_LED = 1;
    }
    else
    {
        putsUart0("Invalid Command\n");
    }
}

bool isSW1Pressed()
{
    return !(GPIO_PORTF_DATA_R & SW1_mask);
}



#define DEBUG 0





//Main Function
int main(void)




{
  //putcUart0('h');
  USER_DATA data;
  initHw();
  initUart0();
  enableTimerMode();
  //disableTimerMode();
  //WideTimer3A_ISR();
  //GPI_ISR();
  setUart0BaudRate(115200, 40e6);
  uint32_t Max_speed = 8571;   //in (mm/min)
  uint32_t PWM_value;
  initKb();
  //int flag = 1;
  //measure_mm();
  //WTIMER1A_ISR();

  while (true)
  {
      //GREEN_LED = 1;
      if(GPIO_PORTB_DATA_R & PIR_PIN_MASK)
      {
          GREEN_LED = 1;
      }
      else
      {
          GREEN_LED = 0;
      }
      if(isSW1Pressed())
      {
          while (true)
          {

              //int putty = 1;
              putsUart0("Enter the speed between 3000 mm/min and 8571 mm/min \n");
              putsUart0("Commands: forward, reverse, ccw, cw, stop \n");
              //Get the string from the user
              getsUart0(&data);
              bool valid;
              //Echo back to the user of the TTY interface for testing
              #ifdef DEBUG
              putsUart0(data.buffer);
              putcUart0('\n');
              #endif
              //Parse fields
              parseFields(&data);

              //Echo back the parsed field data (type and fields)
              #ifdef DEBUG
              uint8_t i;
              for (i=0; i<data.fieldCount; i++)
              {
                  putcUart0(data.fieldType[i]);
                  putcUart0('\t');
                  putsUart0(&data.buffer[data.fieldPosition[i]]);
                  putcUart0('\n');
              }
              #endif
              //Command evaluation
              if (isCommand(&data, "set", 2))
              {
                  int32_t add = getFieldInteger(&data, 1);
                  int32_t add2 = getFieldInteger(&data, 2);
                  valid = true;
                  if (valid)
                  {
                      set(add,add2);
                  }
              }
              // alert ON|OFF -- alert ON or alert OFF are the expected commands
              else if (isCommand(&data, "alert", 1))
              {
                  char * str = getFieldString(&data, 1);
                  valid = true;
                  if (valid)
                  {
                      alert(str);
                  }
              }
              else if (isCommand(&data, "forward", 2))
              {
                  putty = 1;
                  left_interrupts = 0;
                  right_interrupts = 0;
                  //num_of_rotations = 0;
                  uint32_t speed = getFieldInteger(&data, 1);
                  uint32_t distance = getFieldInteger(&data, 2);
                  PWM_value = (speed*1023)/Max_speed;
                  num_of_rotations = distance/(3.14*90);
                  forward(PWM_value);
              }
              else if (isCommand(&data, "reverse", 2))
              {
                  putty = 1;
                  left_interrupts = 0;
                  right_interrupts = 0;
                  //num_of_rotations = 0;
                  uint16_t speed = getFieldInteger(&data, 1);
                  uint32_t distance = getFieldInteger(&data, 2);
                  PWM_value = (speed*1023)/Max_speed;
                  num_of_rotations = distance/(3.14*90);
                  reverse(PWM_value);
              }
              else if(isCommand(&data, "forward", 1))
              {
                  putty = 0;
                  uint32_t speed = getFieldInteger(&data, 1);
                  PWM_value = (speed*1023)/Max_speed;
                  forward(PWM_value);
              }
              else if(isCommand(&data, "reverse", 1))
              {
                  putty = 0;
                  uint32_t speed = getFieldInteger(&data, 1);
                  PWM_value = (speed*1023)/Max_speed;
                  reverse(PWM_value);
              }
              else if(isCommand(&data, "forward", 0))
              {
                  putty =  0;
                  PWM_value = 1023;
                  forward(PWM_value);
              }
              else if(isCommand(&data, "reverse", 0))
              {
                  putty = 0;
                  PWM_value = 1023;
                  reverse(PWM_value);
              }
              else if (isCommand(&data, "ccw", 1))
              {
                  putty = 1;
                  left_interrupts = 0;
                  right_interrupts = 0;
                  //num_of_rotations = 0;
                  uint32_t angle = getFieldInteger(&data, 1);
                  uint32_t distance = (int)(angle*3.14*135)/360;
                  num_of_rotations = distance/(3.14*90);
                  ccw();
              }
              else if (isCommand(&data, "cw", 1))
              {
                  putty = 1;
                  left_interrupts = 0;
                  right_interrupts = 0;
                  ///num_of_rotations = 0;
                  uint32_t angle = getFieldInteger(&data, 1);
                  uint32_t distance = (int)(angle*3.14*135)/360;
                  num_of_rotations = distance/(3.14*90);
                  cw();
              }
              else if (isCommand(&data, "ccw", 0))
              {
                  putty = 0;
                  ccw();
              }
              else if (isCommand(&data, "cw", 0))
              {
                  putty = 0;
                  cw();
              }
              else if (isCommand(&data, "stop", 0))
              {
                  stop();
              }
              else if (isCommand(& data, "navigation on", 0))
              {
                  auto_nav = 1;
                  autonomous();
              }
          }
      }



      if(flag)
      {
          checkingIR(obtained_value);
          //Reset flag
          //flag = 0;
      }
  }
  return 0;



}






















