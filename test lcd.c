#include <xc.h>
#include <stdint.h>
#include <stdbool.h>

#pragma config FOSC = HS
#pragma config WDTE = OFF
#pragma config PWRTE = ON
#pragma config BOREN = ON
#pragma config LVP = OFF
#pragma config CPD = OFF
#pragma config WRT = OFF
#pragma config CP = OFF

#define _XTAL_FREQ 20000000UL

#define LCD_RS      PORTDbits.RD2
#define LCD_E       PORTDbits.RD3

#define LCD_RS_TRIS TRISDbits.TRISD2
#define LCD_E_TRIS  TRISDbits.TRISD3
#define LCD_D4_TRIS TRISDbits.TRISD4
#define LCD_D5_TRIS TRISDbits.TRISD5
#define LCD_D6_TRIS TRISDbits.TRISD6
#define LCD_D7_TRIS TRISDbits.TRISD7

#define BTN_ONOFF   PORTBbits.RB0
#define BTN_UP      PORTBbits.RB4
#define BTN_DOWN    PORTBbits.RB5

static volatile uint8_t br_target = 50;
static volatile uint8_t br_current = 0;
static volatile bool led_on = true;

static volatile bool up_event = false, dn_event = false;

static volatile uint16_t lcd_timer = 0;
static volatile uint16_t save_timer = 0;

static unsigned char eeprom_read_u8(unsigned char addr)
{
    EEADR = addr;
    EECON1bits.EEPGD = 0;
    EECON1bits.RD = 1;
    return EEDATA;
}

static void eeprom_write_u8(unsigned char addr, unsigned char data)
{
    while (EECON1bits.WR) {;}
    EEADR = addr;
    EEDATA = data;
    EECON1bits.EEPGD = 0;
    EECON1bits.WREN = 1;
    INTCONbits.GIE = 0;
    EECON2 = 0x55;
    EECON2 = 0xAA;
    EECON1bits.WR = 1;
    INTCONbits.GIE = 1;
    EECON1bits.WREN = 0;
    while (EECON1bits.WR) {;}
}

static void lcd_pulse(void)
{
    LCD_E = 1;
    __delay_us(5);
    LCD_E = 0;
    __delay_us(50);
}

static void lcd_write4(uint8_t n)
{
    PORTD = (PORTD & 0x0F) | (n << 4);
    lcd_pulse();
}

static void lcd_cmd(uint8_t cmd)
{
    LCD_RS = 0;
    lcd_write4(cmd >> 4);
    lcd_write4(cmd & 0x0F);
    if (cmd == 0x01 || cmd == 0x02) __delay_ms(2);
}

static void lcd_data(uint8_t d)
{
    LCD_RS = 1;
    lcd_write4(d >> 4);
    lcd_write4(d & 0x0F);
}

static void lcd_goto(uint8_t row, uint8_t col)
{
    uint8_t addr = (row == 0) ? 0x00 : 0x40;
    addr += col;
    lcd_cmd(0x80 | addr);
}

static void lcd_print(const char *s)
{
    while (*s) lcd_data((uint8_t)*s++);
}

static void lcd_print_u8(uint8_t v)
{
    char b[4];
    b[0] = (v / 100) + '0';
    b[1] = ((v / 10) % 10) + '0';
    b[2] = (v % 10) + '0';
    b[3] = 0;

    if (v < 100) b[0] = ' ';
    if (v < 10)  b[1] = ' ';
    lcd_print(b);
}

static void lcd_init(void)
{
    LCD_RS_TRIS = 0; LCD_E_TRIS = 0;
    LCD_D4_TRIS = 0; LCD_D5_TRIS = 0;
    LCD_D6_TRIS = 0; LCD_D7_TRIS = 0;

    LCD_RS = 0; LCD_E = 0;
    PORTD &= 0x0F;
    __delay_ms(40);

    LCD_RS = 0;
    lcd_write4(0x03); __delay_ms(5);
    lcd_write4(0x03); __delay_us(150);
    lcd_write4(0x03); __delay_us(150);
    lcd_write4(0x02); __delay_us(150);

    lcd_cmd(0x28);
    lcd_cmd(0x0C);
    lcd_cmd(0x06);
    lcd_cmd(0x01);
    __delay_ms(2);
}

static void pwm_init(void)
{
    TRISCbits.TRISC2 = 0;
    T2CON = 0x02;
    PR2 = 124;
    CCP1CON = 0x0C;
    T2CONbits.TMR2ON = 1;
}

static void pwm_set_duty10(uint16_t duty)
{
    if (duty > 1023) duty = 1023;
    CCPR1L = (uint8_t)(duty >> 2);
    CCP1CON = (CCP1CON & 0xCF) | ((uint8_t)(duty & 0x03) << 4);
}

static void brightness_apply(uint8_t percent)
{
    if (percent > 100) percent = 100;
    uint16_t duty = ((uint16_t)percent * 10) + (percent >> 2);
    pwm_set_duty10(duty);
}

static void timer0_init(void)
{
    OPTION_REGbits.T0CS = 0;
    OPTION_REGbits.PSA  = 0;
    OPTION_REGbits.PS   = 0b100;
    OPTION_REGbits.nRBPU = 0;

    TMR0 = 6;
    INTCONbits.T0IF = 0;
    INTCONbits.T0IE = 1;
}

static void int_init(void)
{
    TRISBbits.TRISB0 = 1;
    OPTION_REGbits.INTEDG = 0;
    INTCONbits.INTE = 1;
    INTCONbits.INTF = 0;
}

void __interrupt() isr(void)
{
    if (INTCONbits.T0IF) {
        INTCONbits.T0IF = 0;
        TMR0 = 6;

        static uint8_t up_last = 1, dn_last = 1;
        static uint8_t up_db = 0,  dn_db = 0;

        uint8_t up_now = BTN_UP;
        uint8_t dn_now = BTN_DOWN;

        if (up_now == up_last) {
            if (up_db < 10) up_db++;
        } else {
            up_db = 0; up_last = up_now;
        }
        if (up_db == 8 && up_now == 0) up_event = true;

        if (dn_now == dn_last) {
            if (dn_db < 10) dn_db++;
        } else {
            dn_db = 0; dn_last = dn_now;
        }
        if (dn_db == 8 && dn_now == 0) dn_event = true;

        static uint8_t div = 0;
        div++;
        if (div >= 4) {
            div = 0;
            uint8_t target = led_on ? br_target : 0;

            if (br_current < target) br_current++;
            else if (br_current > target) br_current--;
            
            brightness_apply(br_current);
        }

        if (lcd_timer)  lcd_timer--;
        if (save_timer) save_timer--;
    }

    if (INTCONbits.INTF) {
        INTCONbits.INTF = 0;
        led_on = !led_on;
    }
}

int main(void)
{
    TRISBbits.TRISB4 = 1;
    TRISBbits.TRISB5 = 1;

    pwm_init();
    lcd_init();
    timer0_init();
    int_init();

    uint8_t saved = eeprom_read_u8(0);
    if (saved > 100) saved = 50;
    br_target = saved;
    br_current = 0;
    
    INTCONbits.GIE = 1;
    INTCONbits.PEIE = 1;

    lcd_cmd(0x01);
    lcd_print("Ready");
    __delay_ms(500);
    lcd_cmd(0x01);

    while (1) {
        if (up_event) {
            up_event = false;
            if (br_target <= 95) br_target += 5; else br_target = 100;
            save_timer = 600;
        }

        if (dn_event) {
            dn_event = false;
            if (br_target >= 5) br_target -= 5; else br_target = 0;
            save_timer = 600;
        }

        if (save_timer == 1) {
            save_timer = 0;
            eeprom_write_u8(0, br_target);
            lcd_goto(0, 15); lcd_print("S");
            __delay_ms(200);
            lcd_goto(0, 15); lcd_print(" ");
        }

        if (lcd_timer == 0) {
            lcd_timer = 100;

            lcd_goto(0, 0);
            lcd_print("Light: ");
            lcd_print_u8(led_on ? br_target : 0);
            lcd_print("%   ");

            lcd_goto(1, 0);
            lcd_print("Status: ");
            lcd_print(led_on ? "ON " : "OFF");
        }
    }
}