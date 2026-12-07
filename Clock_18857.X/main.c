#include <xc.h>
#include <stdint.h>
#include <stdbool.h>

// Configuration Bits
#pragma config FEXTOSC = OFF
#pragma config RSTOSC = HFINT32
#pragma config CLKOUTEN = OFF
#pragma config MCLRE = ON
#pragma config WDTE = OFF
#pragma config LVP = ON

#define _XTAL_FREQ 32000000UL

// ==================================================
// Pin assignments
// ==================================================

#define CLK TRISCbits.TRISC0
#define DIO TRISCbits.TRISC1
#define SW  PORTCbits.RC3
#define DHT_DATA PORTBbits.RB3
#define DHT_TRIS TRISBbits.TRISB3
#define CDS_ADC_CHANNEL 0x00u // ANA0 on RA0, pin 2 on the 28-pin DIP

#define WAIT() __delay_us(10)
#define LCD_COLON_MASK 0x01u

// Use 0 for RC6 TX and RC7 RX, or 1 for RB6 TX and RB7 RX.
// With 1, disconnect ICSP data and clock before connecting the UART leads.
#ifndef CLOCK_UART_ON_ICSP_PINS
#define CLOCK_UART_ON_ICSP_PINS 0
#endif

// ==================================================
// Structures and variables
// ==================================================

// Seven-segment display
struct seg {
    uint8_t digit[4]; // Character index for each digit
    bool colon;      // Colon (false: off, true: on)
    uint8_t level;   // Brightness (0: off, 1-8: on)
};

// Clock state
struct clock {
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    uint8_t ticks;
};

enum display_mode {
    DISPLAY_HOUR_MINUTE,
    DISPLAY_MINUTE_SECOND,
    DISPLAY_TEMPERATURE,
    DISPLAY_HUMIDITY,
    DISPLAY_OFF
};

enum {
    GLYPH_C = 12,
    GLYPH_E = 14,
    GLYPH_BLANK = 16,
    GLYPH_DASH = 17,
    GLYPH_H = 18
};

struct dht11_sample {
    int8_t temperature;
    uint8_t humidity;
};

enum dht11_status {
    DHT11_OK = 0,
    DHT11_IDLE_LOW,
    DHT11_RELEASE_LOW,
    DHT11_NO_RESPONSE,
    DHT11_RESPONSE_TIMING,
    DHT11_DATA_TIMING,
    DHT11_INVALID_DATA,
    DHT11_CAPTURE_MISSING,
    DHT11_TIMER_STOPPED,
    DHT11_WAITING
};

// Timer0 ticks of 10 ms. Wait 2 s at power-up and 2.5 s between reads.
static volatile uint8_t dht11_wait_ticks = 200;
static volatile uint8_t cds_wait_ticks = 0;

// Initial display state
struct seg lcd = {{16, 16, 16, 16}, false, 0};

// Initial time (09:05:00)
volatile struct clock rtc = {9, 5, 0, 0};

// ACK status
volatile bool ack_ok = false;

// Seven-segment character patterns
// Bits 6 through 0 map to gfedcba
static const uint8_t lcd_glyph[] =
{
    0x3F, 0x06, 0x5B, 0x4F, 0x66, // 0-4
    0x6D, 0x7D, 0x07, 0x7F, 0x6F, // 5-9
    0x77, 0x7C, 0x39, 0x5E,       // A, b, C, d
    0x79, 0x71,                   // E, F
    0x00, 0x40, 0x76              // Blank, hyphen, H
};

// ==================================================
// TM1637 display driver
// ==================================================

// Initialize the TM1637 pins
void TM1637_Init(void)
{
    ANSELCbits.ANSC0 = 0;
    ANSELCbits.ANSC1 = 0;

    // Drive the lines low in output mode and release them in input mode
    LATCbits.LATC0 = 0;
    LATCbits.LATC1 = 0;

    CLK = 1;
    DIO = 1;

    __delay_ms(20);
}

// Send a complete TM1637 transaction
static bool TM1637_Send(const uint8_t *data, uint8_t length)
{
    bool ack = true;

    // Start condition
    DIO = 1;
    CLK = 1;
    WAIT();

    DIO = 0;
    WAIT();

    CLK = 0;

    // Send the data bytes
    for (uint8_t i = 0; i < length; i++)
    {
        uint8_t value = data[i];

        // Send eight bits, least significant bit first
        for (uint8_t bit = 0; bit < 8; bit++)
        {
            CLK = 0;
            DIO = value & 0x01u;
            WAIT();

            CLK = 1;
            WAIT();

            value >>= 1;
            CLK = 0;
        }

        // Read the ACK bit
        DIO = 1;
        WAIT();

        CLK = 1;
        WAIT();

        ack &= (PORTCbits.RC1 == 0);

        CLK = 0;
        WAIT();
    }

    // Stop condition
    CLK = 0;
    DIO = 0;
    WAIT();

    CLK = 1;
    WAIT();

    DIO = 1;
    WAIT();

    return ack;
}

// Apply the lcd structure to the display
void TM1637_Update(void)
{
    ack_ok = false;

    // Check the character indices
    for (uint8_t i = 0; i < 4; i++)
    {
        if (lcd.digit[i] >= sizeof lcd_glyph)
            return;
    }

    // Check the brightness range
    if (lcd.level > 8)
        return;

    // Select automatic address increment
    uint8_t mode = 0x40;

    // Display data
    uint8_t data[7] =
    {
        0xC0,
        lcd_glyph[lcd.digit[0]],
        lcd_glyph[lcd.digit[1]],
        lcd_glyph[lcd.digit[2]],
        lcd_glyph[lcd.digit[3]],
        lcd.colon ? LCD_COLON_MASK : 0x00,
        0x00
    };

    // Display control and brightness command
    uint8_t brightness =
        (lcd.level == 0) ? 0x80 : (0x87 + lcd.level);

    // Send the settings and data in three transactions
    ack_ok = TM1637_Send(&mode, 1);
    ack_ok &= TM1637_Send(data, 7);
    ack_ok &= TM1637_Send(&brightness, 1);
}

// ==================================================
// Timer0 clockkeeping
// ==================================================

static void timer0_init(void)
{
    T0CON0 = 0x00;
    T0CON1 = 0x46; // Fosc/4, 1:64 prescaler

    TMR0H = 124;
    TMR0L = 0;

    PIR0bits.TMR0IF = 0;
    PIE0bits.TMR0IE = 1;

    // 8-bit mode, 1:10 postscaler
    T0CON0 = 0x89;

    INTCONbits.GIE = 1;
}

// Runs on each 10 ms Timer0 interrupt
static void timer0_tick(void)
{
    if (PIR0bits.TMR0IF == 0)
        return;

    PIR0bits.TMR0IF = 0;

    if (dht11_wait_ticks != 0u)
        --dht11_wait_ticks;

    if (cds_wait_ticks != 0u)
        --cds_wait_ticks;

    // 100 ticks of 10 ms make one second
    if (++rtc.ticks < 100u)
        return;

    rtc.ticks = 0;

    // Seconds
    if (++rtc.second < 60u)
        return;

    rtc.second = 0;

    // Minutes
    if (++rtc.minute < 60u)
        return;

    rtc.minute = 0;

    // Hours
    if (++rtc.hour >= 24u)
        rtc.hour = 0;
}

// ==================================================
// PC time sync through the PICkit Basic virtual UART
// ==================================================

// The host sends T followed by six HHMMSS digits and a line feed.
static uint8_t sync_digits[6];
static uint8_t sync_length;

static void clock_sync_init(void)
{
#if CLOCK_UART_ON_ICSP_PINS
    ANSELBbits.ANSB6 = 0;
    ANSELBbits.ANSB7 = 0;
    LATBbits.LATB6 = 1;
    TRISBbits.TRISB6 = 0;
    TRISBbits.TRISB7 = 1;
    WPUBbits.WPUB7 = 1;
#else
    ANSELCbits.ANSC6 = 0;
    ANSELCbits.ANSC7 = 0;
    LATCbits.LATC6 = 1;
    TRISCbits.TRISC6 = 0;
    TRISCbits.TRISC7 = 1;
    WPUCbits.WPUC7 = 1;
#endif

    // Route the EUSART pins and the RB3 capture input before locking PPS.
    PPSLOCK = 0x55;
    PPSLOCK = 0xAA;
    PPSLOCKbits.PPSLOCKED = 0;
#if CLOCK_UART_ON_ICSP_PINS
    RB6PPS = 0x10;
    RXPPS = 0x0F;
#else
    RC6PPS = 0x10;
    RXPPS = 0x17;
#endif
    CCP1PPS = 0x0B;
    PPSLOCK = 0x55;
    PPSLOCK = 0xAA;
    PPSLOCKbits.PPSLOCKED = 1;

    // 9600 baud, 8 data bits, no parity, one stop bit at Fosc = 32 MHz.
    TX1STAbits.SYNC = 0;
    TX1STAbits.BRGH = 1;
    BAUD1CONbits.BRG16 = 1;
    SP1BRGH = 0x03;
    SP1BRGL = 0x40;
    RC1STAbits.SPEN = 1;
    TX1STAbits.TXEN = 1;
    RC1STAbits.CREN = 1;

    PIE3bits.RCIE = 1;
    INTCONbits.PEIE = 1;
}

static void clock_sync_parse(uint8_t value)
{
    if (value == 'T')
    {
        sync_length = 1;
        return;
    }

    if (sync_length == 0)
        return;

    if (sync_length <= sizeof sync_digits && value >= '0' && value <= '9')
    {
        sync_digits[sync_length - 1u] = (uint8_t)(value - '0');
        ++sync_length;
        return;
    }

    bool complete = (sync_length == sizeof sync_digits + 1u && value == '\n');
    sync_length = 0;
    if (!complete)
        return;

    uint8_t h = (uint8_t)(10u * sync_digits[0] + sync_digits[1]);
    uint8_t m = (uint8_t)(10u * sync_digits[2] + sync_digits[3]);
    uint8_t s = (uint8_t)(10u * sync_digits[4] + sync_digits[5]);
    if (h >= 24u || m >= 60u || s >= 60u)
        return;

    rtc.hour = h;
    rtc.minute = m;
    rtc.second = s;
    rtc.ticks = 0;
    TMR0L = 0;
    PIR0bits.TMR0IF = 0;

    // Acknowledge only after the new time has been applied.
    TX1REG = 'K';
}

static void clock_sync_rx(void)
{
    if (RC1STAbits.OERR)
    {
        RC1STAbits.CREN = 0;
        RC1STAbits.CREN = 1;
        sync_length = 0;
    }

    while (PIR3bits.RCIF)
    {
        bool framing_error = RC1STAbits.FERR;
        uint8_t value = RC1REG;

        if (framing_error)
            sync_length = 0;
        else
            clock_sync_parse(value);
    }
}

void __interrupt() clock_isr(void)
{
    timer0_tick();

    if (PIR3bits.RCIF)
        clock_sync_rx();
}

// ==================================================
// DHT11 on RB3 (pin 24 on the 28-pin DIP)
// ==================================================

static void dht11_init(void)
{
    ANSELBbits.ANSB3 = 0;
    LATBbits.LATB3 = 0;
    DHT_TRIS = 1;

    // Timer1 counts microseconds. CCP1 timestamps falling edges on RB3.
    T1GCON = 0;
    T1CLK = 0x01; // Fosc/4
    T1CON = 0x33; // 1:8 prescaler, 16-bit reads, Timer1 on
    CCPTMRS0bits.C1TSEL = 1;
    CCP1CAP = 0; // CCP1PPS input
}

static uint16_t timer1_now(void)
{
    uint8_t low = TMR1L; // Reading the low byte latches the high byte.
    return ((uint16_t)TMR1H << 8) | low;
}

static bool dht11_wait_level(bool high, uint16_t timeout)
{
    uint16_t start = timer1_now();

    while ((DHT_DATA != 0) != high)
    {
        if ((uint16_t)(timer1_now() - start) >= timeout)
            return false;
    }

    return true;
}

static bool dht11_capture_edge(uint16_t *timestamp, uint16_t timeout)
{
    uint16_t start = timer1_now();

    while (!PIR6bits.CCP1IF)
    {
        if ((uint16_t)(timer1_now() - start) >= timeout)
            return false;
    }

    uint8_t low = CCPR1L;
    uint8_t high = CCPR1H;
    PIR6bits.CCP1IF = 0;
    *timestamp = ((uint16_t)high << 8) | low;
    return true;
}

static enum dht11_status dht11_receive(uint8_t data[5])
{
    uint16_t response_edge;
    uint16_t previous_edge;

    // Check the physical pin first, then check the hardware capture flag.
    if (!dht11_wait_level(false, 250u))
        return DHT11_NO_RESPONSE;

    if (!dht11_capture_edge(&response_edge, 40u))
        return DHT11_CAPTURE_MISSING;

    if (!dht11_capture_edge(&previous_edge, 250u))
        return DHT11_RESPONSE_TIMING;

    uint16_t response_time = (uint16_t)(previous_edge - response_edge);
    if (response_time < 130u || response_time > 210u)
        return DHT11_RESPONSE_TIMING;

    for (uint8_t byte = 0; byte < 5u; ++byte)
    {
        uint8_t value = 0;

        for (uint8_t bit = 0; bit < 8u; ++bit)
        {
            uint16_t edge;
            if (!dht11_capture_edge(&edge, 250u))
                return DHT11_DATA_TIMING;

            // Each period includes the low pulse and the high pulse.
            uint16_t period = (uint16_t)(edge - previous_edge);
            if (period < 60u || period > 150u)
                return DHT11_DATA_TIMING;

            value = (uint8_t)((value << 1) | (period >= 100u));
            previous_edge = edge;
        }

        data[byte] = value;
    }

    return DHT11_OK;
}

static enum dht11_status dht11_read(struct dht11_sample *sample)
{
    if (DHT_DATA == 0)
        return DHT11_IDLE_LOW;

    uint16_t timer_start = timer1_now();
    __delay_us(5);
    if (timer1_now() == timer_start)
        return DHT11_TIMER_STOPPED;

    // Drive a start pulse low, then release the bus to its pull-up.
    DHT_TRIS = 0;
    __delay_ms(20);

    // Switch the pin to input before enabling falling-edge capture.
    INTCONbits.GIE = 0;
    DHT_TRIS = 1;
    CCP1CON = 0x84;
    PIR6bits.CCP1IF = 0;
    bool released_high = dht11_wait_level(true, 12u);
    INTCONbits.GIE = 1;

    uint8_t data[5];
    enum dht11_status status = released_high ?
        dht11_receive(data) : DHT11_RELEASE_LOW;
    CCP1CON = 0;

    if (status != DHT11_OK)
        return status;

    uint8_t checksum = (uint8_t)(data[0] + data[1] + data[2] + data[3]);
    if (checksum != data[4] || data[0] > 100u || data[2] > 99u)
        return DHT11_INVALID_DATA;

    sample->humidity = data[0];
    sample->temperature = (int8_t)data[2];
    if ((data[3] & 0x80u) != 0u)
        sample->temperature = (int8_t)-sample->temperature;

    return DHT11_OK;
}

// ==================================================
// Ambient light on RA0 (ANA0)
// ==================================================

static void cds_adc_init(void)
{
    TRISAbits.TRISA0 = 1;
    ANSELAbits.ANSA0 = 1;
    WPUAbits.WPUA0 = 0;

    ADREF = 0x00;  // VDD and VSS are the ADC references.
    ADCLK = 0x1F;  // Fosc/64 gives 2 us per ADC clock at 32 MHz.
    ADACQ = 0x00;  // analogRead waits for acquisition in software.
    ADCON0 = 0x84; // ADC on, Fosc clock, right-justified result.
}

static uint16_t analogRead(uint8_t channel)
{
    ADPCH = channel;
    __delay_us(20);

    ADCON0bits.ADGO = 1;
    while (ADCON0bits.ADGO != 0)
    {
        // Timer0 and serial interrupts remain enabled.
    }

    return ((uint16_t)ADRESH << 8) | ADRESL;
}

static uint8_t cds_brightness(uint16_t reading, uint8_t previous)
{
    const uint16_t counts_per_level = 128u;
    const uint16_t hysteresis = 12u;
    uint8_t level = (uint8_t)(reading / counts_per_level + 1u);

    // Keep the current level while the reading is close to its boundary.
    if (level > previous && reading < previous * counts_per_level + hysteresis)
        return previous;

    if (level < previous && reading + hysteresis >= (previous - 1u) * counts_per_level)
        return previous;

    return level;
}

// ==================================================
// Display modes
// ==================================================

static void lcd_apply(const struct seg *next)
{
    bool changed = (lcd.colon != next->colon || lcd.level != next->level);
    for (uint8_t i = 0; i < 4u; ++i)
        changed |= (lcd.digit[i] != next->digit[i]);

    if (changed || !ack_ok)
    {
        lcd = *next;
        TM1637_Update();
    }
}

static void lcd_measurement(int16_t value, uint8_t unit,
                            enum dht11_status status, uint8_t brightness)
{
    struct seg next = {{GLYPH_BLANK, GLYPH_DASH, GLYPH_DASH, unit}, false, brightness};

    if (status == DHT11_OK)
    {
        uint8_t magnitude = (uint8_t)(value < 0 ? -value : value);
        next.digit[1] = magnitude >= 10u ? (magnitude / 10u) % 10u : GLYPH_BLANK;
        next.digit[2] = magnitude % 10u;

        if (value < 0)
            next.digit[magnitude >= 10u ? 0u : 1u] = GLYPH_DASH;
        else if (magnitude >= 100u)
            next.digit[0] = magnitude / 100u;
    }
    else if (status != DHT11_WAITING)
    {
        // Show E1C through E8C, or the same code with H in humidity mode.
        next.digit[1] = GLYPH_E;
        next.digit[2] = (uint8_t)status;
    }

    lcd_apply(&next);
}

// ==================================================
// Main program
// ==================================================

void main(void)
{
    // RC3 button input with the internal pull-up enabled
    ANSELCbits.ANSC3 = 0;
    TRISCbits.TRISC3 = 1;
    WPUCbits.WPUC3 = 1;

    enum display_mode mode = DISPLAY_HOUR_MINUTE;
    bool sw_pressed = false;
    struct dht11_sample sensor = {0, 0};
    enum dht11_status sensor_status = DHT11_WAITING;
    uint8_t brightness = 1;

    TM1637_Init();
    clock_sync_init();
    dht11_init();
    cds_adc_init();
    timer0_init();

    while (1)
    {
        bool pressed = (SW == 0);

        if (pressed != sw_pressed)
        {
            // Confirm the state change after 20 ms to debounce the button
            __delay_ms(20);
            if (pressed == (SW == 0))
            {
                sw_pressed = pressed;

                // Advance the mode on a press
                if (sw_pressed)
                {
                    switch (mode)
                    {
                        case DISPLAY_HOUR_MINUTE:
                            mode = DISPLAY_MINUTE_SECOND;
                            break;

                        case DISPLAY_MINUTE_SECOND:
                            mode = DISPLAY_TEMPERATURE;
                            break;

                        case DISPLAY_TEMPERATURE:
                            mode = DISPLAY_HUMIDITY;
                            break;

                        case DISPLAY_HUMIDITY:
                            mode = DISPLAY_OFF;
                            break;

                        case DISPLAY_OFF:
                            mode = DISPLAY_HOUR_MINUTE;
                            break;
                    }
                }
            }
        }

        if (dht11_wait_ticks == 0u)
        {
            dht11_wait_ticks = 250u;
            sensor_status = dht11_read(&sensor);
        }

        if (cds_wait_ticks == 0u)
        {
            cds_wait_ticks = 10u; // Sample about every 100 ms.
            brightness = cds_brightness(analogRead(CDS_ADC_CHANNEL), brightness);
        }

        if (mode == DISPLAY_OFF)
        {
            struct seg next = lcd;
            next.level = 0;
            lcd_apply(&next);
        }
        else if (mode == DISPLAY_TEMPERATURE)
        {
            lcd_measurement(sensor.temperature, GLYPH_C, sensor_status, brightness);
        }
        else if (mode == DISPLAY_HUMIDITY)
        {
            lcd_measurement(sensor.humidity, GLYPH_H, sensor_status, brightness);
        }
        else
        {
            // Read both values together so a rollover cannot split the update
            INTCONbits.GIE = 0;
            uint8_t left = (mode == DISPLAY_HOUR_MINUTE) ? rtc.hour : rtc.minute;
            uint8_t right = (mode == DISPLAY_HOUR_MINUTE) ? rtc.minute : rtc.second;
            INTCONbits.GIE = 1;

            struct seg next = {
                {left / 10, left % 10, right / 10, right % 10},
                true,
                brightness
            };
            lcd_apply(&next);
        }

        __delay_ms(10);
    }
}

