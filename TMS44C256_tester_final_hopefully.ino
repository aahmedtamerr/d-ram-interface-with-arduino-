// --- HARDWARE CONNECTIONS ----------------------------------------------------
//
//  Arduino  | Signal   | Destination
//  ---------+----------+-------------------------------------------------------
//  D2       | DQ0      | DRAM #1 pin 9  (data bit 0, low nibble)
//  D3       | DQ1      | DRAM #1 pin 10
//  D4       | DQ2      | DRAM #1 pin 11
//  D5       | DQ3      | DRAM #1 pin 13
//  D6       | DQ4      | DRAM #2 pin 9  (data bit 4, high nibble)
//  D7       | DQ5      | DRAM #2 pin 10
//  D8       | DQ6      | DRAM #2 pin 11
//  D9       | DQ7      | DRAM #2 pin 13
//  D10      | /RAS     | Both DRAM chips pin 4  (active LOW)
//  D11      | /CAS     | Both DRAM chips pin 15 (active LOW)
//  D12      | /WE      | Both DRAM chips pin 3  (active LOW)
//  D13      | 595_CLK  | 74HC595 SRCLK -- pin 11 on BOTH chips (tied together)
//  A0       | 595_DAT  | 74HC595 #1 SER -- pin 14
//  A1       | 595_LAT  | 74HC595 RCLK  -- pin 12 on BOTH chips (tied together)
// ---------------------------------------------------------------------------

#include <Arduino.h>
#include <avr/io.h>
#include <avr/interrupt.h>


#define PIN_DQ0   2
#define PIN_DQ7   9
#define PIN_RAS   10
#define PIN_CAS   11
#define PIN_WE    12
#define PIN_CLK   13    // 74HC595 SRCLK = PB5
#define PIN_DAT   A0    // 74HC595 SER   = PC0
#define PIN_LAT   A1    // 74HC595 RCLK  = PC1

// ---------------------------------------------------------------------------
//  DRAM geometry
// ---------------------------------------------------------------------------
#define ADDR_BITS   9
#define ADDR_MAX    (1u << ADDR_BITS)               // 512
#define TOTAL_BYTES ((uint32_t)ADDR_MAX * ADDR_MAX) // 262,144

// ---------------------------------------------------------------------------
//  Control bus macros  (D10=/RAS=PB2, D11=/CAS=PB3, D12=/WE=PB4)
// ---------------------------------------------------------------------------
#define RAS_LO()  (PORTB &= ~(1 << PB2))
#define RAS_HI()  (PORTB |=  (1 << PB2))
#define CAS_LO()  (PORTB &= ~(1 << PB3))
#define CAS_HI()  (PORTB |=  (1 << PB3))
#define WE_LO()   (PORTB &= ~(1 << PB4))
#define WE_HI()   (PORTB |=  (1 << PB4))

// ---------------------------------------------------------------------------
//  Refresh timer helpers
// ---------------------------------------------------------------------------
#define REFRESH_ISR_DISABLE()  (TIMSK1 &= ~(1 << OCIE1A))
#define REFRESH_ISR_ENABLE()   (TIMSK1 |=  (1 << OCIE1A))

// ---------------------------------------------------------------------------
//  fast595addr — shift 9-bit address into daisy-chained 74HC595s.
//
//  16 bits sent MSB-first:
//    bits 15-9 : 0 (padding, lands in 595 #1 QB-QH)
//    bit 8     : A8 -> 595 #1 QA -> DRAM A8
//    bits 7-0  : A7-A0 -> 595 #2 QH-QA -> DRAM A7-A0
// ---------------------------------------------------------------------------

static void fast595addr(uint16_t addr)
{
    uint16_t word = addr & 0x01FFu;
    uint16_t mask = 0x8000u;

    while (mask)
    {
        if (word & mask)
            PORTC |=  (1 << PC0);   // DAT high
        else
            PORTC &= ~(1 << PC0);   // DAT low

        PORTB |=  (1 << PB5);       // CLK rising edge
        PORTB &= ~(1 << PB5);       // CLK falling edge
        mask >>= 1;
    }

    PORTC |=  (1 << PC1);           // LAT rising  -- latch shift -> output
    PORTC &= ~(1 << PC1);           // LAT falling
}

// ---------------------------------------------------------------------------
//  Data bus helpers
//
//  Physical mapping:
//    Data bit:  7    6    5    4    3    2    1    0
//    AVR pin:  PB1  PB0  PD7  PD6  PD5  PD4  PD3  PD2
//    Arduino:   D9   D8   D7   D6   D5   D4   D3   D2
//
//  Bit layout in PORT registers:
//    PORTD bits 7:2 carry data bits 5:0
//    PORTB bits 1:0 carry data bits 7:6
// ---------------------------------------------------------------------------
static inline void dataBusOutput(uint8_t b)
{
    DDRD  |=  0xFCu;

   
    PORTD  = (PORTD & 0x03u);                          
    PORTD |= ((b & 0x0Fu) << 2)                        
           | ((b & 0x30u) << 2);                       

    DDRB  |=  0x03u;
    PORTB  = (PORTB & 0xFCu)
           | ((b >> 6) & 0x03u);                       
}

static inline void dataBusRelease()
{
    // Clear PORT before DDR to avoid a glitch with pull-ups.
    PORTD &= ~0xFCu;
    DDRD  &= ~0xFCu;
    PORTB &= ~0x03u;
    DDRB  &= ~0x03u;
}

static inline uint8_t dataBusRead()
{
    uint8_t lo  = (PIND >> 2) & 0x0Fu;     // PD5:PD2 -> bits 3:0
    uint8_t mid = (PIND & 0xC0u) >> 2;     // PD7:PD6 -> bits 5:4
    uint8_t hi  = (PINB & 0x03u) << 6;     // PB1:PB0 -> bits 7:6
    return lo | mid | hi;
}

static void dramWrite(uint16_t row, uint16_t col, uint8_t data)
{
    fast595addr(row);
    __asm__ __volatile__("nop\n\tnop\n\t");  

    dataBusOutput(data);
    RAS_LO();
    WE_LO();

    fast595addr(col);
    CAS_LO();
    CAS_HI();

    WE_HI();
    __asm__ __volatile__("nop\n\t");         
    RAS_HI();

    dataBusRelease();
}


static uint8_t dramRead(uint16_t row, uint16_t col)
{
    fast595addr(row);
    dataBusRelease();   

    RAS_LO();
    __asm__ __volatile__("nop\n\t");         

    fast595addr(col);   

    CAS_LO();

    __asm__ __volatile__("nop\n\tnop\n\t");
    uint8_t val = dataBusRead();

    CAS_HI();
    RAS_HI();

    return val;
}

void memWrite(uint32_t addr, uint8_t data)
{
    uint16_t row = (uint16_t)(addr >> ADDR_BITS) & (ADDR_MAX - 1u);
    uint16_t col = (uint16_t)(addr)              & (ADDR_MAX - 1u);
    cli();
    dramWrite(row, col, data);
    sei();
}

uint8_t memRead(uint32_t addr)
{
    uint16_t row = (uint16_t)(addr >> ADDR_BITS) & (ADDR_MAX - 1u);
    uint16_t col = (uint16_t)(addr)              & (ADDR_MAX - 1u);
    cli();
    uint8_t v = dramRead(row, col);
    sei();
    return v;
}

static void manualRefreshBurst()
{
    REFRESH_ISR_DISABLE();
    cli();
    for (uint16_t r = 0; r < ADDR_MAX; r++)
    {
        CAS_LO();
        RAS_LO();
        RAS_HI();
        CAS_HI();
    }
    sei();
    REFRESH_ISR_ENABLE();
}

ISR(TIMER1_COMPA_vect)
{
    CAS_LO();
    RAS_LO();
    RAS_HI();
    CAS_HI();
}

static void initRefreshTimer()
{
    cli();
    TCCR1A = 0;
    TCCR1B = (1 << WGM12) | (1 << CS10);
    OCR1A  = 79;
    TIMSK1 = (1 << OCIE1A);
    sei();
}

// ---------------------------------------------------------------------------
//  Serial helpers
// ---------------------------------------------------------------------------

static void serialFlush()
{
    while (Serial.available()) Serial.read();
}

static char readChoice()
{
    int c;
    do {
        while (!Serial.available()) { /* spin */ }
        c = Serial.read();
    } while (c == '\n' || c == '\r' || c == ' ');
    serialFlush();
    return (char)c;
}

static uint32_t readDecimalU32()
{
    char buf[12];
    uint8_t idx = 0;
    int c;

    do {
        while (!Serial.available()) {}
        c = Serial.read();
    } while (c == '\n' || c == '\r' || c == ' ');

    while (idx < (uint8_t)(sizeof(buf) - 1u))
    {
        if (c >= '0' && c <= '9')
            buf[idx++] = (char)c;
        else if (c == '\n' || c == '\r')
            break;

        while (!Serial.available()) {}
        c = Serial.read();
    }
    buf[idx] = '\0';
    serialFlush();
    return (uint32_t)strtoul(buf, nullptr, 10);
}

static uint8_t readHexU8()
{
    char buf[5];
    uint8_t idx = 0;
    int c;

    do {
        while (!Serial.available()) {}
        c = Serial.read();
    } while (c == '\n' || c == '\r' || c == ' ');

    bool seenPrefix = false;
    while (idx < (uint8_t)(sizeof(buf) - 1u))
    {
        if ((c == 'x' || c == 'X') && idx == 1 && buf[0] == '0' && !seenPrefix)
        {
            idx = 0;
            seenPrefix = true;
        }
        else if (isxdigit((unsigned char)c))
        {
            buf[idx++] = (char)c;
        }
        else if (c == '\n' || c == '\r')
        {
            break;
        }

        while (!Serial.available()) {}
        c = Serial.read();
    }
    buf[idx] = '\0';
    serialFlush();
    return (uint8_t)strtoul(buf, nullptr, 16);
}

// ---------------------------------------------------------------------------
//  Menu
// ---------------------------------------------------------------------------
static void printMenu()
{
    Serial.println(F("\n+----------------------------------+"));
    Serial.println(F("|  TMS44C256 DRAM Tester v4.0     |"));
    Serial.println(F("|  262144 bytes  (2 x x4-bit)     |"));
    Serial.println(F("+----------------------------------+"));
    Serial.println(F("|  1) Read  a byte                |"));
    Serial.println(F("|  2) Write a byte                |"));
    Serial.println(F("|  3) Full March-C- test          |"));
    Serial.println(F("|  4) Hardware diagnostics        |"));
    Serial.println(F("+----------------------------------+"));
    Serial.print  (F("Choice [1-4]: "));
}

static void printHexByte(uint8_t v)
{
    Serial.print(F("0x"));
    if (v < 0x10) Serial.print('0');
    Serial.print(v, HEX);
}

// ---------------------------------------------------------------------------
//  Hardware diagnostic suite — menu option 4
// ---------------------------------------------------------------------------
static void runDiagnostics()
{
    uint8_t totalFails = 0;

    // ---- Diag A: data bus loopback ------------------------------------------
    Serial.println(F("\n[Diag A] Data bus loopback (Arduino pins only)"));
    Serial.println(F("  DRAM output disabled (/CAS deasserted) throughout."));

    for (uint8_t bit = 0; bit < 8; bit++)
    {
        uint8_t pattern = (uint8_t)(1u << bit);

        dataBusOutput(pattern);
        __asm__ __volatile__("nop\n\tnop\n\tnop\n\tnop\n\t");
        uint8_t readHigh = dataBusRead();

        dataBusOutput(0x00u);
        __asm__ __volatile__("nop\n\tnop\n\tnop\n\tnop\n\t");
        uint8_t readLow = dataBusRead();

        dataBusRelease();

        bool highOK = (readHigh & pattern) != 0;
        bool lowOK  = (readLow  & pattern) == 0;
        bool fail   = !highOK || !lowOK;

        Serial.print(F("  DQ"));
        Serial.print(bit);
        Serial.print(F(" (D"));
        Serial.print((uint8_t)(bit + 2u));
        Serial.print(F("): HI="));
        Serial.print(highOK ? F("OK") : F("FAIL"));
        Serial.print(F("  LO="));
        Serial.print(lowOK  ? F("OK") : F("FAIL"));
        if (fail) {
            Serial.print(F("  <-- check wire on D"));
            Serial.print((uint8_t)(bit + 2u));
            totalFails++;
        }
        Serial.println();
    }
    dataBusRelease();

    // ---- Diag B: control line sanity ----------------------------------------
    Serial.println(F("\n[Diag B] Control line toggle test"));

    static const uint8_t ctrlBits[3]  = { PB2, PB3, PB4 };
    static const char ctrlName0[] PROGMEM = "/RAS (D10)";
    static const char ctrlName1[] PROGMEM = "/CAS (D11)";
    static const char ctrlName2[] PROGMEM = "/WE  (D12)";
    static const char * const ctrlNames[3] PROGMEM = {
        ctrlName0, ctrlName1, ctrlName2
    };

    for (uint8_t i = 0; i < 3; i++)
    {
        uint8_t b = ctrlBits[i];

        PORTB &= ~(1u << b);
        __asm__ __volatile__("nop\n\tnop\n\tnop\n\tnop\n\t");
        bool low  = !(PINB & (1u << b));

        PORTB |=  (1u << b);
        __asm__ __volatile__("nop\n\tnop\n\tnop\n\tnop\n\t");
        bool high = (PINB & (1u << b));

        Serial.print(F("  "));
        Serial.print((const __FlashStringHelper*)pgm_read_ptr(&ctrlNames[i]));
        Serial.print(F(": LO="));
        Serial.print(low  ? F("OK") : F("FAIL"));
        Serial.print(F("  HI="));
        Serial.print(high ? F("OK") : F("FAIL"));
        if (!low || !high) {
            Serial.print(F("  <-- FAULT ON THIS LINE"));
            totalFails++;
        }
        Serial.println();
    }

    // ---- Diag C: single-cell write/read -------------------------------------
    Serial.println(F("\n[Diag C] Single-cell write/read at address 0"));
    Serial.println(F("  If Diag A passed but this fails, suspect:"));
    Serial.println(F("  /OE floating, /RAS or /CAS not reaching DRAM,"));
    Serial.println(F("  or address wiring fault on the 74HC595 chain."));

    static const uint8_t cellPats[] = { 0x00u, 0x55u, 0xAAu, 0xFFu };
    for (uint8_t i = 0; i < 4; i++)
    {
        uint8_t pat = cellPats[i];
        memWrite(0, pat);
        uint8_t got = memRead(0);
        bool ok = (got == pat);

        Serial.print(F("  Write "));
        printHexByte(pat);
        Serial.print(F("  read "));
        printHexByte(got);
        Serial.print(F("  "));
        Serial.print(ok ? F("[OK]") : F("[FAIL]"));
        if (!ok) {
            uint8_t diff = pat ^ got;
            Serial.print(F("  bad bits:"));
            for (uint8_t b = 0; b < 8; b++) {
                if (diff & (1u << b)) {
                    Serial.print(F(" DQ"));
                    Serial.print(b);
                }
            }
            totalFails++;
        }
        Serial.println();
    }

    // Heuristic: if all reads are 0xFF, /OE is almost certainly floating.
    memWrite(0, 0x00u);
    if (memRead(0) == 0xFFu) {
        Serial.println(F("\n  *** All reads return 0xFF ***"));
        Serial.println(F("  Most likely: DRAM /OE (pin 14) not tied to GND."));
        Serial.println(F("  The output buffer stays disabled. Check this first."));
    }

    // ---- Diag D: walking address test ---------------------------------------
    Serial.println(F("\n[Diag D] Walking address test (addresses 0 to ADDR_MAX-1)"));
    Serial.print(F("  Testing "));
    Serial.print(ADDR_MAX);
    Serial.println(F(" locations. Failures indicate address wiring faults."));

    // Write pass — pause ISR and use manual refresh bursts.
    for (uint16_t a = 0; a < ADDR_MAX; a++) {
        memWrite(a, (uint8_t)(a & 0xFFu));
        if ((a & 0xFFu) == 0) manualRefreshBurst();
    }

    // Read/verify pass.
    uint8_t addrFails = 0;
    for (uint16_t a = 0; a < ADDR_MAX; a++)
    {
        uint8_t exp = (uint8_t)(a & 0xFFu);
        uint8_t got = memRead(a);
        if ((a & 0xFFu) == 0) manualRefreshBurst();

        if (got != exp)
        {
            Serial.print(F("  FAIL addr=0x")); Serial.print(a, HEX);
            Serial.print(F("  exp="));         printHexByte(exp);
            Serial.print(F("  got="));         printHexByte(got);
            Serial.println();
            totalFails++;
            if (++addrFails >= 8) {
                Serial.println(F("  (too many address errors, stopping Diag D)"));
                break;
            }
        }
    }
    if (addrFails == 0)
        Serial.println(F("  All locations OK."));

    // ---- Summary ------------------------------------------------------------
    Serial.println(F("\n------------------------------------"));
    if (totalFails == 0) {
        Serial.println(F("All diagnostics PASSED."));
    } else {
        Serial.print(totalFails);
        Serial.println(F(" diagnostic failure(s). Fix reported faults"));
        Serial.println(F("and re-run before attempting the March test."));
    }
    Serial.println(F("------------------------------------"));
}

static void runMarchTest()
{
    static const uint8_t patterns[] = { 0x00u, 0xFFu, 0x55u, 0xAAu };
    const uint8_t nPat = (uint8_t)(sizeof(patterns) / sizeof(patterns[0]));
    uint32_t totalErr  = 0;
    bool done          = false;

    Serial.println(F("\n[March-C- test starting]"));
    Serial.println(F("Patterns: 0x00  0xFF  0x55  0xAA"));
    Serial.println(F("One dot = 4096 addresses\n"));

    for (uint8_t pi = 0; pi < nPat && !done; pi++)
    {
        uint8_t pat = patterns[pi];
        uint8_t inv = (uint8_t)~pat;

        Serial.print(F("Pattern "));
        printHexByte(pat);
        Serial.println(':');

        // Phase 1: write pat ascending
        Serial.print(F("  Write  fwd  "));
        for (uint32_t a = 0; a < TOTAL_BYTES; a++) {
            memWrite(a, pat);
            if ((a & 0xFFu)   == 0) manualRefreshBurst();
            if ((a & 0x0FFFu) == 0) Serial.print('.');
        }
        Serial.println();

        // Phase 2: verify pat then write inv, ascending
        Serial.print(F("  Verify fwd  "));
        for (uint32_t a = 0; a < TOTAL_BYTES && !done; a++) {
            uint8_t got = memRead(a);
            if ((a & 0xFFu) == 0) manualRefreshBurst();
            if (got != pat) {
                Serial.println();
                Serial.print(F("  !! FAIL addr=0x")); Serial.print(a, HEX);
                Serial.print(F("  exp="));             printHexByte(pat);
                Serial.print(F("  got="));             printHexByte(got);
                Serial.println();
                if (++totalErr >= 16) {
                    Serial.println(F("  (too many errors, aborting)"));
                    done = true;
                }
            }
            if (!done) {
                memWrite(a, inv);
                if ((a & 0x0FFFu) == 0) Serial.print('.');
            }
        }
        Serial.println();

        // Phase 3: verify inv descending
        if (!done) {
            Serial.print(F("  Verify rev  "));
            for (int32_t a = (int32_t)TOTAL_BYTES - 1; a >= 0 && !done; a--) {
                uint8_t got = memRead((uint32_t)a);
                if (((uint32_t)a & 0xFFu) == 0) manualRefreshBurst();
                if (got != inv) {
                    Serial.println();
                    Serial.print(F("  !! FAIL addr=0x")); Serial.print((uint32_t)a, HEX);
                    Serial.print(F("  exp="));             printHexByte(inv);
                    Serial.print(F("  got="));             printHexByte(got);
                    Serial.println();
                    if (++totalErr >= 16) {
                        Serial.println(F("  (too many errors, aborting)"));
                        done = true;
                    }
                }

                if (((uint32_t)a & 0x0FFFu) == 0) Serial.print('.');
            }
            Serial.println();
            if (!done) Serial.println(F("  Pattern OK."));
        }
    }

    Serial.println();
    if (totalErr == 0)
        Serial.println(F("*** ALL TESTS PASSED -- chips appear healthy ***"));
    else {
        Serial.print(totalErr);
        Serial.println(F(" error(s) found -- chip has faults."));
    }
    Serial.print(F("Total bytes tested: "));
    Serial.println(TOTAL_BYTES);
}

// ---------------------------------------------------------------------------
//  setup()
// ---------------------------------------------------------------------------
void setup()
{
    Serial.begin(9600);

    // Control lines — deasserted (HIGH) at startup
    pinMode(PIN_RAS, OUTPUT); digitalWrite(PIN_RAS, HIGH);
    pinMode(PIN_CAS, OUTPUT); digitalWrite(PIN_CAS, HIGH);
    pinMode(PIN_WE,  OUTPUT); digitalWrite(PIN_WE,  HIGH);

    // 595 lines
    pinMode(PIN_CLK, OUTPUT); digitalWrite(PIN_CLK, LOW);
    pinMode(PIN_DAT, OUTPUT); digitalWrite(PIN_DAT, LOW);
    pinMode(PIN_LAT, OUTPUT); digitalWrite(PIN_LAT, LOW);

    // Data bus — high-impedance at startup
    dataBusRelease();

    delay(2);

    for (uint8_t i = 0; i < 8; i++) {
        fast595addr(0);
        RAS_LO();
        __asm__ __volatile__("nop\n\tnop\n\tnop\n\t");
        RAS_HI();
        __asm__ __volatile__("nop\n\tnop\n\tnop\n\t");
    }

    initRefreshTimer();

    Serial.println(F("\nTMS44C256 DRAM Tester ready."));
    Serial.println(F("TIP: Run option 4 (diagnostics) first if you see"));
    Serial.println(F("     all-0xFF reads or immediate March test failures."));
}

// ---------------------------------------------------------------------------
//  loop()
// ---------------------------------------------------------------------------
void loop()
{
    printMenu();

    char choice = readChoice();
    Serial.println(choice);

    // ---- READ ---------------------------------------------------------------
    if (choice == '1')
    {
        Serial.print(F("Enter address (0 to "));
        Serial.print(TOTAL_BYTES - 1u);
        Serial.println(F("):"));

        uint32_t addr = readDecimalU32();
        if (addr >= TOTAL_BYTES) {
            Serial.println(F("  Error: address out of range."));
            return;
        }

        uint8_t val = memRead(addr);

        Serial.print(F("  Address : 0x")); Serial.print(addr, HEX);
        Serial.print(F(" ("));             Serial.print(addr, DEC);
        Serial.println(F(")"));
        Serial.print(F("  Value   : "));   printHexByte(val);
        Serial.print(F(" / "));            Serial.print(val, DEC);
        Serial.print(F(" / 0b"));          Serial.println(val, BIN);
    }

    // ---- WRITE --------------------------------------------------------------
    else if (choice == '2')
    {
        Serial.print(F("Enter address (0 to "));
        Serial.print(TOTAL_BYTES - 1u);
        Serial.println(F("):"));

        uint32_t addr = readDecimalU32();
        if (addr >= TOTAL_BYTES) {
            Serial.println(F("  Error: address out of range."));
            return;
        }

        Serial.println(F("Enter data byte (hex, e.g. A5 or 0xA5):"));
        uint8_t data = readHexU8();

        memWrite(addr, data);
        uint8_t verify = memRead(addr);

        Serial.print(F("  Written  "));
        printHexByte(data);
        Serial.print(F(" to 0x"));
        Serial.println(addr, HEX);
        Serial.print(F("  Readback "));
        printHexByte(verify);
        if (verify == data)
            Serial.println(F("  [MATCH]"));
        else {
            Serial.print(F("  [MISMATCH -- expected "));
            printHexByte(data);
            Serial.println(F("]"));
        }
    }

    // ---- MARCH TEST ---------------------------------------------------------
    else if (choice == '3')
    {
        Serial.println(F("Full March-C- test -- takes several minutes."));
        Serial.println(F("Do NOT reset the board during the test."));
        unsigned long t0 = millis();
        runMarchTest();
        unsigned long elapsed = millis() - t0;
        Serial.print(F("Elapsed: "));
        Serial.print(elapsed / 1000UL);
        Serial.print(F("s ("));
        Serial.print(elapsed);
        Serial.println(F(" ms)"));
    }

    // ---- DIAGNOSTICS --------------------------------------------------------
    else if (choice == '4')
    {
        runDiagnostics();
    }

    // ---- INVALID INPUT ------------------------------------------------------
    else
    {
        Serial.print(F("  '"));
        Serial.print(choice);
        Serial.println(F("' is not valid. Enter 1, 2, 3 or 4."));
    }
}
