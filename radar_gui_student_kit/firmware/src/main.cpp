// =============================================================================
// Feather M4 Express - ADC Streamer
// =============================================================================
// Reads A0 and/or A1 at a precise rate using a hardware timer ISR (TC3), pushes
// samples into a lock-free ring buffer, and streams them out the USB CDC port
// as binary frames in the main loop.
//
// HOST <-> DEVICE PROTOCOL (over USB serial @ 115200, but CDC ignores baud):
//
//   Host -> Device (ASCII commands, terminated by '\n'):
//     START             begin streaming at the current rate and channel mode
//     STOP              stop streaming
//     RATE <hz>         set sample rate in Hz (10 .. 50000)
//     CHAN <mode>       set channel mode: A0 | A1 | BOTH
//     PING              device replies "PONG\n"
//     STATUS            re-emit the boot INFO line with current shield flags
//
//   Shield I2C commands (blocked while streaming - reply "ERR busy"):
//     I2CSCAN           scan bus; device replies "SCAN <hex> <hex> ..."
//     ADCR <ch>         read ADS1015 single-ended channel 0..3
//                       device replies "ADC <ch> <mv>" (signed integer millivolts)
//     MADCR <ch>        read Feather M4 onboard ADC pin A2..A5 (ch = 2..5)
//                       device replies "MADC <ch> <mv>" (unsigned millivolts,
//                       Vref = 3.3 V rail)
//     DACW <ch> <code>  write MCP4728 channel 0..3 with 12-bit code 0..4095
//                       device replies "OK DAC <ch> <code>"
//
//   Device -> Host (mixed):
//     ASCII status lines (always end with '\n'):
//        "OK START\n", "OK STOP\n", "OK RATE <hz>\n", "OK CHAN <mode>\n",
//        "OK DAC <ch> <code>\n", "SCAN <hex...>\n", "ADC <ch> <mv>\n",
//        "MADC <ch> <mv>\n",
//        "PONG\n", "ERR <msg>\n", "INFO <msg>\n"
//     Binary sample frames (only while streaming):
//        Each frame is 7 bytes:
//          [0xAA] [0x55] [seq_lo] [seq_hi] [chan] [sample_lo] [sample_hi]
//        - 0xAA 0x55  : sync marker
//        - seq        : uint16, increments every ISR tick, wraps freely.
//                       In BOTH mode both channels of a pair share the same
//                       seq; host uses that to align them.
//        - chan       : 0 = A0, 1 = A1
//        - sample     : uint16, 12-bit ADC value (0..4095) right-justified
//
// Why binary?  At higher rates ASCII formatting becomes the bottleneck and
// alignment between samples and timestamps gets fuzzy.
// =============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <Adafruit_MCP4728.h>

// ---------- Configuration ----------
static const uint8_t  ADC_PIN_A0       = A0;
static const uint8_t  ADC_PIN_A1       = A1;
static const uint32_t DEFAULT_RATE_HZ  = 2000;
static const uint32_t MIN_RATE_HZ      = 10;
static const uint32_t MAX_RATE_HZ      = 50000;   // generous; USB CDC handles it
static const size_t   RING_SIZE        = 4096;    // power of two, ~1s in BOTH @ 2k

// Frame markers
static const uint8_t SYNC0 = 0xAA;
static const uint8_t SYNC1 = 0x55;
static const size_t  FRAME_LEN = 7;

// Channel mode
enum ChanMode : uint8_t { MODE_A0 = 0, MODE_A1 = 1, MODE_BOTH = 2 };

// ---------- Ring buffer (single-producer/single-consumer, lock-free) ----------
// Producer = TC3 ISR, consumer = loop().  Power-of-two size so we can mask.
struct Sample {
    uint16_t seq;
    uint8_t  chan;      // 0 = A0, 1 = A1
    uint16_t value;
};

static volatile Sample   g_ring[RING_SIZE];
static volatile uint32_t g_head = 0;   // written by ISR
static volatile uint32_t g_tail = 0;   // written by loop
static volatile uint32_t g_dropped = 0;
static volatile uint16_t g_seq = 0;

static inline uint32_t ring_count() {
    return (g_head - g_tail) & (RING_SIZE - 1);
}

// ---------- State ----------
static bool             g_streaming = false;
static uint32_t         g_rate_hz   = DEFAULT_RATE_HZ;
static volatile uint8_t g_mode      = MODE_A0;

// ---------- Shield I2C peripherals ----------
static Adafruit_ADS1015 g_ads;
static Adafruit_MCP4728 g_dac;
static bool g_ads_ok  = false;
static bool g_dac_ok  = false;
static bool g_bus_ok  = false;   // I2C pre-flight result, kept for STATUS
static bool g_skipped = false;   // RCAUSE.WDT latched -> I2C init skipped

// Forward decl: defined near the end of the file (after setup) but referenced
// earlier by the STATUS branch in handle_command().
static void send_status_line();
static const MCP4728_channel_t DAC_CHANS[4] = {
    MCP4728_CHANNEL_A, MCP4728_CHANNEL_B,
    MCP4728_CHANNEL_C, MCP4728_CHANNEL_D,
};

// =============================================================================
// SAMD51 timer setup - TC3 in match-frequency mode
// =============================================================================
// We clock TC3 from GCLK1 (which CircuitPython/Arduino-SAMD configures at
// 48 MHz on the Feather M4), divide by 16 -> 3 MHz tick, then set CC0 so the
// timer overflows at the requested sample rate.  3 MHz / rate_hz fits in 16
// bits down to ~46 Hz, which covers our usable range; for very low rates we
// bump the prescaler.

static void timer_stop() {
    TC3->COUNT16.CTRLA.bit.ENABLE = 0;
    while (TC3->COUNT16.SYNCBUSY.bit.ENABLE);
}

static void timer_start(uint32_t hz) {
    timer_stop();

    // Pick prescaler so the compare value fits in 16 bits.
    // GCLK1 = 48 MHz on the Feather M4 Arduino core.
    const uint32_t gclk_hz = 48000000UL;
    struct { uint16_t div; uint8_t bits; } presc[] = {
        {   1, TC_CTRLA_PRESCALER_DIV1_Val   },
        {   2, TC_CTRLA_PRESCALER_DIV2_Val   },
        {   4, TC_CTRLA_PRESCALER_DIV4_Val   },
        {   8, TC_CTRLA_PRESCALER_DIV8_Val   },
        {  16, TC_CTRLA_PRESCALER_DIV16_Val  },
        {  64, TC_CTRLA_PRESCALER_DIV64_Val  },
        { 256, TC_CTRLA_PRESCALER_DIV256_Val },
        {1024, TC_CTRLA_PRESCALER_DIV1024_Val},
    };
    uint8_t  presc_bits = TC_CTRLA_PRESCALER_DIV16_Val;
    uint32_t cc = 0;
    for (auto& p : presc) {
        uint32_t tick_hz = gclk_hz / p.div;
        uint32_t candidate = tick_hz / hz;
        if (candidate >= 2 && candidate <= 0xFFFF) {
            presc_bits = p.bits;
            cc = candidate - 1;
            break;
        }
    }
    if (cc == 0) {                       // fallback - shouldn't happen in range
        presc_bits = TC_CTRLA_PRESCALER_DIV1024_Val;
        cc = (gclk_hz / 1024 / hz) - 1;
    }

    // Enable GCLK1 -> TC3
    GCLK->PCHCTRL[TC3_GCLK_ID].reg = GCLK_PCHCTRL_GEN_GCLK1 | GCLK_PCHCTRL_CHEN;
    while (!(GCLK->PCHCTRL[TC3_GCLK_ID].reg & GCLK_PCHCTRL_CHEN));

    // Reset TC3
    TC3->COUNT16.CTRLA.bit.SWRST = 1;
    while (TC3->COUNT16.SYNCBUSY.bit.SWRST);

    TC3->COUNT16.CTRLA.reg =
          TC_CTRLA_MODE_COUNT16
        | TC_CTRLA_PRESCALER(presc_bits)
        | TC_CTRLA_PRESCSYNC_PRESC;

    TC3->COUNT16.WAVE.reg = TC_WAVE_WAVEGEN_MFRQ;   // match-frequency: CC0 = TOP
    TC3->COUNT16.CC[0].reg = (uint16_t)cc;
    while (TC3->COUNT16.SYNCBUSY.bit.CC0);

    TC3->COUNT16.INTENSET.reg = TC_INTENSET_OVF;
    NVIC_SetPriority(TC3_IRQn, 1);
    NVIC_EnableIRQ(TC3_IRQn);

    TC3->COUNT16.CTRLA.bit.ENABLE = 1;
    while (TC3->COUNT16.SYNCBUSY.bit.ENABLE);
}

// =============================================================================
// ISR - reads one or both ADCs and pushes samples
// =============================================================================
static inline void ring_push(uint16_t seq, uint8_t chan, uint16_t value) {
    uint32_t head = g_head;
    uint32_t next = (head + 1) & (RING_SIZE - 1);
    if (next == g_tail) {
        g_dropped++;                     // consumer fell behind - drop
    } else {
        g_ring[head].seq   = seq;
        g_ring[head].chan  = chan;
        g_ring[head].value = value;
        g_head = next;
    }
}

void TC3_Handler() {
    if (TC3->COUNT16.INTFLAG.bit.OVF) {
        TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_OVF;

        // analogRead is ~5 us on SAMD51 at default settings.  In BOTH mode we
        // do two back-to-back reads -> ~10 us in-ISR budget, which caps the
        // per-channel rate around 25 kHz.  Well above baseband IQ needs.
        uint8_t  mode = g_mode;
        uint16_t seq  = g_seq;

        if (mode == MODE_A0 || mode == MODE_BOTH) {
            ring_push(seq, 0, (uint16_t)analogRead(ADC_PIN_A0));
        }
        if (mode == MODE_A1 || mode == MODE_BOTH) {
            ring_push(seq, 1, (uint16_t)analogRead(ADC_PIN_A1));
        }
        g_seq++;
    }
}

// =============================================================================
// ASCII command parser
// =============================================================================
static char     g_cmd_buf[64];
static uint8_t  g_cmd_len = 0;

static void send_ok(const char* msg)   { Serial.print("OK ");   Serial.println(msg); }
static void send_err(const char* msg)  { Serial.print("ERR ");  Serial.println(msg); }
static void send_info(const char* msg) { Serial.print("INFO "); Serial.println(msg); }

static void start_stream() {
    if (g_streaming) { send_ok("START"); return; }
    noInterrupts();
    g_head = g_tail = 0;
    g_seq = 0;
    g_dropped = 0;
    interrupts();
    timer_start(g_rate_hz);
    g_streaming = true;
    send_ok("START");
}

static void stop_stream() {
    if (!g_streaming) { send_ok("STOP"); return; }
    timer_stop();
    g_streaming = false;
    send_ok("STOP");
    char buf[48];
    snprintf(buf, sizeof(buf), "dropped=%lu", (unsigned long)g_dropped);
    send_info(buf);
}

static void set_rate(uint32_t hz) {
    if (hz < MIN_RATE_HZ || hz > MAX_RATE_HZ) {
        send_err("rate out of range");
        return;
    }
    g_rate_hz = hz;
    if (g_streaming) {
        timer_start(g_rate_hz);          // retune live
    }
    char buf[24];
    snprintf(buf, sizeof(buf), "RATE %lu", (unsigned long)g_rate_hz);
    send_ok(buf);
}

static void set_chan(const char* arg) {
    uint8_t new_mode;
    if      (!strcmp(arg, "A0"))   new_mode = MODE_A0;
    else if (!strcmp(arg, "A1"))   new_mode = MODE_A1;
    else if (!strcmp(arg, "BOTH")) new_mode = MODE_BOTH;
    else { send_err("bad chan"); return; }
    // Atomic on 8-bit write; ISR reads it once per tick.
    g_mode = new_mode;
    char buf[24];
    snprintf(buf, sizeof(buf), "CHAN %s", arg);
    send_ok(buf);
}

// =============================================================================
// Shield: I2C scan, ADS1015 read, MCP4728 write
// =============================================================================
// These are ASCII-only, done outside streaming.  Serial output would collide
// with the binary frame stream, and an I2C transaction blocks long enough to
// overflow the ring buffer, so we reject them while g_streaming.

static void do_i2c_scan() {
    char line[8 + 127 * 3];
    size_t n = 0;
    n += snprintf(line + n, sizeof(line) - n, "SCAN");
    for (uint8_t addr = 1; addr < 127; ++addr) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0 && n + 4 < sizeof(line)) {
            n += snprintf(line + n, sizeof(line) - n, " %02X", addr);
        }
    }
    Serial.println(line);
}

static void do_adc_read(uint8_t ch) {
    if (!g_ads_ok) { send_err("no adc"); return; }
    if (ch > 3)    { send_err("bad adc ch"); return; }
    int16_t raw = g_ads.readADC_SingleEnded(ch);
    // computeVolts() handles gain + the 4-bit shift ADS1015 uses in this
    // library.  Convert to signed millivolts for a clean integer wire format.
    int mv = (int)lroundf(g_ads.computeVolts(raw) * 1000.0f);
    char buf[32];
    snprintf(buf, sizeof(buf), "ADC %u %d", ch, mv);
    Serial.println(buf);
}

static void do_m4_adc_read(uint8_t ch) {
    // Onboard SAMD51 ADC via analogRead().  Only A2..A5 are exposed here;
    // A0 and A1 belong to the streaming ISR and would fight it if read now.
    if (ch < 2 || ch > 5) { send_err("bad m4 adc ch"); return; }
    uint8_t pin;
    switch (ch) {
        case 2: pin = A2; break;
        case 3: pin = A3; break;
        case 4: pin = A4; break;
        default: pin = A5; break;
    }
    uint16_t raw = (uint16_t)analogRead(pin);   // 12-bit, 0..4095
    // Vref = VDDANA = 3.3 V rail on Feather M4 Express.  Integer mV scaling
    // keeps the wire format uniform with ADCR replies.
    int mv = (int)(((int32_t)raw * 3300) / 4095);
    char buf[32];
    snprintf(buf, sizeof(buf), "MADC %u %d", ch, mv);
    Serial.println(buf);
}

static void do_dac_write(uint8_t ch, uint16_t code) {
    if (!g_dac_ok) { send_err("no dac"); return; }
    if (ch > 3)    { send_err("bad dac ch"); return; }
    if (code > 4095) code = 4095;
    // VREF = VDD, gain = 1x -> full-scale = VDD (nominally 3.3 V, ~4.1 V on
    // some Feather M4 rails).  Matches the reference shield GUI.
    g_dac.setChannelValue(DAC_CHANS[ch], code,
                          MCP4728_VREF_VDD, MCP4728_GAIN_1X);
    char buf[32];
    snprintf(buf, sizeof(buf), "DAC %u %u", ch, code);
    send_ok(buf);
}

static void handle_command(char* line) {
    // Trim trailing whitespace
    for (int i = strlen(line) - 1; i >= 0 && (line[i] == '\r' || line[i] == ' '); --i) {
        line[i] = 0;
    }
    if (!line[0]) return;

    if (!strcmp(line, "PING"))        Serial.println("PONG");
    else if (!strcmp(line, "STATUS")) send_status_line();
    else if (!strcmp(line, "START")) start_stream();
    else if (!strcmp(line, "STOP"))  stop_stream();
    else if (!strncmp(line, "RATE ", 5)) {
        char* end = nullptr;
        long hz = strtol(line + 5, &end, 10);
        if (end == line + 5) send_err("bad rate");
        else                 set_rate((uint32_t)hz);
    } else if (!strncmp(line, "CHAN ", 5)) {
        set_chan(line + 5);
    } else if (!strcmp(line, "I2CSCAN")) {
        if (g_streaming) { send_err("busy"); return; }
        do_i2c_scan();
    } else if (!strncmp(line, "ADCR ", 5)) {
        if (g_streaming) { send_err("busy"); return; }
        char* end = nullptr;
        long ch = strtol(line + 5, &end, 10);
        if (end == line + 5) send_err("bad adc ch");
        else                 do_adc_read((uint8_t)ch);
    } else if (!strncmp(line, "MADCR ", 6)) {
        if (g_streaming) { send_err("busy"); return; }
        char* end = nullptr;
        long ch = strtol(line + 6, &end, 10);
        if (end == line + 6) send_err("bad m4 adc ch");
        else                 do_m4_adc_read((uint8_t)ch);
    } else if (!strncmp(line, "DACW ", 5)) {
        if (g_streaming) { send_err("busy"); return; }
        char* end = nullptr;
        long ch = strtol(line + 5, &end, 10);
        if (end == line + 5) { send_err("bad dac ch"); return; }
        long code = strtol(end, &end, 10);
        do_dac_write((uint8_t)ch, (uint16_t)code);
    } else {
        send_err("unknown command");
    }
}

static void poll_serial_in() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n') {
            g_cmd_buf[g_cmd_len] = 0;
            handle_command(g_cmd_buf);
            g_cmd_len = 0;
        } else if (g_cmd_len < sizeof(g_cmd_buf) - 1) {
            g_cmd_buf[g_cmd_len++] = c;
        } else {
            g_cmd_len = 0;               // overrun - reset
        }
    }
}

// Pre-flight I2C bus check.  A bad shield (stuck slave holding SDA/SCL low,
// short to GND, etc.) can hang Wire.begin() or the library begin() calls
// forever, killing the entire firmware.  This runs BEFORE Wire takes over
// the pins: it puts SDA/SCL into INPUT_PULLUP and reads them.  Anything held
// low means the bus is not usable.  If only SDA is low we try the standard
// 9-clock recovery to release a stuck slave.  Returns false if the bus is
// unusable; caller should skip Wire.begin() entirely in that case.
static bool i2c_bus_healthy() {
    pinMode(SDA, INPUT_PULLUP);
    pinMode(SCL, INPUT_PULLUP);
    delayMicroseconds(200);

    if (digitalRead(SCL) == LOW) return false;   // SCL stuck - unrecoverable

    if (digitalRead(SDA) == LOW) {
        for (int i = 0; i < 9 && digitalRead(SDA) == LOW; i++) {
            pinMode(SCL, OUTPUT);
            digitalWrite(SCL, LOW);
            delayMicroseconds(5);
            pinMode(SCL, INPUT_PULLUP);
            delayMicroseconds(5);
        }
        if (digitalRead(SDA) == LOW) return false;
    }
    return true;
}

// Watchdog timer helpers.  SAMD51's WDT is clocked by OSCULP32K/32 = 1024 Hz,
// always running, no GCLK setup required.  Used to bound any single I2C init
// call: if it hangs longer than the timeout, the WDT fires a full system
// reset.  RCAUSE.WDT is set on the next boot, which we check to skip I2C
// entirely and get to the main loop.
static void wdt_arm(uint8_t per_val) {
    WDT->CTRLA.reg = 0;
    while (WDT->SYNCBUSY.reg);
    WDT->CONFIG.reg = WDT_CONFIG_PER(per_val);
    WDT->CTRLA.reg = WDT_CTRLA_ENABLE;
    while (WDT->SYNCBUSY.reg);
}
static void wdt_disable() {
    WDT->CTRLA.reg = 0;
    while (WDT->SYNCBUSY.reg);
}
static void wdt_pet() {
    WDT->CLEAR.reg = WDT_CLEAR_CLEAR_KEY_Val;
}

// =============================================================================
// Main loop - drain ring buffer to USB
// =============================================================================
void setup() {
    analogReadResolution(12);            // 0..4095
    Serial.begin(115200);                // baud ignored on native USB CDC
    // Don't block on `while (!Serial)` - we want to run headless too.
    pinMode(LED_BUILTIN, OUTPUT);

    // Shield I2C bus: MCP4728 DAC + ADS1015 ADC.  Two-layer defense so a
    // bad shield can never hang setup():
    //   1. Bus pre-flight (i2c_bus_healthy) catches SDA/SCL held low.
    //   2. If pre-flight passes, arm the WDT around each Wire/library call.
    //      A hang trips WDT -> full reset -> RCAUSE.WDT is set on the next
    //      boot -> we skip I2C entirely.  POR (unplug/replug) clears
    //      RCAUSE, so fixing the shield and replugging re-tries cleanly.
    // On success or skip, g_ads_ok/g_dac_ok reflect reality; ADCR/DACW
    // already reply "ERR no adc"/"ERR no dac" when those flags are false.
    g_skipped = (RSTC->RCAUSE.reg & RSTC_RCAUSE_WDT) != 0;
    g_bus_ok  = false;

    if (!g_skipped) {
        g_bus_ok = i2c_bus_healthy();
        if (g_bus_ok) {
            wdt_arm(WDT_CONFIG_PER_CYC4096_Val);   // ~4 s budget per step
            Wire.begin();
            wdt_pet();
            Wire.setClock(400000);
            wdt_pet();
            g_ads_ok = g_ads.begin();
            wdt_pet();
            if (g_ads_ok) g_ads.setGain(GAIN_ONE);
            wdt_pet();
            g_dac_ok = g_dac.begin();
            wdt_disable();
        }
    }

    send_status_line();
}

// Emits the same INFO line the boot path uses.  Called at boot AND on
// demand from the STATUS command, so the GUI can re-fetch shield state
// after the fact (boot-time output is dropped by USB CDC if no host is
// attached yet).
static void send_status_line() {
    char buf[96];
    snprintf(buf, sizeof(buf),
             "Feather M4 ADC streamer ready; bus=%d ads=%d dac=%d skip=%d",
             g_bus_ok, g_ads_ok, g_dac_ok, g_skipped);
    send_info(buf);
}

void loop() {
    poll_serial_in();

    if (g_streaming) {
        // Drain in chunks - one Serial.write per chunk is much faster than
        // per-sample writes.
        uint8_t  buf[64 * FRAME_LEN];
        size_t   n = 0;
        while (g_tail != g_head && n + FRAME_LEN <= sizeof(buf)) {
            Sample s = { g_ring[g_tail].seq,
                         g_ring[g_tail].chan,
                         g_ring[g_tail].value };
            g_tail = (g_tail + 1) & (RING_SIZE - 1);
            buf[n++] = SYNC0;
            buf[n++] = SYNC1;
            buf[n++] = (uint8_t)(s.seq & 0xFF);
            buf[n++] = (uint8_t)(s.seq >> 8);
            buf[n++] = s.chan;
            buf[n++] = (uint8_t)(s.value & 0xFF);
            buf[n++] = (uint8_t)(s.value >> 8);
        }
        if (n) Serial.write(buf, n);
    }

    // Heartbeat LED so you can see the device is alive
    static uint32_t last_blink = 0;
    uint32_t now = millis();
    if (now - last_blink >= (g_streaming ? 100 : 500)) {
        last_blink = now;
        digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    }
}
