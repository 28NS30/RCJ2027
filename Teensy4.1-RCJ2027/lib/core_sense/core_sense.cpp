#include <core_sense.h>
#include <EEPROM.h>
#include <ball_link.h>

// Out 1-20 on the 2026-11 board, as in upstream's src/ir_sensing.cpp
const uint8_t IR_PINS[IR_COUNT] = {
    12, 11, 10,  9,  8,  7,  6,  5,  4,  3, // out 1  - 10
     2, 23, 22, 21, 30, 29, 39, 38, 32, 33  // out 11 - 20
};
uint16_t irValue[IR_COUNT];
uint16_t irSamples = 0;

// About 2 ball pulse cycles (roughly 833 us each), so every window contains at
// least one full burst wherever it starts.
static const uint32_t IR_WINDOW_US = 1667;

uint16_t lsRaw[32];
uint16_t avg_ls[32];
uint32_t lineState = 0xFFFFFFFF;

ActHeading actHeading;

// Reads what the act board has sent and keeps the newest gyro heading
void update_act_link() {
    static ball_link::Parser parser;
    static bool received = false;
    while (ACT_LINK.available()) {
        if (!parser.feed(ACT_LINK.read()) || parser.type() != ball_link::MSG_HEADING) continue;
        float heading;
        if (!ball_link::decodeHeading(parser.payload(), parser.length(), &heading)) continue;
        actHeading.heading = heading;
        actHeading.ms = millis();
        received = true;
    }
    actHeading.fresh = received && millis() - actHeading.ms < 50;
}

void core_sense_init() {
    Serial.begin(115200);
    ACT_LINK.begin(ball_link::BAUD);
    pinMode(LINE_SCAN_BUTTON, INPUT_PULLUP);
    for (int i = 0; i < IR_COUNT; i++) {
        pinMode(IR_PINS[i], INPUT);
    }
    pinMode(PIN_0, OUTPUT);
    pinMode(PIN_1, OUTPUT);
    set_line_flag(false);
    pinMode(LS_BRIGHTNESS, OUTPUT);
    analogWriteFrequency(LS_BRIGHTNESS, 20000); // 20 kHz, as in src/line_sensing.cpp (was 200 kHz)

    pinMode(LS_S0, OUTPUT);
    pinMode(LS_S1, OUTPUT);
    pinMode(LS_S2, OUTPUT);
    pinMode(LS_S3, OUTPUT);
    pinMode(LED_BUILTIN, OUTPUT);
    pinMode(LS_M1, INPUT);

    // Load thresholds saved by calibrate_line_sensor(); erased EEPROM reads 0xFFFF
    EEPROM.get(0, avg_ls);
    if (avg_ls[0] == 0xFFFF) {
        for (int i = 0; i < 32; i++) avg_ls[i] = 512;
    }
}

// Count LOW samples on each sensor over about 2 ball pulse cycles
void update_ball_sensor() {
    for (int i = 0; i < IR_COUNT; i++) irValue[i] = 0;
    irSamples = 0;

    uint32_t start = micros();
    while (micros() - start < IR_WINDOW_US) {
        for (int i = 0; i < IR_COUNT; i++) {
            if (digitalRead(IR_PINS[i]) == LOW) irValue[i]++;
        }
        irSamples++;
    }
}

void fast_update_line_sensor() {
    static uint32_t prevRaw = 0xFFFFFFFF;
    uint32_t rawState       = 0xFFFFFFFF;

    for (uint8_t ch = 0; ch < 16; ch++) {
        digitalWriteFast(LS_S0, (ch >> 0) & 1);
        digitalWriteFast(LS_S1, (ch >> 1) & 1);
        digitalWriteFast(LS_S2, (ch >> 2) & 1);
        digitalWriteFast(LS_S3, (ch >> 3) & 1);
        /*might be allowed to removed*/
        delayMicroseconds(10);

        uint16_t r1 = analogRead(LS_M1);
        // uint16_t r2 = analogRead(LS_M2); // M2 reserved
        lsRaw[ch] = r1;
        // lsRaw[ch + 16] = r2;

        if (r1 < avg_ls[ch])    rawState &= ~(1UL << ch);
        // if (r2 < avg_ls[ch+16]) rawState &= ~(1UL << (ch + 16));
    }

    // Bit clears only if below threshold in this scan AND the previous one
    lineState = prevRaw | rawState;
    prevRaw   = rawState;
}

uint32_t line_channels() {
    const uint32_t inUse = LS_COUNT >= 32 ? 0xFFFFFFFFu : (1u << LS_COUNT) - 1;
    return ~lineState & inUse;
}

void set_line_flag(bool line) {
    digitalWriteFast(PIN_0, line);
    digitalWriteFast(PIN_1, line);
}

// Call every loop after fast_update_line_sensor().
// 1st press: LED13 blinks, record min/max of each sensor
// 2nd press: LED13 off, save avg_ls to EEPROM, show result for 1 s
// Returns true while scanning
bool calibrate_line_sensor() {
    static bool scanning = false;
    static bool lastBtn = HIGH;
    static uint32_t lastPress = 0;
    static uint32_t blinkTimer = 0;
    static uint16_t max_ls[32], min_ls[32];

    bool btn = digitalRead(LINE_SCAN_BUTTON);
    if (lastBtn == HIGH && btn == LOW && millis() - lastPress > 200) { // pressed, 200 ms debounce
        lastPress = millis();
        scanning = !scanning;

        if (scanning) {
            for (int i = 0; i < 32; i++) {
                max_ls[i] = 0;
                min_ls[i] = 0xFFFF;
            }
            Serial.println("Line scan start");
        } else {
            digitalWrite(LED_BUILTIN, LOW);
            for (int i = 0; i < LS_COUNT; i++) {
                avg_ls[i] = min_ls[i] + (max_ls[i] - min_ls[i]) * 0.35f; // weighted average, more weight to min
                Serial.printf("Sensor %d: min=%d, max=%d, avg=%d\n", i, min_ls[i], max_ls[i], avg_ls[i]);
            }
            EEPROM.put(0, avg_ls);
            Serial.println("Line scan saved");
            delay(2000); // keep result on screen
        }
    }
    lastBtn = btn;

    if (scanning) {
        for (int i = 0; i < LS_COUNT; i++) {
            if (lsRaw[i] > max_ls[i]) {
                max_ls[i] = lsRaw[i];
                Serial.printf("%d find max %d\n", i, max_ls[i]);
            }
            if (lsRaw[i] < min_ls[i]) {
                min_ls[i] = lsRaw[i];
                Serial.printf("%d find min %d\n", i, min_ls[i]);
            }
        }

        // Blink LED and print raw data every 50 ms
        if (millis() - blinkTimer > 50) {
            blinkTimer = millis();
            digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
            Serial.print("RAW:");
            for (int i = 0; i < LS_COUNT; i++) {
                Serial.print(' ');
                Serial.print(lsRaw[i]);
            }
            Serial.println();
        }
    }
    return scanning;
}
