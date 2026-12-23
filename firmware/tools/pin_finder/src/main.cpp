#include <Arduino.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace {

constexpr uint32_t kSerialBaud       = 115200;
constexpr uint32_t kReportIntervalMs = 250;
constexpr uint32_t kTestPwmFreqHz    = 2500;
constexpr uint8_t  kTestPwmResBits   = 8;
constexpr uint8_t  kTestPwmDuty      = 90;  // ~35% of 255
constexpr uint8_t  kTestLedcChannel  = 0;
constexpr uint32_t kTestDriveMs      = 250;
constexpr uint32_t kTestPauseMs      = 500;

// 23 safe exposed GPIOs on a 30-pin DOIT ESP32 DEVKIT V1
// Excluded: GPIO 1/3 (UART0 TX0/RX0), GPIO 6..11 (SPI flash), GPIO 0 (unexposed)
constexpr int kSafeGpios[] = {
    2, 4, 5, 12, 13, 14, 15, 16, 17, 18, 19,
    21, 22, 23, 25, 26, 27, 32, 33, 34, 35, 36, 39
};
constexpr size_t kNumGpios = sizeof(kSafeGpios) / sizeof(kSafeGpios[0]);

bool     g_use_pullup = true;
int      g_last_level[kNumGpios];
uint32_t g_edge_count[kNumGpios];
bool     g_seen_as_input[kNumGpios];
uint32_t g_last_report_ms = 0;

char   g_cli_buf[64];
size_t g_cli_len = 0;

int findGpioIndex(int pin) {
    for (size_t i = 0; i < kNumGpios; ++i) {
        if (kSafeGpios[i] == pin) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

void configurePinSafeInput(int pin) {
    if (pin >= 34) {
        pinMode(pin, INPUT);  // GPIO 34/35/36/39 are input-only with no internal pull-ups
    } else {
        pinMode(pin, g_use_pullup ? INPUT_PULLUP : INPUT);
    }
}

void applyInputModeAllAndResync() {
    for (size_t i = 0; i < kNumGpios; ++i) {
        configurePinSafeInput(kSafeGpios[i]);
    }
    delayMicroseconds(50);
    for (size_t i = 0; i < kNumGpios; ++i) {
        g_last_level[i] = digitalRead(kSafeGpios[i]);
        g_edge_count[i] = 0;
    }
}

void printHelp() {
    Serial.println();
    Serial.println("=== ESP32 Pin-Finder Diagnostic Tool (30-pin DOIT DEVKIT V1) ===");
    Serial.println("Commands (newline-terminated):");
    Serial.println("  s                       : Snapshot of all 23 GPIOs (* = seen toggling)");
    Serial.println("  p                       : Toggle INPUT_PULLUP vs plain INPUT on pins < 34");
    Serial.println("  r                       : Reset seen_as_input flags");
    Serial.println("  h                       : Show this help menu");
    Serial.println("  test <ena> <in1> <in2>  : Safe L298N pulse test (2.5 kHz, ~35% duty, 250 ms fwd/rev)");
    Serial.printf("Current input mode (< 34): %s | Batch interval: %lu ms\n",
                  g_use_pullup ? "INPUT_PULLUP" : "INPUT",
                  static_cast<unsigned long>(kReportIntervalMs));
    Serial.println("Spin encoders or press limit switches to see batched edge counts.");
    Serial.println();
}

void printSnapshot() {
    Serial.printf("--- GPIO Snapshot (mode <34: %s) ---\n",
                  g_use_pullup ? "INPUT_PULLUP" : "INPUT");
    for (size_t i = 0; i < kNumGpios; ++i) {
        const int level = digitalRead(kSafeGpios[i]);
        Serial.printf("GPIO%02d=%d%c",
                      kSafeGpios[i],
                      level,
                      g_seen_as_input[i] ? '*' : ' ');
        if ((i + 1) % 6 == 0 || (i + 1) == kNumGpios) {
            Serial.println();
        } else {
            Serial.print("  ");
        }
    }
    Serial.println("(* indicates pin toggled since boot or last 'r')");
}

void runMotorPinTest(int ena, int in1, int in2) {
    const int idx_ena = findGpioIndex(ena);
    const int idx_in1 = findGpioIndex(in1);
    const int idx_in2 = findGpioIndex(in2);

    if (idx_ena < 0 || idx_in1 < 0 || idx_in2 < 0) {
        Serial.printf("[REFUSED] Invalid GPIO(s): ena=%d in1=%d in2=%d (must be in safe 23-GPIO list)\n",
                      ena, in1, in2);
        return;
    }
    if (ena == in1 || ena == in2 || in1 == in2) {
        Serial.printf("[REFUSED] Duplicate GPIO(s): ena=%d in1=%d in2=%d\n", ena, in1, in2);
        return;
    }
    if (ena >= 34 || in1 >= 34 || in2 >= 34) {
        Serial.printf("[REFUSED] GPIO >= 34 is input-only on ESP32: ena=%d in1=%d in2=%d\n",
                      ena, in1, in2);
        return;
    }
    if (g_seen_as_input[idx_ena] || g_seen_as_input[idx_in1] || g_seen_as_input[idx_in2]) {
        Serial.printf("[REFUSED] Pin already seen toggling as input (ena=%d%c, in1=%d%c, in2=%d%c). "
                      "Verify wiring or send 'r' if intentional.\n",
                      ena, g_seen_as_input[idx_ena] ? '*' : ' ',
                      in1, g_seen_as_input[idx_in1] ? '*' : ' ',
                      in2, g_seen_as_input[idx_in2] ? '*' : ' ');
        return;
    }

    Serial.printf("[TEST] Driving L298N: ENA=GPIO%02d IN1=GPIO%02d IN2=GPIO%02d "
                  "(%lu Hz, 8-bit duty %u/255)\n",
                  ena, in1, in2,
                  static_cast<unsigned long>(kTestPwmFreqHz),
                  static_cast<unsigned>(kTestPwmDuty));

    pinMode(in1, OUTPUT);
    pinMode(in2, OUTPUT);
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    const bool attached = ledcAttach(ena, kTestPwmFreqHz, kTestPwmResBits);
    if (!attached) {
        Serial.printf("[ERROR] ledcAttach failed on GPIO%02d; aborting safely.\n", ena);
        configurePinSafeInput(ena);
        configurePinSafeInput(in1);
        configurePinSafeInput(in2);
        applyInputModeAllAndResync();
        return;
    }
    ledcWrite(ena, 0);
#else
    ledcSetup(kTestLedcChannel, kTestPwmFreqHz, kTestPwmResBits);
    ledcAttachPin(ena, kTestLedcChannel);
    ledcWrite(kTestLedcChannel, 0);
#endif

    // Forward pulse: IN1=HIGH, IN2=LOW for 250 ms
    Serial.println("[TEST] Forward (IN1=HIGH, IN2=LOW) for 250 ms...");
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(ena, kTestPwmDuty);
#else
    ledcWrite(kTestLedcChannel, kTestPwmDuty);
#endif
    delay(kTestDriveMs);

    // Pause: 0 duty, IN1=LOW, IN2=LOW for 500 ms
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(ena, 0);
#else
    ledcWrite(kTestLedcChannel, 0);
#endif
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    Serial.println("[TEST] Pause (0% duty) for 500 ms...");
    delay(kTestPauseMs);

    // Reverse pulse: IN1=LOW, IN2=HIGH for 250 ms
    Serial.println("[TEST] Reverse (IN1=LOW, IN2=HIGH) for 250 ms...");
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(ena, kTestPwmDuty);
#else
    ledcWrite(kTestLedcChannel, kTestPwmDuty);
#endif
    delay(kTestDriveMs);

    // Stop, detach PWM, and restore all pins to safe input mode
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(ena, 0);
    ledcDetach(ena);
#else
    ledcWrite(kTestLedcChannel, 0);
    ledcDetachPin(ena);
#endif
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);

    configurePinSafeInput(ena);
    configurePinSafeInput(in1);
    configurePinSafeInput(in2);

    // Resync levels so motor test transitions do not pollute edge counts
    applyInputModeAllAndResync();
    g_last_report_ms = millis();
    Serial.println("[TEST] Complete. PWM detached and pins restored to safe input mode.");
}

void handleCommand(char* line) {
    while (*line == ' ' || *line == '\t') {
        ++line;
    }
    size_t len = strlen(line);
    while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n' ||
                       line[len - 1] == ' '  || line[len - 1] == '\t')) {
        line[--len] = '\0';
    }
    if (len == 0) {
        return;
    }

    if (strcmp(line, "s") == 0) {
        printSnapshot();
    } else if (strcmp(line, "p") == 0) {
        g_use_pullup = !g_use_pullup;
        applyInputModeAllAndResync();
        Serial.printf("[MODE] Pins < 34 set to %s (pins >= 34 remain INPUT)\n",
                      g_use_pullup ? "INPUT_PULLUP" : "INPUT");
    } else if (strcmp(line, "r") == 0) {
        for (size_t i = 0; i < kNumGpios; ++i) {
            g_seen_as_input[i] = false;
            g_edge_count[i]    = 0;
        }
        Serial.println("[RESET] Cleared all seen_as_input flags.");
    } else if (strcmp(line, "h") == 0) {
        printHelp();
    } else if (strncmp(line, "test", 4) == 0 && (line[4] == ' ' || line[4] == '\t')) {
        int ena = -1;
        int in1 = -1;
        int in2 = -1;
        char extra = '\0';
        if (sscanf(line + 4, " %d %d %d %c", &ena, &in1, &in2, &extra) == 3) {
            runMotorPinTest(ena, in1, in2);
        } else {
            Serial.println("[ERR] Usage: test <ena> <in1> <in2>");
        }
    } else {
        Serial.printf("[ERR] Unknown command '%s'. Send 'h' for help.\n", line);
    }
}

void pollSerial() {
    while (Serial.available() > 0) {
        const int ch = Serial.read();
        if (ch < 0) {
            break;
        }
        if (ch == '\n' || ch == '\r') {
            if (g_cli_len > 0) {
                g_cli_buf[g_cli_len] = '\0';
                handleCommand(g_cli_buf);
                g_cli_len = 0;
            }
        } else if (g_cli_len + 1 < sizeof(g_cli_buf)) {
            g_cli_buf[g_cli_len++] = static_cast<char>(ch);
        }
    }
}

}  // namespace

void setup() {
    Serial.begin(kSerialBaud);
    delay(200);

    for (size_t i = 0; i < kNumGpios; ++i) {
        g_seen_as_input[i] = false;
        g_edge_count[i]    = 0;
    }
    applyInputModeAllAndResync();
    g_last_report_ms = millis();

    printHelp();
    printSnapshot();
}

void loop() {
    pollSerial();

    // Fast poll of all 23 safe GPIOs to accumulate edge counts
    for (size_t i = 0; i < kNumGpios; ++i) {
        const int level = digitalRead(kSafeGpios[i]);
        if (level != g_last_level[i]) {
            g_last_level[i] = level;
            g_edge_count[i]++;
            g_seen_as_input[i] = true;
        }
    }

    // Batched report every 250 ms
    const uint32_t now_ms = millis();
    if (now_ms - g_last_report_ms >= kReportIntervalMs) {
        g_last_report_ms = now_ms;
        for (size_t i = 0; i < kNumGpios; ++i) {
            if (g_edge_count[i] > 0) {
                Serial.printf("GPIO%02d: %lu edges (now %d)\n",
                              kSafeGpios[i],
                              static_cast<unsigned long>(g_edge_count[i]),
                              g_last_level[i]);
                g_edge_count[i] = 0;
            }
        }
    }
}
