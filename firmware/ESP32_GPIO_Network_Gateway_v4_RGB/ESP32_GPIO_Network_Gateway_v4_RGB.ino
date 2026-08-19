/*
  ESP32-S3 PoE Ethernet GPIO Network Gateway - Multi-Action Edition
  Target: Waveshare ESP32-S3-ETH / ESP32-S3-POE-ETH (W5500)

  FEATURES
  --------
  - 12 configurable GPIO trigger slots
  - 4 independently configurable network actions per GPIO trigger
  - Each action can be:
      * UDP
      * TCP
      * HTTP GET
      * HTTP POST
  - Per-input:
      * Enable / disable
      * GPIO selection
      * Active LOW / Active HIGH
      * Debounce
      * Retrigger lockout
  - Per-action:
      * Enable / disable
      * Action type
      * Destination
      * Payload/body
      * TCP/UDP line ending
      * Network timeout
      * Individual Test button
  - "Test All Actions" button per GPIO
  - Web configuration GUI over Ethernet
  - Configuration saved to ESP32 Preferences/NVS
  - Configuration survives reboot/power loss
  - Live status and trigger counters
  - RAM event log + Serial logging
  - Background network workers so network traffic does not block GPIO scanning
  - Configurable external RGB button illumination (3 GPIO outputs)
  - LED state feedback: ready / activity / error / Ethernet-down
  - Manual LED test buttons in the web GUI
  - HTTP only (not HTTPS), per current requirement

  DRY CONTACT WIRING
  ------------------
  Normal/recommended configuration is Active LOW:

      GPIO -------- dry contact -------- GND

  The firmware uses INPUT_PULLUP in Active LOW mode.

  BOARD PIN SAFETY
  ----------------
  This firmware intentionally excludes GPIOs used by:
  - W5500 Ethernet
  - ESP32-S3 strapping pins
  - ESP32-S3R8 PSRAM-related pins
  - Waveshare TF-card pins
  - Onboard RGB LED

  Arduino core:
  Designed for Arduino-ESP32 3.x APIs.
*/

#include <Arduino.h>
#include <SPI.h>
#include <ETH.h>
#include <Network.h>
#include <NetworkClient.h>
#include <NetworkUdp.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <Preferences.h>

// =============================================================================
// Waveshare ESP32-S3-ETH / ESP32-S3-POE-ETH W5500 configuration
// =============================================================================

#define ETH_PHY_TYPE  ETH_PHY_W5500
#define ETH_PHY_ADDR  1
#define ETH_PHY_CS    14
#define ETH_PHY_RST   9

// Polling mode: do not use W5500 interrupt pin.
#define ETH_PHY_IRQ   -1

#define ETH_SPI_SCK   13
#define ETH_SPI_MISO  12
#define ETH_SPI_MOSI  11

static bool ethernetHasIP = false;

// =============================================================================
// General configuration
// =============================================================================

static const char *DEVICE_HOSTNAME = "gpio-trigger";

// Number of GPIO trigger cards exposed by the firmware and web GUI.
//
// Change this ONE value if you want a different number of inputs.
// Supported range with the pin table below: 1..12.
#ifndef GPIO_TRIGGER_COUNT
#define GPIO_TRIGGER_COUNT 3
#endif

static const uint8_t MAX_SUPPORTED_TRIGGERS = 12;

static_assert(
  GPIO_TRIGGER_COUNT >= 1 &&
  GPIO_TRIGGER_COUNT <= MAX_SUPPORTED_TRIGGERS,
  "GPIO_TRIGGER_COUNT must be between 1 and 12"
);

static const uint8_t MAX_TRIGGERS = GPIO_TRIGGER_COUNT;

// Change this one value if you later want more action slots per GPIO.
// Four actions x 12 GPIOs = 48 independently configurable network actions.
static const uint8_t MAX_ACTIONS_PER_TRIGGER = 4;

static const uint16_t DEFAULT_DEBOUNCE_MS = 100;
static const uint16_t DEFAULT_LOCKOUT_MS  = 250;
static const uint16_t DEFAULT_TIMEOUT_MS  = 2000;

// Queue can hold simultaneous commands from multiple closures.
static const uint8_t ACTION_QUEUE_LENGTH = 48;

// Number of concurrent network workers.
static const uint8_t NETWORK_WORKER_COUNT = 3;

// External RGB illuminated button defaults.
// The switch described for this project lights a color when its color input
// is driven HIGH, so activeHigh defaults to true.
//
// IMPORTANT: ESP32 GPIO HIGH is 3.3 V logic. Only drive the lamp inputs
// directly when the switch's RGB inputs are 3.3 V compatible and within the
// GPIO current limit. Use transistor/MOSFET drivers for 5 V / 12 V lamps.
static const uint8_t DEFAULT_LED_RED_PIN    = 38;
static const uint8_t DEFAULT_LED_GREEN_PIN  = 39;
static const uint8_t DEFAULT_LED_BLUE_PIN   = 40;
static const uint16_t DEFAULT_LED_ACTIVITY_MS = 750;
static const uint16_t DEFAULT_LED_ERROR_MS    = 5000;

// =============================================================================
// Safe GPIO list for Waveshare ESP32-S3R8 board
// =============================================================================
//
// Excluded:
//   GPIO 9-14       W5500 Ethernet
//   GPIO 0,3,45,46  ESP32-S3 strapping pins
//   GPIO 33-37      ESP32-S3R8 PSRAM related
//   GPIO 4-7        Waveshare TF-card interface
//   GPIO 21         onboard RGB LED
//   GPIO 43/44      omitted to preserve UART0/debug convenience
//

static const uint8_t ALLOWED_PINS[] = {
  1, 2,
  15, 16, 17, 18,
  38, 39, 40, 41, 42,
  47, 48
};

static const uint8_t ALLOWED_PIN_COUNT =
  sizeof(ALLOWED_PINS) / sizeof(ALLOWED_PINS[0]);

static const uint8_t DEFAULT_PINS[MAX_SUPPORTED_TRIGGERS] = {
  17, 16, 18, 15,
  38, 39, 40, 41,
  42, 47, 48, 1
};

// =============================================================================
// Action / trigger structures
// =============================================================================

enum ActionType : uint8_t {
  ACTION_UDP = 0,
  ACTION_TCP = 1,
  ACTION_HTTP_GET = 2,
  ACTION_HTTP_POST = 3
};

enum LineEnding : uint8_t {
  ENDING_NONE = 0,
  ENDING_CR = 1,
  ENDING_LF = 2,
  ENDING_CRLF = 3
};

struct NetworkActionConfig {
  bool enabled;

  ActionType action;
  uint16_t timeoutMs;

  // TCP / UDP
  String host;
  uint16_t port;
  String payload;
  LineEnding ending;

  // HTTP GET / POST
  String url;

  // HTTP POST
  String contentType;
  String postBody;
};

struct TriggerConfig {
  bool enabled;
  String name;

  uint8_t pin;
  bool activeLow;

  uint16_t debounceMs;
  uint16_t lockoutMs;

  NetworkActionConfig actions[MAX_ACTIONS_PER_TRIGGER];
};

struct ButtonLedConfig {
  bool enabled;

  uint8_t redPin;
  uint8_t greenPin;
  uint8_t bluePin;

  bool activeHigh;

  uint16_t activityHoldMs;
  uint16_t errorHoldMs;
};

struct ActionRuntime {
  uint32_t sendCount;
  String lastResult;
  uint32_t lastResultMs;
};

struct TriggerRuntime {
  bool rawState;
  bool stableState;

  uint32_t lastRawChangeMs;
  uint32_t lastTriggerMs;
  uint32_t triggerCount;

  ActionRuntime actions[MAX_ACTIONS_PER_TRIGGER];
};

struct ActionJob {
  uint8_t triggerIndex;
  uint8_t actionIndex;
};

// =============================================================================
// Global state
// =============================================================================

TriggerConfig configs[MAX_TRIGGERS];
TriggerRuntime runtimeState[MAX_TRIGGERS];

ButtonLedConfig buttonLed;

portMUX_TYPE buttonLedMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint16_t pendingActionJobs = 0;
volatile uint32_t ledActivityUntilMs = 0;
volatile uint32_t ledErrorUntilMs = 0;
volatile uint32_t ledManualUntilMs = 0;
volatile uint8_t ledManualMask = 0; // bit0=R, bit1=G, bit2=B

Preferences prefs;
WebServer server(80);

QueueHandle_t actionQueue = nullptr;
SemaphoreHandle_t configMutex = nullptr;

// =============================================================================
// RAM event log
// =============================================================================

static const uint8_t LOG_LINES = 75;

String logLines[LOG_LINES];
uint8_t logWritePos = 0;
uint8_t logCount = 0;

SemaphoreHandle_t logMutex = nullptr;

void addLog(const String &message) {
  uint32_t ms = millis();

  String line =
    "[" + String(ms / 1000.0, 3) + "s] " + message;

  Serial.println(line);

  if (
    logMutex &&
    xSemaphoreTake(logMutex, pdMS_TO_TICKS(100)) == pdTRUE
  ) {
    logLines[logWritePos] = line;
    logWritePos = (logWritePos + 1) % LOG_LINES;

    if (logCount < LOG_LINES) {
      logCount++;
    }

    xSemaphoreGive(logMutex);
  }
}

void clearEventLog() {
  if (
    logMutex &&
    xSemaphoreTake(
      logMutex,
      pdMS_TO_TICKS(1000)
    ) == pdTRUE
  ) {
    for (uint8_t i = 0; i < LOG_LINES; i++) {
      logLines[i] = "";
    }

    logWritePos = 0;
    logCount = 0;

    xSemaphoreGive(logMutex);
  }

  addLog("Event log cleared");
}

// =============================================================================
// General helpers
// =============================================================================

bool isAllowedPin(int pin) {
  for (uint8_t i = 0; i < ALLOWED_PIN_COUNT; i++) {
    if (ALLOWED_PINS[i] == pin) {
      return true;
    }
  }

  return false;
}

String actionName(ActionType action) {
  switch (action) {
    case ACTION_UDP:
      return "UDP";

    case ACTION_TCP:
      return "TCP";

    case ACTION_HTTP_GET:
      return "HTTP GET";

    case ACTION_HTTP_POST:
      return "HTTP POST";

    default:
      return "UNKNOWN";
  }
}

String appendLineEnding(
  const String &payload,
  LineEnding ending
) {
  String out = payload;

  switch (ending) {
    case ENDING_CR:
      out += "\r";
      break;

    case ENDING_LF:
      out += "\n";
      break;

    case ENDING_CRLF:
      out += "\r\n";
      break;

    default:
      break;
  }

  return out;
}

String htmlEscape(const String &in) {
  String out;
  out.reserve(in.length() + 16);

  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];

    switch (c) {
      case '&':
        out += F("&amp;");
        break;

      case '<':
        out += F("&lt;");
        break;

      case '>':
        out += F("&gt;");
        break;

      case '"':
        out += F("&quot;");
        break;

      case '\'':
        out += F("&#39;");
        break;

      default:
        out += c;
        break;
    }
  }

  return out;
}

String jsonEscape(const String &in) {
  String out;
  out.reserve(in.length() + 16);

  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];

    switch (c) {
      case '\\':
        out += "\\\\";
        break;

      case '"':
        out += "\\\"";
        break;

      case '\n':
        out += "\\n";
        break;

      case '\r':
        out += "\\r";
        break;

      case '\t':
        out += "\\t";
        break;

      default:
        if ((uint8_t)c >= 0x20) {
          out += c;
        }
        break;
    }
  }

  return out;
}

String triggerKey(
  const char *prefix,
  uint8_t triggerIndex
) {
  return String(prefix) + String(triggerIndex);
}

// NVS key format is kept short because Preferences/NVS keys are limited.
// Example:
//   a0e0 = trigger 0 / action 0 enabled
//   a3u2 = trigger 3 / action 2 URL
String actionKey(
  uint8_t triggerIndex,
  const char field,
  uint8_t actionIndex
) {
  return
    "a" +
    String(triggerIndex) +
    String(field) +
    String(actionIndex);
}

uint16_t boundedU16(
  const String &value,
  uint16_t minValue,
  uint16_t maxValue,
  uint16_t fallback
) {
  long v = value.toInt();

  if (
    v < minValue ||
    v > maxValue
  ) {
    return fallback;
  }

  return (uint16_t)v;
}

bool timeStillActive(
  uint32_t untilMs,
  uint32_t nowMs
) {
  return
    untilMs != 0 &&
    (int32_t)(untilMs - nowMs) > 0;
}

bool isButtonLedPin(
  uint8_t pin
) {
  if (!buttonLed.enabled) {
    return false;
  }

  return
    pin == buttonLed.redPin ||
    pin == buttonLed.greenPin ||
    pin == buttonLed.bluePin;
}

bool isPinUsedByEnabledTrigger(
  uint8_t pin
) {
  for (
    uint8_t i = 0;
    i < MAX_TRIGGERS;
    i++
  ) {
    if (
      configs[i].enabled &&
      configs[i].pin == pin
    ) {
      return true;
    }
  }

  return false;
}

bool validateButtonLedConfig(
  String &reason
) {
  reason = "";

  if (!buttonLed.enabled) {
    return true;
  }

  if (
    !isAllowedPin(buttonLed.redPin) ||
    !isAllowedPin(buttonLed.greenPin) ||
    !isAllowedPin(buttonLed.bluePin)
  ) {
    reason =
      "one or more RGB GPIOs are not in the safe pin list";
    return false;
  }

  if (
    buttonLed.redPin == buttonLed.greenPin ||
    buttonLed.redPin == buttonLed.bluePin ||
    buttonLed.greenPin == buttonLed.bluePin
  ) {
    reason =
      "red, green and blue must use three different GPIOs";
    return false;
  }

  if (
    isPinUsedByEnabledTrigger(buttonLed.redPin) ||
    isPinUsedByEnabledTrigger(buttonLed.greenPin) ||
    isPinUsedByEnabledTrigger(buttonLed.bluePin)
  ) {
    reason =
      "an RGB output GPIO is also assigned to an enabled trigger input";
    return false;
  }

  return true;
}

void writeButtonLedPin(
  uint8_t pin,
  bool on
) {
  bool level =
    buttonLed.activeHigh
      ? on
      : !on;

  digitalWrite(
    pin,
    level ? HIGH : LOW
  );
}

void setButtonLedRaw(
  bool red,
  bool green,
  bool blue
) {
  if (!buttonLed.enabled) {
    return;
  }

  writeButtonLedPin(
    buttonLed.redPin,
    red
  );

  writeButtonLedPin(
    buttonLed.greenPin,
    green
  );

  writeButtonLedPin(
    buttonLed.bluePin,
    blue
  );
}

void releaseOldButtonLedPin(
  uint8_t oldPin
) {
  bool stillLedPin =
    buttonLed.enabled &&
    (
      oldPin == buttonLed.redPin ||
      oldPin == buttonLed.greenPin ||
      oldPin == buttonLed.bluePin
    );

  if (
    !stillLedPin &&
    !isPinUsedByEnabledTrigger(oldPin)
  ) {
    pinMode(
      oldPin,
      INPUT
    );
  }
}

void configureButtonLed() {
  if (!buttonLed.enabled) {
    return;
  }

  pinMode(
    buttonLed.redPin,
    OUTPUT
  );

  pinMode(
    buttonLed.greenPin,
    OUTPUT
  );

  pinMode(
    buttonLed.bluePin,
    OUTPUT
  );

  setButtonLedRaw(
    false,
    false,
    false
  );

  addLog(
    "Button RGB enabled: R=GPIO " +
    String(buttonLed.redPin) +
    ", G=GPIO " +
    String(buttonLed.greenPin) +
    ", B=GPIO " +
    String(buttonLed.bluePin) +
    (
      buttonLed.activeHigh
        ? " (active HIGH)"
        : " (active LOW)"
    )
  );
}

void runButtonLedSelfTest() {
  if (!buttonLed.enabled) {
    return;
  }

  setButtonLedRaw(true, false, false);
  delay(120);
  setButtonLedRaw(false, true, false);
  delay(120);
  setButtonLedRaw(false, false, true);
  delay(120);
  setButtonLedRaw(false, false, false);

  addLog(
    "Button RGB self-test complete"
  );
}

void noteButtonActivity() {
  uint32_t untilMs =
    millis() +
    buttonLed.activityHoldMs;

  portENTER_CRITICAL(
    &buttonLedMux
  );

  ledActivityUntilMs =
    untilMs;

  portEXIT_CRITICAL(
    &buttonLedMux
  );
}

void noteButtonError() {
  uint32_t untilMs =
    millis() +
    buttonLed.errorHoldMs;

  portENTER_CRITICAL(
    &buttonLedMux
  );

  ledErrorUntilMs =
    untilMs;

  portEXIT_CRITICAL(
    &buttonLedMux
  );
}

void noteActionQueued() {
  uint32_t untilMs =
    millis() +
    buttonLed.activityHoldMs;

  portENTER_CRITICAL(
    &buttonLedMux
  );

  if (pendingActionJobs < 65535) {
    pendingActionJobs++;
  }

  ledActivityUntilMs =
    untilMs;

  portEXIT_CRITICAL(
    &buttonLedMux
  );
}

void noteActionQueueRejected() {
  uint32_t now =
    millis();

  portENTER_CRITICAL(
    &buttonLedMux
  );

  if (pendingActionJobs > 0) {
    pendingActionJobs--;
  }

  ledErrorUntilMs =
    now +
    buttonLed.errorHoldMs;

  portEXIT_CRITICAL(
    &buttonLedMux
  );
}

void noteActionFinished(
  bool success
) {
  uint32_t now =
    millis();

  portENTER_CRITICAL(
    &buttonLedMux
  );

  if (pendingActionJobs > 0) {
    pendingActionJobs--;
  }

  ledActivityUntilMs =
    now +
    buttonLed.activityHoldMs;

  if (!success) {
    ledErrorUntilMs =
      now +
      buttonLed.errorHoldMs;
  }

  portEXIT_CRITICAL(
    &buttonLedMux
  );
}

bool actionResultSucceeded(
  const String &result
) {
  return
    result.indexOf("ERROR") < 0;
}

String currentButtonLedState() {
  if (!buttonLed.enabled) {
    return "DISABLED";
  }

  uint32_t now =
    millis();

  uint16_t pending;
  uint32_t activityUntil;
  uint32_t errorUntil;
  uint32_t manualUntil;

  portENTER_CRITICAL(
    &buttonLedMux
  );

  pending =
    pendingActionJobs;
  activityUntil =
    ledActivityUntilMs;
  errorUntil =
    ledErrorUntilMs;
  manualUntil =
    ledManualUntilMs;

  portEXIT_CRITICAL(
    &buttonLedMux
  );

  if (
    timeStillActive(
      manualUntil,
      now
    )
  ) {
    return "MANUAL TEST";
  }

  if (
    timeStillActive(
      errorUntil,
      now
    )
  ) {
    return "ERROR";
  }

  if (!ethernetHasIP) {
    return "ETHERNET DOWN";
  }

  if (
    pending > 0 ||
    timeStillActive(
      activityUntil,
      now
    )
  ) {
    return "ACTIVITY";
  }

  return "READY";
}

void updateButtonLed() {
  if (!buttonLed.enabled) {
    return;
  }

  uint32_t now =
    millis();

  uint16_t pending;
  uint32_t activityUntil;
  uint32_t errorUntil;
  uint32_t manualUntil;
  uint8_t manualMask;

  portENTER_CRITICAL(
    &buttonLedMux
  );

  pending =
    pendingActionJobs;
  activityUntil =
    ledActivityUntilMs;
  errorUntil =
    ledErrorUntilMs;
  manualUntil =
    ledManualUntilMs;
  manualMask =
    ledManualMask;

  portEXIT_CRITICAL(
    &buttonLedMux
  );

  if (
    timeStillActive(
      manualUntil,
      now
    )
  ) {
    setButtonLedRaw(
      manualMask & 0x01,
      manualMask & 0x02,
      manualMask & 0x04
    );
    return;
  }

  if (
    timeStillActive(
      errorUntil,
      now
    )
  ) {
    setButtonLedRaw(
      true,
      false,
      false
    );
    return;
  }

  if (!ethernetHasIP) {
    bool on =
      (
        (now / 500) %
        2
      ) == 0;

    setButtonLedRaw(
      on,
      false,
      false
    );
    return;
  }

  if (
    pending > 0 ||
    timeStillActive(
      activityUntil,
      now
    )
  ) {
    setButtonLedRaw(
      false,
      false,
      true
    );
    return;
  }

  setButtonLedRaw(
    false,
    true,
    false
  );
}

// =============================================================================
// Defaults
// =============================================================================

void setDefaultAction(
  NetworkActionConfig &action,
  uint8_t triggerIndex,
  uint8_t actionIndex
) {
  action.enabled = (actionIndex == 0);

  action.action = ACTION_UDP;
  action.timeoutMs = DEFAULT_TIMEOUT_MS;

  action.host = "";
  action.port = 5000;

  action.payload =
    "COMMAND_" +
    String(triggerIndex + 1) +
    "_" +
    String(actionIndex + 1);

  action.ending = ENDING_CRLF;

  action.url = "http://";
  action.contentType = "application/json";
  action.postBody = "{}";
}

void setDefaults() {
  buttonLed.enabled = true;
  buttonLed.redPin = DEFAULT_LED_RED_PIN;
  buttonLed.greenPin = DEFAULT_LED_GREEN_PIN;
  buttonLed.bluePin = DEFAULT_LED_BLUE_PIN;
  buttonLed.activeHigh = true;
  buttonLed.activityHoldMs = DEFAULT_LED_ACTIVITY_MS;
  buttonLed.errorHoldMs = DEFAULT_LED_ERROR_MS;

  for (uint8_t i = 0; i < MAX_TRIGGERS; i++) {
    configs[i].enabled = false;
    configs[i].name = "Input " + String(i + 1);

    configs[i].pin = DEFAULT_PINS[i];
    configs[i].activeLow = true;

    configs[i].debounceMs = DEFAULT_DEBOUNCE_MS;
    configs[i].lockoutMs = DEFAULT_LOCKOUT_MS;

    for (
      uint8_t a = 0;
      a < MAX_ACTIONS_PER_TRIGGER;
      a++
    ) {
      setDefaultAction(
        configs[i].actions[a],
        i,
        a
      );
    }
  }
}

// =============================================================================
// NVS save / load
// =============================================================================

void saveConfig() {
  prefs.begin("triggers", false);

  // Version 3 = multi-action configuration + external RGB button LED.
  prefs.putUChar("version", 3);

  prefs.putBool("leden", buttonLed.enabled);
  prefs.putUChar("ledr", buttonLed.redPin);
  prefs.putUChar("ledg", buttonLed.greenPin);
  prefs.putUChar("ledb", buttonLed.bluePin);
  prefs.putBool("ledah", buttonLed.activeHigh);
  prefs.putUShort("ledact", buttonLed.activityHoldMs);
  prefs.putUShort("leder", buttonLed.errorHoldMs);

  for (
    uint8_t i = 0;
    i < MAX_TRIGGERS;
    i++
  ) {
    prefs.putBool(
      triggerKey("en", i).c_str(),
      configs[i].enabled
    );

    prefs.putString(
      triggerKey("nm", i).c_str(),
      configs[i].name
    );

    prefs.putUChar(
      triggerKey("pn", i).c_str(),
      configs[i].pin
    );

    prefs.putBool(
      triggerKey("al", i).c_str(),
      configs[i].activeLow
    );

    prefs.putUShort(
      triggerKey("db", i).c_str(),
      configs[i].debounceMs
    );

    prefs.putUShort(
      triggerKey("lk", i).c_str(),
      configs[i].lockoutMs
    );

    for (
      uint8_t a = 0;
      a < MAX_ACTIONS_PER_TRIGGER;
      a++
    ) {
      NetworkActionConfig &action =
        configs[i].actions[a];

      prefs.putBool(
        actionKey(i, 'e', a).c_str(),
        action.enabled
      );

      prefs.putUChar(
        actionKey(i, 'a', a).c_str(),
        (uint8_t)action.action
      );

      prefs.putUShort(
        actionKey(i, 't', a).c_str(),
        action.timeoutMs
      );

      prefs.putString(
        actionKey(i, 'h', a).c_str(),
        action.host
      );

      prefs.putUShort(
        actionKey(i, 'p', a).c_str(),
        action.port
      );

      prefs.putString(
        actionKey(i, 'd', a).c_str(),
        action.payload
      );

      prefs.putUChar(
        actionKey(i, 'l', a).c_str(),
        (uint8_t)action.ending
      );

      prefs.putString(
        actionKey(i, 'u', a).c_str(),
        action.url
      );

      prefs.putString(
        actionKey(i, 'c', a).c_str(),
        action.contentType
      );

      prefs.putString(
        actionKey(i, 'b', a).c_str(),
        action.postBody
      );
    }
  }

  prefs.end();

  addLog(
    "Multi-action + RGB configuration saved to NVS"
  );
}

// Read the original v1 single-action configuration and migrate it into
// Action 1 for each trigger. Actions 2-4 remain disabled/default.
void migrateV1Config() {
  addLog(
    "Migrating v1 single-action configuration to v2"
  );

  for (
    uint8_t i = 0;
    i < MAX_TRIGGERS;
    i++
  ) {
    configs[i].enabled =
      prefs.getBool(
        triggerKey("en", i).c_str(),
        configs[i].enabled
      );

    configs[i].name =
      prefs.getString(
        triggerKey("nm", i).c_str(),
        configs[i].name
      );

    configs[i].pin =
      prefs.getUChar(
        triggerKey("pn", i).c_str(),
        configs[i].pin
      );

    configs[i].activeLow =
      prefs.getBool(
        triggerKey("al", i).c_str(),
        configs[i].activeLow
      );

    configs[i].debounceMs =
      prefs.getUShort(
        triggerKey("db", i).c_str(),
        configs[i].debounceMs
      );

    configs[i].lockoutMs =
      prefs.getUShort(
        triggerKey("lk", i).c_str(),
        configs[i].lockoutMs
      );

    NetworkActionConfig &action =
      configs[i].actions[0];

    action.enabled = true;

    action.action =
      (ActionType)prefs.getUChar(
        triggerKey("ac", i).c_str(),
        (uint8_t)action.action
      );

    action.timeoutMs =
      prefs.getUShort(
        triggerKey("to", i).c_str(),
        action.timeoutMs
      );

    action.host =
      prefs.getString(
        triggerKey("ho", i).c_str(),
        action.host
      );

    action.port =
      prefs.getUShort(
        triggerKey("po", i).c_str(),
        action.port
      );

    action.payload =
      prefs.getString(
        triggerKey("pl", i).c_str(),
        action.payload
      );

    action.ending =
      (LineEnding)prefs.getUChar(
        triggerKey("le", i).c_str(),
        (uint8_t)action.ending
      );

    action.url =
      prefs.getString(
        triggerKey("ur", i).c_str(),
        action.url
      );

    action.contentType =
      prefs.getString(
        triggerKey("ct", i).c_str(),
        action.contentType
      );

    action.postBody =
      prefs.getString(
        triggerKey("pb", i).c_str(),
        action.postBody
      );
  }
}

void loadV2Config() {
  for (
    uint8_t i = 0;
    i < MAX_TRIGGERS;
    i++
  ) {
    configs[i].enabled =
      prefs.getBool(
        triggerKey("en", i).c_str(),
        configs[i].enabled
      );

    configs[i].name =
      prefs.getString(
        triggerKey("nm", i).c_str(),
        configs[i].name
      );

    configs[i].pin =
      prefs.getUChar(
        triggerKey("pn", i).c_str(),
        configs[i].pin
      );

    configs[i].activeLow =
      prefs.getBool(
        triggerKey("al", i).c_str(),
        configs[i].activeLow
      );

    configs[i].debounceMs =
      prefs.getUShort(
        triggerKey("db", i).c_str(),
        configs[i].debounceMs
      );

    configs[i].lockoutMs =
      prefs.getUShort(
        triggerKey("lk", i).c_str(),
        configs[i].lockoutMs
      );

    for (
      uint8_t a = 0;
      a < MAX_ACTIONS_PER_TRIGGER;
      a++
    ) {
      NetworkActionConfig &action =
        configs[i].actions[a];

      action.enabled =
        prefs.getBool(
          actionKey(i, 'e', a).c_str(),
          action.enabled
        );

      action.action =
        (ActionType)prefs.getUChar(
          actionKey(i, 'a', a).c_str(),
          (uint8_t)action.action
        );

      action.timeoutMs =
        prefs.getUShort(
          actionKey(i, 't', a).c_str(),
          action.timeoutMs
        );

      action.host =
        prefs.getString(
          actionKey(i, 'h', a).c_str(),
          action.host
        );

      action.port =
        prefs.getUShort(
          actionKey(i, 'p', a).c_str(),
          action.port
        );

      action.payload =
        prefs.getString(
          actionKey(i, 'd', a).c_str(),
          action.payload
        );

      action.ending =
        (LineEnding)prefs.getUChar(
          actionKey(i, 'l', a).c_str(),
          (uint8_t)action.ending
        );

      action.url =
        prefs.getString(
          actionKey(i, 'u', a).c_str(),
          action.url
        );

      action.contentType =
        prefs.getString(
          actionKey(i, 'c', a).c_str(),
          action.contentType
        );

      action.postBody =
        prefs.getString(
          actionKey(i, 'b', a).c_str(),
          action.postBody
        );
    }
  }
}

void loadV3Config() {
  loadV2Config();

  buttonLed.enabled =
    prefs.getBool("leden", buttonLed.enabled);
  buttonLed.redPin =
    prefs.getUChar("ledr", buttonLed.redPin);
  buttonLed.greenPin =
    prefs.getUChar("ledg", buttonLed.greenPin);
  buttonLed.bluePin =
    prefs.getUChar("ledb", buttonLed.bluePin);
  buttonLed.activeHigh =
    prefs.getBool("ledah", buttonLed.activeHigh);
  buttonLed.activityHoldMs =
    prefs.getUShort("ledact", buttonLed.activityHoldMs);
  buttonLed.errorHoldMs =
    prefs.getUShort("leder", buttonLed.errorHoldMs);
}

void loadConfig() {
  setDefaults();

  prefs.begin("triggers", true);

  uint8_t version =
    prefs.getUChar("version", 0);

  if (version == 3) {
    loadV3Config();

    addLog(
      "Multi-action + RGB configuration loaded from NVS"
    );
  }
  else if (version == 2) {
    loadV2Config();

    addLog(
      "v2 configuration loaded; RGB defaults added"
    );
  }
  else if (version == 1) {
    migrateV1Config();
  }
  else {
    addLog(
      "No saved configuration found; using defaults"
    );
  }

  prefs.end();

  if (
    version == 1 ||
    version == 2
  ) {
    saveConfig();
  }
}

// =============================================================================
// GPIO setup
// =============================================================================

void configureInputs() {
  // First validate allowed pins and duplicate enabled pins.
  for (
    uint8_t i = 0;
    i < MAX_TRIGGERS;
    i++
  ) {
    if (!configs[i].enabled) {
      continue;
    }

    if (!isAllowedPin(configs[i].pin)) {
      addLog(
        "DISABLED " +
        configs[i].name +
        ": GPIO " +
        String(configs[i].pin) +
        " is not permitted"
      );

      configs[i].enabled = false;
      continue;
    }

    for (
      uint8_t j = 0;
      j < i;
      j++
    ) {
      if (
        configs[j].enabled &&
        configs[j].pin ==
          configs[i].pin
      ) {
        addLog(
          "DISABLED " +
          configs[i].name +
          ": GPIO " +
          String(configs[i].pin) +
          " is already used"
        );

        configs[i].enabled = false;
        break;
      }
    }
  }

  for (
    uint8_t i = 0;
    i < MAX_TRIGGERS;
    i++
  ) {
    if (!configs[i].enabled) {
      continue;
    }

    pinMode(
      configs[i].pin,
      configs[i].activeLow
        ? INPUT_PULLUP
        : INPUT_PULLDOWN
    );

    bool state =
      digitalRead(configs[i].pin);

    runtimeState[i].rawState = state;
    runtimeState[i].stableState = state;
    runtimeState[i].lastRawChangeMs = millis();
    runtimeState[i].lastTriggerMs = 0;

    for (
      uint8_t a = 0;
      a < MAX_ACTIONS_PER_TRIGGER;
      a++
    ) {
      if (
        runtimeState[i].actions[a]
          .lastResult.length() == 0
      ) {
        runtimeState[i].actions[a]
          .lastResult = "Ready";
      }
    }
  }
}

// =============================================================================
// Network actions
// =============================================================================

String sendUdp(
  const NetworkActionConfig &cfg
) {
  if (
    cfg.host.length() == 0 ||
    cfg.port == 0
  ) {
    return "UDP ERROR: destination missing";
  }

  String data =
    appendLineEnding(
      cfg.payload,
      cfg.ending
    );

  NetworkUDP udp;

  if (
    !udp.beginPacket(
      cfg.host.c_str(),
      cfg.port
    )
  ) {
    return "UDP ERROR: beginPacket failed";
  }

  size_t written =
    udp.write(
      (const uint8_t *)data.c_str(),
      data.length()
    );

  int result =
    udp.endPacket();

  if (result != 1) {
    return "UDP ERROR: endPacket failed";
  }

  return
    "UDP OK: " +
    String(written) +
    " bytes -> " +
    cfg.host +
    ":" +
    String(cfg.port);
}

String sendTcp(
  const NetworkActionConfig &cfg
) {
  if (
    cfg.host.length() == 0 ||
    cfg.port == 0
  ) {
    return "TCP ERROR: destination missing";
  }

  String data =
    appendLineEnding(
      cfg.payload,
      cfg.ending
    );

  NetworkClient client;

  int connected =
    client.connect(
      cfg.host.c_str(),
      cfg.port,
      cfg.timeoutMs
    );

  if (!connected) {
    return
      "TCP ERROR: connect failed -> " +
      cfg.host +
      ":" +
      String(cfg.port);
  }

  size_t written =
    client.write(
      (const uint8_t *)data.c_str(),
      data.length()
    );

  client.flush();
  client.stop();

  return
    "TCP OK: " +
    String(written) +
    " bytes -> " +
    cfg.host +
    ":" +
    String(cfg.port);
}

String sendHttpGet(
  const NetworkActionConfig &cfg
) {
  if (!cfg.url.startsWith("http://")) {
    return
      "GET ERROR: URL must start with http://";
  }

  NetworkClient client;
  HTTPClient http;

  if (
    !http.begin(
      client,
      cfg.url
    )
  ) {
    return
      "GET ERROR: HTTP begin failed";
  }

  http.setConnectTimeout(
    cfg.timeoutMs
  );

  http.setTimeout(
    cfg.timeoutMs
  );

  http.setUserAgent(
    "ESP32-GPIO-Gateway/4.0"
  );

  int code =
    http.GET();

  String result;

  if (
    code >= 200 &&
    code < 400
  ) {
    result =
      "GET OK: HTTP " +
      String(code);
  }
  else if (code > 0) {
    result =
      "GET ERROR: HTTP " +
      String(code);
  }
  else {
    result =
      "GET ERROR: " +
      HTTPClient::errorToString(code);
  }

  http.end();

  return result;
}

String sendHttpPost(
  const NetworkActionConfig &cfg
) {
  if (!cfg.url.startsWith("http://")) {
    return
      "POST ERROR: URL must start with http://";
  }

  NetworkClient client;
  HTTPClient http;

  if (
    !http.begin(
      client,
      cfg.url
    )
  ) {
    return
      "POST ERROR: HTTP begin failed";
  }

  http.setConnectTimeout(
    cfg.timeoutMs
  );

  http.setTimeout(
    cfg.timeoutMs
  );

  http.setUserAgent(
    "ESP32-GPIO-Gateway/4.0"
  );

  String contentType =
    cfg.contentType.length()
      ? cfg.contentType
      : "application/json";

  http.addHeader(
    "Content-Type",
    contentType
  );

  int code =
    http.POST(
      (uint8_t *)cfg.postBody.c_str(),
      cfg.postBody.length()
    );

  String result;

  if (
    code >= 200 &&
    code < 400
  ) {
    result =
      "POST OK: HTTP " +
      String(code);
  }
  else if (code > 0) {
    result =
      "POST ERROR: HTTP " +
      String(code);
  }
  else {
    result =
      "POST ERROR: " +
      HTTPClient::errorToString(code);
  }

  http.end();

  return result;
}

String executeAction(
  const NetworkActionConfig &cfg
) {
  if (!ethernetHasIP) {
    return
      "ERROR: Ethernet has no IP";
  }

  switch (cfg.action) {
    case ACTION_UDP:
      return sendUdp(cfg);

    case ACTION_TCP:
      return sendTcp(cfg);

    case ACTION_HTTP_GET:
      return sendHttpGet(cfg);

    case ACTION_HTTP_POST:
      return sendHttpPost(cfg);

    default:
      return
        "ERROR: unknown action";
  }
}

// =============================================================================
// Background network worker queue
// =============================================================================

void actionWorker(void *parameter) {
  ActionJob job;

  while (true) {
    if (
      xQueueReceive(
        actionQueue,
        &job,
        portMAX_DELAY
      ) != pdTRUE
    ) {
      continue;
    }

    if (
      job.triggerIndex >= MAX_TRIGGERS ||
      job.actionIndex >=
        MAX_ACTIONS_PER_TRIGGER
    ) {
      continue;
    }

    NetworkActionConfig action;
    String triggerName;

    if (
      xSemaphoreTake(
        configMutex,
        pdMS_TO_TICKS(1000)
      ) == pdTRUE
    ) {
      action =
        configs[job.triggerIndex]
          .actions[job.actionIndex];

      triggerName =
        configs[job.triggerIndex]
          .name;

      xSemaphoreGive(
        configMutex
      );
    }
    else {
      noteActionFinished(
        false
      );

      addLog(
        "Network worker could not acquire configuration"
      );

      continue;
    }

    String result =
      executeAction(action);

    if (
      xSemaphoreTake(
        configMutex,
        pdMS_TO_TICKS(1000)
      ) == pdTRUE
    ) {
      ActionRuntime &rt =
        runtimeState[job.triggerIndex]
          .actions[job.actionIndex];

      rt.sendCount++;
      rt.lastResult = result;
      rt.lastResultMs = millis();

      xSemaphoreGive(
        configMutex
      );
    }

    noteActionFinished(
      actionResultSucceeded(
        result
      )
    );

    addLog(
      triggerName +
      " / Action " +
      String(job.actionIndex + 1) +
      " / " +
      actionName(action.action) +
      ": " +
      result
    );
  }
}

bool queueSingleAction(
  uint8_t triggerIndex,
  uint8_t actionIndex,
  bool allowDisabledForTest = false
) {
  if (
    triggerIndex >= MAX_TRIGGERS ||
    actionIndex >= MAX_ACTIONS_PER_TRIGGER
  ) {
    return false;
  }

  if (
    !allowDisabledForTest &&
    !configs[triggerIndex]
      .actions[actionIndex]
      .enabled
  ) {
    return false;
  }

  ActionJob job;

  job.triggerIndex = triggerIndex;
  job.actionIndex = actionIndex;

  // Count the job before posting it. A network worker may wake immediately
  // after xQueueSend(), so incrementing after the send can race the worker.
  noteActionQueued();

  if (
    xQueueSend(
      actionQueue,
      &job,
      0
    ) != pdTRUE
  ) {
    noteActionQueueRejected();

    addLog(
      configs[triggerIndex].name +
      " / Action " +
      String(actionIndex + 1) +
      ": queue FULL - command dropped"
    );

    return false;
  }

  return true;
}

uint8_t queueAllEnabledActions(
  uint8_t triggerIndex
) {
  if (
    triggerIndex >= MAX_TRIGGERS
  ) {
    return 0;
  }

  uint8_t queued = 0;

  for (
    uint8_t a = 0;
    a < MAX_ACTIONS_PER_TRIGGER;
    a++
  ) {
    if (
      configs[triggerIndex]
        .actions[a]
        .enabled
    ) {
      if (
        queueSingleAction(
          triggerIndex,
          a
        )
      ) {
        queued++;
      }
    }
  }

  return queued;
}

// =============================================================================
// GPIO scanning / debounce / lockout
// =============================================================================

void scanInputs() {
  uint32_t now = millis();

  for (
    uint8_t i = 0;
    i < MAX_TRIGGERS;
    i++
  ) {
    TriggerConfig &cfg =
      configs[i];

    TriggerRuntime &rt =
      runtimeState[i];

    if (!cfg.enabled) {
      continue;
    }

    bool raw =
      digitalRead(cfg.pin);

    if (
      raw != rt.rawState
    ) {
      rt.rawState = raw;
      rt.lastRawChangeMs = now;
    }

    // Raw input must remain at its new level for debounceMs
    // before the state is accepted.
    if (
      raw != rt.stableState &&
      (uint32_t)(
        now - rt.lastRawChangeMs
      ) >= cfg.debounceMs
    ) {
      rt.stableState = raw;

      bool triggered =
        cfg.activeLow
          ? (
              rt.stableState ==
              LOW
            )
          : (
              rt.stableState ==
              HIGH
            );

      if (triggered) {
        uint32_t elapsed =
          (uint32_t)(
            now - rt.lastTriggerMs
          );

        if (
          rt.lastTriggerMs == 0 ||
          elapsed >= cfg.lockoutMs
        ) {
          rt.lastTriggerMs = now;
          rt.triggerCount++;

          noteButtonActivity();

          uint8_t queued =
            queueAllEnabledActions(i);

          addLog(
            cfg.name +
            " CLOSED on GPIO " +
            String(cfg.pin) +
            " -> queued " +
            String(queued) +
            " action(s)"
          );
        }
        else {
          addLog(
            cfg.name +
            ": ignored during lockout"
          );
        }
      }
    }
  }
}

// =============================================================================
// Ethernet
// =============================================================================

void onNetworkEvent(
  arduino_event_id_t event,
  arduino_event_info_t info
) {
  switch (event) {
    case ARDUINO_EVENT_ETH_START:
      ETH.setHostname(
        DEVICE_HOSTNAME
      );

      addLog(
        "Ethernet started"
      );
      break;

    case ARDUINO_EVENT_ETH_CONNECTED:
      addLog(
        "Ethernet link connected"
      );
      break;

    case ARDUINO_EVENT_ETH_GOT_IP:
      ethernetHasIP = true;

      addLog(
        "Ethernet IP: " +
        ETH.localIP().toString()
      );
      break;

    case ARDUINO_EVENT_ETH_LOST_IP:
      ethernetHasIP = false;

      addLog(
        "Ethernet lost IP"
      );
      break;

    case ARDUINO_EVENT_ETH_DISCONNECTED:
      ethernetHasIP = false;

      addLog(
        "Ethernet link disconnected"
      );
      break;

    case ARDUINO_EVENT_ETH_STOP:
      ethernetHasIP = false;

      addLog(
        "Ethernet stopped"
      );
      break;

    default:
      break;
  }
}

void startEthernet() {
  Network.onEvent(
    onNetworkEvent
  );

  SPI.begin(
    ETH_SPI_SCK,
    ETH_SPI_MISO,
    ETH_SPI_MOSI
  );

  bool ok =
    ETH.begin(
      ETH_PHY_TYPE,
      ETH_PHY_ADDR,
      ETH_PHY_CS,
      ETH_PHY_IRQ,
      ETH_PHY_RST,
      SPI
    );

  if (!ok) {
    noteButtonError();

    addLog(
      "ERROR: ETH.begin() failed"
    );
  }
  else {
    addLog(
      "W5500 initialization requested"
    );
  }
}

// =============================================================================
// Web GUI helpers
// =============================================================================

String selectedIf(bool selected) {
  return
    selected
      ? " selected"
      : "";
}

String checkedIf(bool checked) {
  return
    checked
      ? " checked"
      : "";
}

String buildPinOptions(
  uint8_t currentPin
) {
  String html;

  for (
    uint8_t i = 0;
    i < ALLOWED_PIN_COUNT;
    i++
  ) {
    uint8_t pin =
      ALLOWED_PINS[i];

    html +=
      "<option value='" +
      String(pin) +
      "'";

    html +=
      selectedIf(
        pin == currentPin
      );

    html +=
      ">GPIO " +
      String(pin) +
      "</option>";
  }

  return html;
}

String buildActionOptions(
  ActionType current
) {
  String html;

  html +=
    "<option value='0'" +
    selectedIf(
      current == ACTION_UDP
    ) +
    ">UDP</option>";

  html +=
    "<option value='1'" +
    selectedIf(
      current == ACTION_TCP
    ) +
    ">TCP</option>";

  html +=
    "<option value='2'" +
    selectedIf(
      current == ACTION_HTTP_GET
    ) +
    ">HTTP GET</option>";

  html +=
    "<option value='3'" +
    selectedIf(
      current == ACTION_HTTP_POST
    ) +
    ">HTTP POST</option>";

  return html;
}

String buildEndingOptions(
  LineEnding current
) {
  String html;

  html +=
    "<option value='0'" +
    selectedIf(
      current == ENDING_NONE
    ) +
    ">None</option>";

  html +=
    "<option value='1'" +
    selectedIf(
      current == ENDING_CR
    ) +
    ">CR</option>";

  html +=
    "<option value='2'" +
    selectedIf(
      current == ENDING_LF
    ) +
    ">LF</option>";

  html +=
    "<option value='3'" +
    selectedIf(
      current == ENDING_CRLF
    ) +
    ">CRLF</option>";

  return html;
}

String actionFieldName(
  uint8_t triggerIndex,
  const String &field,
  uint8_t actionIndex
) {
  return
    "x" +
    String(triggerIndex) +
    "_" +
    field +
    String(actionIndex);
}

// =============================================================================
// Web GUI
// =============================================================================

void handleRoot() {
  // Stream the HTML response rather than building the complete page in one
  // very large Arduino String. With many trigger/action cards, the old page
  // could fragment/exhaust heap and the browser could receive the page
  // without the JavaScript at the end. That left the status fields at "..."
  // and caused all protocol-specific form fields to remain visible.
  server.sendHeader(
    "Cache-Control",
    "no-store, no-cache, must-revalidate"
  );

  server.setContentLength(
    CONTENT_LENGTH_UNKNOWN
  );

  server.send(
    200,
    "text/html; charset=utf-8",
    ""
  );

  server.sendContent(R"HTML(
<!doctype html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>GPIO Network Gateway</title>

<style>
:root {
  color-scheme: light dark;
  --bg:#101418;
  --card:#192027;
  --card2:#12191f;
  --border:#34414d;
  --text:#eef4f8;
  --muted:#9fb0bf;
  --accent:#3aa0ff;
  --good:#48c774;
  --warn:#ffc857;
}

* {
  box-sizing:border-box;
}

body {
  margin:0;
  font-family:Arial,Helvetica,sans-serif;
  background:var(--bg);
  color:var(--text);
}

.wrap {
  max-width:1260px;
  margin:auto;
  padding:18px;
}

h1 {
  margin:0 0 4px;
  font-size:25px;
}

.sub {
  color:var(--muted);
  margin-bottom:18px;
}

.top {
  display:grid;
  grid-template-columns:repeat(auto-fit,minmax(170px,1fr));
  gap:10px;
  margin-bottom:16px;
}

.stat {
  border:1px solid var(--border);
  background:var(--card);
  border-radius:10px;
  padding:12px;
}

.stat .label {
  color:var(--muted);
  font-size:12px;
}

.stat .value {
  font-size:18px;
  margin-top:4px;
}

.toolbar {
  position:sticky;
  top:0;
  z-index:5;
  background:rgba(16,20,24,.96);
  padding:10px 0;
  display:flex;
  gap:8px;
  flex-wrap:wrap;
}

button {
  border:1px solid var(--border);
  background:#26323d;
  color:var(--text);
  border-radius:7px;
  padding:8px 12px;
  cursor:pointer;
}

button.primary {
  background:var(--accent);
  color:#fff;
  border-color:var(--accent);
}

button.small {
  padding:5px 9px;
  font-size:12px;
}

button:disabled {
  opacity:.55;
  cursor:not-allowed;
}

.grid {
  display:grid;
  grid-template-columns:repeat(auto-fit,minmax(390px,1fr));
  gap:12px;
}

.card {
  border:1px solid var(--border);
  background:var(--card);
  border-radius:10px;
  padding:14px;
}

.row {
  display:grid;
  grid-template-columns:1fr 1fr;
  gap:9px;
  margin-top:9px;
}

.full {
  grid-column:1/-1;
}

label {
  display:block;
  color:var(--muted);
  font-size:12px;
  margin-bottom:4px;
}

input,
select,
textarea {
  width:100%;
  border:1px solid var(--border);
  border-radius:6px;
  padding:8px;
  background:#0f1419;
  color:var(--text);
}

textarea {
  min-height:62px;
  resize:vertical;
}

.head {
  display:flex;
  align-items:center;
  gap:10px;
  margin-bottom:8px;
}

.head strong {
  flex:1;
}

.switchline {
  display:flex;
  gap:7px;
  align-items:center;
  color:var(--text);
  margin:0;
}

.switchline input {
  width:auto;
}

.state {
  font-size:12px;
  border:1px solid var(--border);
  border-radius:12px;
  padding:3px 8px;
}

.triggerMeta {
  display:flex;
  gap:14px;
  flex-wrap:wrap;
  color:var(--muted);
  font-size:12px;
  margin-top:9px;
  align-items:center;
}

.actions {
  margin-top:12px;
}

details.action {
  border:1px solid var(--border);
  border-radius:8px;
  background:var(--card2);
  margin-top:8px;
  overflow:hidden;
}

details.action summary {
  cursor:pointer;
  padding:10px;
  display:flex;
  align-items:center;
  gap:8px;
  list-style:none;
}

details.action summary::-webkit-details-marker {
  display:none;
}

.actionTitle {
  flex:1;
}

.actionBody {
  border-top:1px solid var(--border);
  padding:10px;
}

.actionStatus {
  padding:8px;
  margin-top:9px;
  border-radius:6px;
  background:#0c1115;
  font-family:monospace;
  font-size:12px;
  overflow-wrap:anywhere;
}

.actionTools {
  display:flex;
  align-items:center;
  gap:8px;
  flex-wrap:wrap;
  margin-top:9px;
}

.badge {
  display:inline-block;
  font-size:11px;
  border:1px solid var(--border);
  border-radius:10px;
  padding:2px 6px;
  color:var(--muted);
}

.logs {
  margin-top:16px;
  border:1px solid var(--border);
  background:var(--card);
  border-radius:10px;
  padding:12px;
}

pre {
  white-space:pre-wrap;
  max-height:360px;
  overflow:auto;
  background:#0c1115;
  border-radius:7px;
  padding:10px;
  margin:8px 0 0;
}

.hint {
  color:var(--muted);
  font-size:12px;
  margin-top:8px;
}

.hidden {
  display:none !important;
}

@media(max-width:650px) {
  .grid {
    grid-template-columns:1fr;
  }

  .row {
    grid-template-columns:1fr;
  }

  .wrap {
    padding:10px;
  }
}
</style>
</head>

<body>
<div class="wrap">

<h1>ESP32 GPIO Network Gateway</h1>

<div class="sub">
Waveshare ESP32-S3 PoE Ethernet • Four independent actions per GPIO • UDP / TCP / HTTP GET / HTTP POST
</div>

<div class="top">
  <div class="stat">
    <div class="label">Ethernet</div>
    <div class="value" id="eth">...</div>
  </div>

  <div class="stat">
    <div class="label">IP Address</div>
    <div class="value" id="ip">...</div>
  </div>

  <div class="stat">
    <div class="label">Free Heap</div>
    <div class="value" id="heap">...</div>
  </div>

  <div class="stat">
    <div class="label">Uptime</div>
    <div class="value" id="uptime">...</div>
  </div>

  <div class="stat">
    <div class="label">Button LED</div>
    <div class="value" id="ledState">...</div>
  </div>
</div>

<section class="logs">
  <div style="display:flex;align-items:center;gap:10px;flex-wrap:wrap">
    <strong style="flex:1">Recent Events</strong>
    <button type="button" class="small" id="clearLogBtn">Clear Log</button>
  </div>
  <pre id="logBox">Loading...</pre>
</section>

<form method="post" action="/save">

<div class="toolbar">
  <button class="primary" type="submit">
    Save Configuration
  </button>

  <button type="button" id="refreshBtn">
    Refresh Status
  </button>
</div>

<div class="grid">
)HTML");

  String ledHtml;
  ledHtml.reserve(5000);

  ledHtml +=
    "<section class='card'>";

  ledHtml +=
    "<div class='head'><strong>Illuminated TOM! Button RGB</strong>";

  ledHtml +=
    "<label class='switchline'>";

  ledHtml +=
    "<input type='checkbox' name='leden' value='1'" +
    checkedIf(buttonLed.enabled) +
    "> Enabled</label></div>";

  ledHtml +=
    "<div class='row'>";

  ledHtml +=
    "<div><label>Red GPIO</label><select name='ledr'>" +
    buildPinOptions(buttonLed.redPin) +
    "</select></div>";

  ledHtml +=
    "<div><label>Green GPIO</label><select name='ledg'>" +
    buildPinOptions(buttonLed.greenPin) +
    "</select></div>";

  ledHtml +=
    "<div><label>Blue GPIO</label><select name='ledb'>" +
    buildPinOptions(buttonLed.bluePin) +
    "</select></div>";

  ledHtml +=
    "<div><label>LED Polarity</label><select name='ledah'>";

  ledHtml +=
    "<option value='1'" +
    selectedIf(buttonLed.activeHigh) +
    ">Active HIGH (GPIO HIGH = color ON)</option>";

  ledHtml +=
    "<option value='0'" +
    selectedIf(!buttonLed.activeHigh) +
    ">Active LOW (GPIO LOW = color ON)</option>";

  ledHtml +=
    "</select></div>";

  ledHtml +=
    "<div><label>Blue Activity Hold (ms)</label>";

  ledHtml +=
    "<input type='number' min='50' max='10000' name='ledact' value='" +
    String(buttonLed.activityHoldMs) +
    "'></div>";

  ledHtml +=
    "<div><label>Red Error Hold (ms)</label>";

  ledHtml +=
    "<input type='number' min='250' max='60000' name='leder' value='" +
    String(buttonLed.errorHoldMs) +
    "'></div>";

  ledHtml += "</div>";

  ledHtml +=
    "<div class='actionTools'>";

  ledHtml +=
    "<button type='button' class='small ledTestBtn' data-color='red'>Test Red</button>";

  ledHtml +=
    "<button type='button' class='small ledTestBtn' data-color='green'>Test Green</button>";

  ledHtml +=
    "<button type='button' class='small ledTestBtn' data-color='blue'>Test Blue</button>";

  ledHtml +=
    "<button type='button' class='small ledTestBtn' data-color='off'>Test Off</button>";

  ledHtml += "</div>";

  ledHtml +=
    "<div class='hint'>Default behavior: green = ready, blue = trigger/action activity, red = error; Ethernet-down = slow red blink. Test overrides last 3 seconds.</div>";

  ledHtml +=
    "<div class='hint'>GPIO HIGH is 3.3 V. Do not directly power a 5 V or 12 V illuminated switch from these pins; use transistor/MOSFET drivers if required.</div>";

  ledHtml += "</section>";

  server.sendContent(
    ledHtml
  );

  for (
    uint8_t i = 0;
    i < MAX_TRIGGERS;
    i++
  ) {
    TriggerConfig &cfg =
      configs[i];

    String html;
    html.reserve(12000);

    html +=
      "<section class='card' data-trigger='" +
      String(i) +
      "'>";

    html +=
      "<div class='head'>";

    html +=
      "<strong>GPIO Trigger " +
      String(i + 1) +
      "</strong>";

    html +=
      "<span class='state' id='state" +
      String(i) +
      "'>--</span>";

    html +=
      "<label class='switchline'>";

    html +=
      "<input type='checkbox' name='en" +
      String(i) +
      "' value='1'" +
      checkedIf(cfg.enabled) +
      "> Enabled</label>";

    html += "</div>";

    html += "<div class='row'>";

    html +=
      "<div><label>Name</label>";

    html +=
      "<input name='nm" +
      String(i) +
      "' value='" +
      htmlEscape(cfg.name) +
      "'></div>";

    html +=
      "<div><label>GPIO Pin</label>";

    html +=
      "<select name='pn" +
      String(i) +
      "'>";

    html +=
      buildPinOptions(
        cfg.pin
      );

    html +=
      "</select></div>";

    html +=
      "<div><label>Trigger Polarity</label>";

    html +=
      "<select name='al" +
      String(i) +
      "'>";

    html +=
      "<option value='1'" +
      selectedIf(
        cfg.activeLow
      ) +
      ">Active LOW (closure to GND)</option>";

    html +=
      "<option value='0'" +
      selectedIf(
        !cfg.activeLow
      ) +
      ">Active HIGH</option>";

    html +=
      "</select></div>";

    html +=
      "<div><label>Debounce (ms)</label>";

    html +=
      "<input type='number' min='5' max='5000' name='db" +
      String(i) +
      "' value='" +
      String(cfg.debounceMs) +
      "'></div>";

    html +=
      "<div><label>Lockout (ms)</label>";

    html +=
      "<input type='number' min='0' max='60000' name='lk" +
      String(i) +
      "' value='" +
      String(cfg.lockoutMs) +
      "'></div>";

    html += "</div>";

    html +=
      "<div class='triggerMeta'>";

    html +=
      "<span>Trigger count: <strong id='count" +
      String(i) +
      "'>0</strong></span>";

    html +=
      "<button type='button' class='testAllBtn small' data-trigger='" +
      String(i) +
      "'>Test All Enabled Actions</button>";

    html += "</div>";

    html +=
      "<div class='actions'>";

    for (
      uint8_t a = 0;
      a < MAX_ACTIONS_PER_TRIGGER;
      a++
    ) {
      NetworkActionConfig &action =
        cfg.actions[a];

      String prefix =
        "x" +
        String(i) +
        "_";

      html +=
        "<details class='action' data-trigger='" +
        String(i) +
        "' data-action='" +
        String(a) +
        "'";

      if (
        action.enabled ||
        a == 0
      ) {
        html += " open";
      }

      html += ">";

      html += "<summary>";

      html +=
        "<span class='actionTitle'>Action " +
        String(a + 1) +
        " — <span class='actionTypeText'>" +
        actionName(action.action) +
        "</span></span>";

      html +=
        "<span class='badge' id='actionCount" +
        String(i) +
        "_" +
        String(a) +
        "'>0 sends</span>";

      html +=
        "<label class='switchline'>";

      html +=
        "<input type='checkbox' name='" +
        actionFieldName(i, "en", a) +
        "' value='1'" +
        checkedIf(action.enabled) +
        "> Use</label>";

      html += "</summary>";

      html += "<div class='actionBody'>";

      html += "<div class='row'>";

      html +=
        "<div><label>Action Type</label>";

      html +=
        "<select class='actionSelect' name='" +
        actionFieldName(i, "ac", a) +
        "'>";

      html +=
        buildActionOptions(
          action.action
        );

      html +=
        "</select></div>";

      html +=
        "<div><label>Timeout (ms)</label>";

      html +=
        "<input type='number' min='100' max='30000' name='" +
        actionFieldName(i, "to", a) +
        "' value='" +
        String(action.timeoutMs) +
        "'></div>";

      // TCP / UDP
      html +=
        "<div class='netOnly'><label>Destination Host / IP</label>";

      html +=
        "<input name='" +
        actionFieldName(i, "ho", a) +
        "' value='" +
        htmlEscape(action.host) +
        "' placeholder='10.0.0.50'></div>";

      html +=
        "<div class='netOnly'><label>Destination Port</label>";

      html +=
        "<input type='number' min='1' max='65535' name='" +
        actionFieldName(i, "po", a) +
        "' value='" +
        String(action.port) +
        "'></div>";

      html +=
        "<div class='netOnly'><label>Line Ending</label>";

      html +=
        "<select name='" +
        actionFieldName(i, "le", a) +
        "'>";

      html +=
        buildEndingOptions(
          action.ending
        );

      html +=
        "</select></div>";

      html +=
        "<div class='full netOnly'><label>TCP / UDP Payload</label>";

      html +=
        "<textarea name='" +
        actionFieldName(i, "pl", a) +
        "'>" +
        htmlEscape(action.payload) +
        "</textarea></div>";

      // HTTP
      html +=
        "<div class='full httpOnly'><label>HTTP URL</label>";

      html +=
        "<input name='" +
        actionFieldName(i, "ur", a) +
        "' value='" +
        htmlEscape(action.url) +
        "' placeholder='http://10.0.0.50/api/trigger'></div>";

      // POST
      html +=
        "<div class='full postOnly'><label>POST Content-Type</label>";

      html +=
        "<input name='" +
        actionFieldName(i, "ct", a) +
        "' value='" +
        htmlEscape(action.contentType) +
        "'></div>";

      html +=
        "<div class='full postOnly'><label>POST Body</label>";

      html +=
        "<textarea name='" +
        actionFieldName(i, "pb", a) +
        "'>" +
        htmlEscape(action.postBody) +
        "</textarea></div>";

      html += "</div>";

      html +=
        "<div class='actionTools'>";

      html +=
        "<button type='button' class='testActionBtn small' data-trigger='" +
        String(i) +
        "' data-action='" +
        String(a) +
        "'>Test This Action</button>";

      html += "</div>";

      html +=
        "<div class='actionStatus' id='result" +
        String(i) +
        "_" +
        String(a) +
        "'>";

      html +=
        htmlEscape(
          runtimeState[i]
            .actions[a]
            .lastResult.length()
          ? runtimeState[i]
              .actions[a]
              .lastResult
          : String("Not run yet")
        );

      html += "</div>";

      html += "</div>";
      html += "</details>";
    }

    html += "</div>";
    html += "</section>";

    server.sendContent(html);
  }

  server.sendContent(R"HTML(
</div>
</form>

<div class="hint">
Settings are stored in ESP32 NVS and survive reboot/power loss.
A GPIO closure queues every enabled action for that GPIO.
The actions are independent and may use different protocols and destinations.
</div>

</div>

<script>
function updateActionVisibility(actionBox) {
  const select =
    actionBox.querySelector('.actionSelect');

  if (!select) return;

  const action =
    Number(select.value);

  const net =
    actionBox.querySelectorAll('.netOnly');

  const http =
    actionBox.querySelectorAll('.httpOnly');

  const post =
    actionBox.querySelectorAll('.postOnly');

  net.forEach(el => {
    el.classList.toggle(
      'hidden',
      !(action === 0 || action === 1)
    );
  });

  http.forEach(el => {
    el.classList.toggle(
      'hidden',
      !(action === 2 || action === 3)
    );
  });

  post.forEach(el => {
    el.classList.toggle(
      'hidden',
      action !== 3
    );
  });

  const typeText =
    actionBox.querySelector('.actionTypeText');

  if (typeText) {
    typeText.textContent =
      ['UDP','TCP','HTTP GET','HTTP POST'][action] || 'UNKNOWN';
  }
}

document
  .querySelectorAll('details.action')
  .forEach(actionBox => {
    updateActionVisibility(actionBox);

    const select =
      actionBox.querySelector('.actionSelect');

    if (select) {
      select.addEventListener(
        'change',
        () => updateActionVisibility(actionBox)
      );
    }
  });

async function refreshStatus() {
  try {
    const response =
      await fetch(
        '/api/status',
        {cache:'no-store'}
      );

    const data =
      await response.json();

    document
      .getElementById('eth')
      .textContent =
        data.link ? 'UP' : 'DOWN';

    document
      .getElementById('ip')
      .textContent =
        data.ip;

    document
      .getElementById('heap')
      .textContent =
        data.heap + ' bytes';

    document
      .getElementById('uptime')
      .textContent =
        data.uptime + ' sec';

    const ledState =
      document.getElementById('ledState');

    if (ledState) {
      ledState.textContent =
        data.led
          ? data.led.state
          : 'UNKNOWN';
    }

    data.triggers.forEach(
      (trigger, i) => {
        const state =
          document.getElementById(
            'state' + i
          );

        const count =
          document.getElementById(
            'count' + i
          );

        if (state) {
          state.textContent =
            trigger.enabled
              ? trigger.state
              : 'DISABLED';
        }

        if (count) {
          count.textContent =
            trigger.count;
        }

        trigger.actions.forEach(
          (action, a) => {
            const result =
              document.getElementById(
                'result' +
                i +
                '_' +
                a
              );

            const sendCount =
              document.getElementById(
                'actionCount' +
                i +
                '_' +
                a
              );

            if (result) {
              result.textContent =
                action.result;
            }

            if (sendCount) {
              sendCount.textContent =
                action.count +
                ' sends';
            }
          }
        );
      }
    );
  }
  catch (error) {
    document
      .getElementById('eth')
      .textContent =
        'STATUS ERROR';

    document
      .getElementById('ip')
      .textContent =
        'API unavailable';

    console.error(
      'Status refresh failed:',
      error
    );
  }
}

async function refreshLogs() {
  try {
    const response =
      await fetch(
        '/logs',
        {cache:'no-store'}
      );

    document
      .getElementById('logBox')
      .textContent =
        await response.text();
  }
  catch (error) {
    const box =
      document.getElementById('logBox');

    if (box) {
      box.textContent =
        'Log API error: ' +
        error;
    }
  }
}

document
  .querySelectorAll('.ledTestBtn')
  .forEach(button => {
    button.addEventListener(
      'click',
      async () => {
        button.disabled = true;

        try {
          await fetch(
            '/test-led?c=' +
            encodeURIComponent(
              button.dataset.color
            ),
            {method:'POST'}
          );

          setTimeout(
            refreshStatus,
            100
          );

          setTimeout(
            refreshLogs,
            100
          );
        }
        finally {
          setTimeout(
            () => button.disabled = false,
            400
          );
        }
      }
    );
  });

const clearLogBtn =
  document.getElementById('clearLogBtn');

if (clearLogBtn) {
  clearLogBtn.addEventListener(
    'click',
    async () => {
      clearLogBtn.disabled = true;

      try {
        await fetch(
          '/clear-logs',
          {method:'POST'}
        );

        await refreshLogs();
      }
      finally {
        clearLogBtn.disabled = false;
      }
    }
  );
}

document
  .querySelectorAll('.testActionBtn')
  .forEach(button => {
    button.addEventListener(
      'click',
      async () => {
        button.disabled = true;

        const trigger =
          button.dataset.trigger;

        const action =
          button.dataset.action;

        try {
          await fetch(
            '/test-action?i=' +
            encodeURIComponent(trigger) +
            '&a=' +
            encodeURIComponent(action),
            {method:'POST'}
          );

          setTimeout(
            refreshStatus,
            200
          );

          setTimeout(
            refreshLogs,
            200
          );
        }
        finally {
          setTimeout(
            () => button.disabled = false,
            500
          );
        }
      }
    );
  });

document
  .querySelectorAll('.testAllBtn')
  .forEach(button => {
    button.addEventListener(
      'click',
      async () => {
        button.disabled = true;

        const trigger =
          button.dataset.trigger;

        try {
          await fetch(
            '/test-all?i=' +
            encodeURIComponent(trigger),
            {method:'POST'}
          );

          setTimeout(
            refreshStatus,
            200
          );

          setTimeout(
            refreshLogs,
            200
          );
        }
        finally {
          setTimeout(
            () => button.disabled = false,
            500
          );
        }
      }
    );
  });

document
  .getElementById('refreshBtn')
  .addEventListener(
    'click',
    () => {
      refreshStatus();
      refreshLogs();
    }
  );

refreshStatus();
refreshLogs();

setInterval(
  refreshStatus,
  2000
);

setInterval(
  refreshLogs,
  3000
);
</script>

</body>
</html>
)HTML");

  server.sendContent("");
}

// =============================================================================
// Web save handler
// =============================================================================

void handleSave() {
  if (
    xSemaphoreTake(
      configMutex,
      pdMS_TO_TICKS(2000)
    ) != pdTRUE
  ) {
    server.send(
      503,
      "text/plain",
      "Configuration busy"
    );

    return;
  }

  ButtonLedConfig oldButtonLed =
    buttonLed;

  buttonLed.enabled =
    server.hasArg(
      "leden"
    );

  if (server.hasArg("ledr")) {
    int pin = server.arg("ledr").toInt();
    if (isAllowedPin(pin)) {
      buttonLed.redPin = (uint8_t)pin;
    }
  }

  if (server.hasArg("ledg")) {
    int pin = server.arg("ledg").toInt();
    if (isAllowedPin(pin)) {
      buttonLed.greenPin = (uint8_t)pin;
    }
  }

  if (server.hasArg("ledb")) {
    int pin = server.arg("ledb").toInt();
    if (isAllowedPin(pin)) {
      buttonLed.bluePin = (uint8_t)pin;
    }
  }

  if (server.hasArg("ledah")) {
    buttonLed.activeHigh =
      server.arg("ledah").toInt() == 1;
  }

  if (server.hasArg("ledact")) {
    buttonLed.activityHoldMs =
      boundedU16(
        server.arg("ledact"),
        50,
        10000,
        DEFAULT_LED_ACTIVITY_MS
      );
  }

  if (server.hasArg("leder")) {
    buttonLed.errorHoldMs =
      boundedU16(
        server.arg("leder"),
        250,
        60000,
        DEFAULT_LED_ERROR_MS
      );
  }

  for (
    uint8_t i = 0;
    i < MAX_TRIGGERS;
    i++
  ) {
    configs[i].enabled =
      server.hasArg(
        triggerKey("en", i)
      );

    if (
      server.hasArg(
        triggerKey("nm", i)
      )
    ) {
      configs[i].name =
        server.arg(
          triggerKey("nm", i)
        );

      configs[i].name.trim();

      if (
        configs[i].name.length() == 0
      ) {
        configs[i].name =
          "Input " +
          String(i + 1);
      }
    }

    if (
      server.hasArg(
        triggerKey("pn", i)
      )
    ) {
      int pin =
        server.arg(
          triggerKey("pn", i)
        ).toInt();

      if (
        isAllowedPin(pin)
      ) {
        configs[i].pin =
          (uint8_t)pin;
      }
    }

    if (
      server.hasArg(
        triggerKey("al", i)
      )
    ) {
      configs[i].activeLow =
        server.arg(
          triggerKey("al", i)
        ).toInt() == 1;
    }

    if (
      server.hasArg(
        triggerKey("db", i)
      )
    ) {
      configs[i].debounceMs =
        boundedU16(
          server.arg(
            triggerKey("db", i)
          ),
          5,
          5000,
          DEFAULT_DEBOUNCE_MS
        );
    }

    if (
      server.hasArg(
        triggerKey("lk", i)
      )
    ) {
      configs[i].lockoutMs =
        boundedU16(
          server.arg(
            triggerKey("lk", i)
          ),
          0,
          60000,
          DEFAULT_LOCKOUT_MS
        );
    }

    for (
      uint8_t a = 0;
      a < MAX_ACTIONS_PER_TRIGGER;
      a++
    ) {
      NetworkActionConfig &action =
        configs[i].actions[a];

      action.enabled =
        server.hasArg(
          actionFieldName(
            i,
            "en",
            a
          )
        );

      String key;

      key =
        actionFieldName(
          i,
          "ac",
          a
        );

      if (
        server.hasArg(key)
      ) {
        int type =
          server.arg(key).toInt();

        if (
          type >= ACTION_UDP &&
          type <= ACTION_HTTP_POST
        ) {
          action.action =
            (ActionType)type;
        }
      }

      key =
        actionFieldName(
          i,
          "to",
          a
        );

      if (
        server.hasArg(key)
      ) {
        action.timeoutMs =
          boundedU16(
            server.arg(key),
            100,
            30000,
            DEFAULT_TIMEOUT_MS
          );
      }

      key =
        actionFieldName(
          i,
          "ho",
          a
        );

      if (
        server.hasArg(key)
      ) {
        action.host =
          server.arg(key);

        action.host.trim();
      }

      key =
        actionFieldName(
          i,
          "po",
          a
        );

      if (
        server.hasArg(key)
      ) {
        action.port =
          boundedU16(
            server.arg(key),
            1,
            65535,
            5000
          );
      }

      key =
        actionFieldName(
          i,
          "pl",
          a
        );

      if (
        server.hasArg(key)
      ) {
        action.payload =
          server.arg(key);
      }

      key =
        actionFieldName(
          i,
          "le",
          a
        );

      if (
        server.hasArg(key)
      ) {
        int ending =
          server.arg(key).toInt();

        if (
          ending >= ENDING_NONE &&
          ending <= ENDING_CRLF
        ) {
          action.ending =
            (LineEnding)ending;
        }
      }

      key =
        actionFieldName(
          i,
          "ur",
          a
        );

      if (
        server.hasArg(key)
      ) {
        action.url =
          server.arg(key);

        action.url.trim();
      }

      key =
        actionFieldName(
          i,
          "ct",
          a
        );

      if (
        server.hasArg(key)
      ) {
        action.contentType =
          server.arg(key);

        action.contentType.trim();
      }

      key =
        actionFieldName(
          i,
          "pb",
          a
        );

      if (
        server.hasArg(key)
      ) {
        action.postBody =
          server.arg(key);
      }
    }
  }

  // Disable duplicate enabled GPIO assignments.
  for (
    uint8_t i = 0;
    i < MAX_TRIGGERS;
    i++
  ) {
    if (!configs[i].enabled) {
      continue;
    }

    for (
      uint8_t j = 0;
      j < i;
      j++
    ) {
      if (
        configs[j].enabled &&
        configs[j].pin ==
          configs[i].pin
      ) {
        configs[i].enabled =
          false;

        addLog(
          configs[i].name +
          " disabled: duplicate GPIO " +
          String(configs[i].pin)
        );

        break;
      }
    }
  }

  String ledValidationError;

  if (
    buttonLed.enabled &&
    !validateButtonLedConfig(
      ledValidationError
    )
  ) {
    buttonLed.enabled =
      false;

    addLog(
      "Button RGB disabled: " +
      ledValidationError
    );
  }

  releaseOldButtonLedPin(
    oldButtonLed.redPin
  );
  releaseOldButtonLedPin(
    oldButtonLed.greenPin
  );
  releaseOldButtonLedPin(
    oldButtonLed.bluePin
  );

  saveConfig();

  configureButtonLed();
  configureInputs();

  xSemaphoreGive(
    configMutex
  );

  server.sendHeader(
    "Location",
    "/",
    true
  );

  server.send(
    303,
    "text/plain",
    "Saved"
  );
}

// =============================================================================
// Test handlers
// =============================================================================

void handleTestAction() {
  if (
    !server.hasArg("i") ||
    !server.hasArg("a")
  ) {
    server.send(
      400,
      "text/plain",
      "Missing trigger/action index"
    );

    return;
  }

  int triggerIndex =
    server.arg("i").toInt();

  int actionIndex =
    server.arg("a").toInt();

  if (
    triggerIndex < 0 ||
    triggerIndex >= MAX_TRIGGERS ||
    actionIndex < 0 ||
    actionIndex >= MAX_ACTIONS_PER_TRIGGER
  ) {
    server.send(
      400,
      "text/plain",
      "Invalid trigger/action index"
    );

    return;
  }

  addLog(
    configs[triggerIndex].name +
    " / Action " +
    String(actionIndex + 1) +
    ": manual TEST requested"
  );

  bool queued =
    queueSingleAction(
      (uint8_t)triggerIndex,
      (uint8_t)actionIndex,
      true
    );

  server.send(
    queued ? 202 : 503,
    "text/plain",
    queued ? "Queued" : "Queue full"
  );
}

void handleTestAll() {
  if (
    !server.hasArg("i")
  ) {
    server.send(
      400,
      "text/plain",
      "Missing trigger index"
    );

    return;
  }

  int triggerIndex =
    server.arg("i").toInt();

  if (
    triggerIndex < 0 ||
    triggerIndex >= MAX_TRIGGERS
  ) {
    server.send(
      400,
      "text/plain",
      "Invalid trigger index"
    );

    return;
  }

  uint8_t queued =
    queueAllEnabledActions(
      (uint8_t)triggerIndex
    );

  addLog(
    configs[triggerIndex].name +
    ": manual TEST ALL -> queued " +
    String(queued) +
    " action(s)"
  );

  server.send(
    202,
    "text/plain",
    String(queued) +
    " action(s) queued"
  );
}

// =============================================================================
// Button RGB manual test
// =============================================================================

void handleTestLed() {
  if (!buttonLed.enabled) {
    server.send(
      409,
      "text/plain",
      "Button RGB is disabled"
    );
    return;
  }

  if (!server.hasArg("c")) {
    server.send(
      400,
      "text/plain",
      "Missing color"
    );
    return;
  }

  String color =
    server.arg("c");
  color.toLowerCase();

  uint8_t mask;

  if (color == "red") {
    mask = 0x01;
  }
  else if (color == "green") {
    mask = 0x02;
  }
  else if (color == "blue") {
    mask = 0x04;
  }
  else if (color == "off") {
    mask = 0x00;
  }
  else {
    server.send(
      400,
      "text/plain",
      "Color must be red, green, blue or off"
    );
    return;
  }

  portENTER_CRITICAL(
    &buttonLedMux
  );

  ledManualMask =
    mask;
  ledManualUntilMs =
    millis() +
    3000;

  portEXIT_CRITICAL(
    &buttonLedMux
  );

  addLog(
    "Button RGB manual test: " +
    color
  );

  server.send(
    200,
    "text/plain",
    "LED test: " +
    color
  );
}

// =============================================================================
// JSON status API
// =============================================================================

void handleStatus() {
  server.sendHeader(
    "Cache-Control",
    "no-store"
  );

  String json;

  json.reserve(12000);

  json += "{";

  json += "\"link\":";
  json +=
    ethernetHasIP
      ? "true"
      : "false";

  json += ",\"ip\":\"";

  json +=
    jsonEscape(
      ethernetHasIP
        ? ETH.localIP().toString()
        : String("0.0.0.0")
    );

  json += "\"";

  json += ",\"heap\":";
  json +=
    String(
      ESP.getFreeHeap()
    );

  json += ",\"uptime\":";
  json +=
    String(
      millis() / 1000
    );

  json += ",\"led\":{";

  json += "\"enabled\":";
  json +=
    buttonLed.enabled
      ? "true"
      : "false";

  json += ",\"state\":\"";
  json +=
    jsonEscape(
      currentButtonLedState()
    );
  json += "\"";

  json += ",\"redPin\":";
  json +=
    String(buttonLed.redPin);

  json += ",\"greenPin\":";
  json +=
    String(buttonLed.greenPin);

  json += ",\"bluePin\":";
  json +=
    String(buttonLed.bluePin);

  json += "}";

  json += ",\"triggers\":[";

  if (
    xSemaphoreTake(
      configMutex,
      pdMS_TO_TICKS(1000)
    ) == pdTRUE
  ) {
    for (
      uint8_t i = 0;
      i < MAX_TRIGGERS;
      i++
    ) {
      if (i > 0) {
        json += ",";
      }

      bool active =
        configs[i].activeLow
          ? (
              runtimeState[i]
                .stableState ==
              LOW
            )
          : (
              runtimeState[i]
                .stableState ==
              HIGH
            );

      json += "{";

      json += "\"enabled\":";
      json +=
        configs[i].enabled
          ? "true"
          : "false";

      json += ",\"state\":\"";
      json +=
        active
          ? "CLOSED"
          : "OPEN";
      json += "\"";

      json += ",\"count\":";
      json +=
        String(
          runtimeState[i]
            .triggerCount
        );

      json += ",\"actions\":[";

      for (
        uint8_t a = 0;
        a < MAX_ACTIONS_PER_TRIGGER;
        a++
      ) {
        if (a > 0) {
          json += ",";
        }

        ActionRuntime &rt =
          runtimeState[i]
            .actions[a];

        json += "{";

        json += "\"enabled\":";
        json +=
          configs[i]
            .actions[a]
            .enabled
            ? "true"
            : "false";

        json += ",\"count\":";
        json +=
          String(
            rt.sendCount
          );

        json += ",\"result\":\"";

        json +=
          jsonEscape(
            rt.lastResult.length()
              ? rt.lastResult
              : String("Not run yet")
          );

        json += "\"";

        json += "}";
      }

      json += "]";

      json += "}";
    }

    xSemaphoreGive(
      configMutex
    );
  }

  json += "]}";

  server.send(
    200,
    "application/json",
    json
  );
}

// =============================================================================
// Logs endpoint
// =============================================================================

void handleLogs() {
  server.sendHeader(
    "Cache-Control",
    "no-store"
  );

  String out;

  out.reserve(10000);

  if (
    logMutex &&
    xSemaphoreTake(
      logMutex,
      pdMS_TO_TICKS(1000)
    ) == pdTRUE
  ) {
    uint8_t first =
      (
        logWritePos +
        LOG_LINES -
        logCount
      ) %
      LOG_LINES;

    for (
      uint8_t i = 0;
      i < logCount;
      i++
    ) {
      uint8_t index =
        (first + i) %
        LOG_LINES;

      out +=
        logLines[index];

      out += "\n";
    }

    xSemaphoreGive(
      logMutex
    );
  }

  server.send(
    200,
    "text/plain; charset=utf-8",
    out
  );
}

void handleClearLogs() {
  clearEventLog();

  server.send(
    200,
    "text/plain; charset=utf-8",
    "Log cleared"
  );
}

// =============================================================================
// Web server startup
// =============================================================================

void startWebServer() {
  server.on(
    "/",
    HTTP_GET,
    handleRoot
  );

  server.on(
    "/save",
    HTTP_POST,
    handleSave
  );

  server.on(
    "/test-action",
    HTTP_POST,
    handleTestAction
  );

  server.on(
    "/test-all",
    HTTP_POST,
    handleTestAll
  );

  server.on(
    "/test-led",
    HTTP_POST,
    handleTestLed
  );

  server.on(
    "/api/status",
    HTTP_GET,
    handleStatus
  );

  server.on(
    "/logs",
    HTTP_GET,
    handleLogs
  );

  server.on(
    "/clear-logs",
    HTTP_POST,
    handleClearLogs
  );

  server.onNotFound(
    []() {
      server.send(
        404,
        "text/plain",
        "Not found"
      );
    }
  );

  server.begin();

  addLog(
    "Web server started on TCP port 80"
  );
}

// =============================================================================
// Setup / loop
// =============================================================================

void setup() {
  Serial.begin(115200);
  delay(500);

  logMutex =
    xSemaphoreCreateMutex();

  configMutex =
    xSemaphoreCreateMutex();

  actionQueue =
    xQueueCreate(
      ACTION_QUEUE_LENGTH,
      sizeof(ActionJob)
    );

  if (
    !logMutex ||
    !configMutex ||
    !actionQueue
  ) {
    Serial.println(
      "FATAL: failed to allocate RTOS resources"
    );

    while (true) {
      delay(1000);
    }
  }

  addLog(
    "ESP32 GPIO Network Gateway v4 RGB starting"
  );

  loadConfig();

  String ledValidationError;

  if (
    buttonLed.enabled &&
    !validateButtonLedConfig(
      ledValidationError
    )
  ) {
    buttonLed.enabled =
      false;

    addLog(
      "Button RGB disabled at boot: " +
      ledValidationError
    );
  }

  configureButtonLed();
  runButtonLedSelfTest();

  configureInputs();

  for (
    uint8_t i = 0;
    i < NETWORK_WORKER_COUNT;
    i++
  ) {
    String taskName =
      "net-worker-" +
      String(i + 1);

    xTaskCreate(
      actionWorker,
      taskName.c_str(),
      8192,
      nullptr,
      1,
      nullptr
    );
  }

  startEthernet();

  startWebServer();

  addLog(
    "Startup complete: " +
    String(MAX_TRIGGERS) +
    " GPIO trigger(s), " +
    String(MAX_ACTIONS_PER_TRIGGER) +
    " actions each, RGB button " +
    (
      buttonLed.enabled
        ? "enabled"
        : "disabled"
    )
  );
}

void loop() {
  server.handleClient();

  scanInputs();
  updateButtonLed();

  delay(1);
}
