/*
 * Stillverk - a signal box for wooden trains
 * Control panel for up to three BRIO Smart Tech Sound ("Smart 2.0") engines
 * ------------------------------------------------------------------------
 * The ESP32 acts as a Bluetooth LE central: it scans for the engines,
 * connects to each (no pairing needed) and writes short command frames.
 * Every train has its own speed slider and buttons, so all can be driven
 * at once.
 *
 * NOT affiliated with BRIO. Protocol from community reverse engineering:
 *   https://github.com/cpetrich/Smart-Tech-Sound-BLE   (speed, sound)
 *   https://github.com/Paluche/brio-smart-tech         (lights, checksum)
 *
 * REQUIRES
 *   - A classic ESP32 DevKit (WROOM-32 module). Other ESP32 types need other pins.
 *   - ESP32 board package 3.x or 4.x.
 *   - Library "NimBLE-Arduino" by h2zero, version 2.x (written against 2.6.0).
 *     Do NOT use 3.x/master: its callback API is different.
 *     The library allows 3 connections by default, which is what this needs.
 *
 * WIRING
 *
 *              SLIDER   LIGHT   SOUND
 *   Train 1      34       25      26
 *   Train 2      35       27      14
 *   Train 3      32       13      33
 *   STOP ALL     23
 *   Status LED    2  (on-board on most DevKits)
 *
 *   Slider:  10 k linear potentiometer (slide or rotary).
 *            One end to 3V3, the other end to GND, wiper (middle) to the GPIO.
 *            NEVER use the 5V/VIN pin for the sliders: it would damage the ESP32.
 *            Optional: 100 nF capacitor from wiper to GND for a steadier reading.
 *   Buttons: between the GPIO and GND, no resistors needed.
 *
 * CONTROLS
 *   SLIDER    middle = stop, up = forward (7 steps), down = reverse (7 steps)
 *   LIGHT     click = next colour, hold = lights off
 *   SOUND     click = play sound,  hold = next sound theme
 *             (the engine also STOPS when it plays the sound)
 *   STOP ALL  stops every train
 *
 *   After STOP ALL, a sound, a fresh connection, a stop sign / stop tunnel on
 *   the track, or the stop button on the engine, a train ignores its slider
 *   until the slider has been moved back to the middle. (In the app the slider
 *   springs back by itself; a real slider has to be moved by hand.) This keeps a train
 *   from shooting off because its slider happened to be pushed up.
 *   When a train (re)connects, the panel sends it a stop as soon as its
 *   slider is at the middle, so "slider in the middle" always means stopped.
 *
 * STATUS LED
 *   even slow blink   no train connected
 *   1 or 2 flashes    that many trains connected, still searching
 *   solid             all trains connected
 *
 * WHICH ENGINE IS WHICH TRAIN
 *   All engines have the same name, so they are told apart by address.
 *   With ENGINE_ADDRESSES left empty, the first engine found becomes train 1,
 *   the next train 2 and so on: switch them on one at a time, in order.
 *   The panel remembers that until it is powered off. To make it permanent,
 *   copy the addresses printed in the Serial Monitor into ENGINE_ADDRESSES.
 *
 * FIRST TEST ON A BARE BOARD (nothing wired yet)
 *   Set SLIDERS_FITTED to false below, otherwise the unconnected slider pins
 *   read random values. Then use the Serial Monitor at 115200 baud.
 *   Send a train number, then letters:
 *   1 2 3 = pick train,  f = faster, b = slower/back, s = stop,
 *   l = next light colour, o = lights off, h = play sound,
 *   t = next sound theme, x = stop ALL trains, r = show slider readings.
 *   Example:  2f     (f and b only work while SLIDERS_FITTED is false)
 *
 * KNOWN LIMITATION
 *   While the panel is connecting to an engine (normally about a second,
 *   at most a few), the sliders and buttons are not read.
 *
 * SAFETY
 *   This sketch only ever sends three kinds of frame: speed (01), light (02)
 *   and sound theme (56 AA). The engine also has firmware-update commands
 *   that can brick it. Do not add other command bytes unless you know them.
 */

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <string>

// ----------------------------------------------------------------------------
// Settings you may want to change
// ----------------------------------------------------------------------------
#define TRAIN_COUNT 3            // 1..3

// One row per train: SLIDER, LIGHT, SOUND.  -1 = not fitted.
// Slider pins must be analog inputs on ADC1: GPIO 32, 33, 34, 35, 36 or 39.
const int8_t PINS[][3] = {
  {34, 25, 26},   // train 1
  {35, 27, 14},   // train 2
  {32, 13, 33},   // train 3
};
const int8_t PIN_STOP_ALL = 23;  // -1 = not fitted
const int8_t PIN_LED      = 2;   // -1 = no status LED
const bool   LED_ACTIVE_HIGH = true;

// false = no sliders wired: slider pins are ignored and speed comes from the
// Serial Monitor keys f / b / s. Use this for the first test on a bare board.
const bool SLIDERS_FITTED = true;

// Slider calibration, in millivolts at the wiper. The ESP32 cannot measure
// right down to 0 V or up to 3.3 V, so the ends are set a little inside.
// Send 'r' in the Serial Monitor to see your own readings.
const int32_t SLIDER_MIN_MV    = 200;    // fully down
const int32_t SLIDER_CENTRE_MV = 1650;   // middle = stop
const int32_t SLIDER_MAX_MV    = 3050;   // fully up
const bool    SLIDER_INVERT    = false;  // true if up and down are swapped
const float   SLIDER_DEAD_ZONE = 0.15f;  // stop zone around the middle (share of half the travel)
const float   SLIDER_HYSTERESIS = 0.03f; // keeps a step from flickering at its edge

// Optional: lock each train to one engine. Lower case, e.g. "aa:bb:cc:dd:ee:ff".
// Empty = learn in the order the engines are found (see header).
const char* const ENGINE_ADDRESSES[] = {"", "", ""};

const uint8_t LIGHT_BRIGHTNESS = 15;    // 0..15

// The engine sets its own headlights when the speed changes (e.g. red when
// reversing). With this on, the panel sends your chosen colour again shortly
// after every speed command so your choice sticks. Not confirmed on a real
// engine: if the lights or driving behave oddly, set this to false first.
const bool     RESEND_LIGHT_AFTER_SPEED = true;
const uint32_t RESEND_LIGHT_DELAY_MS    = 250;

// Like the app, whose slider springs back to the middle: when the engine
// reports that it was stopped at a stop sign / stop tunnel, or by the stop
// button on its roof, the panel treats the train as stopped and ignores the
// slider until it has been moved back to the middle. Nothing is sent to the
// engine in response. The report format depends on the engine's firmware; if
// trains refuse to drive for no reason, set this to false.
const bool    FOLLOW_ENGINE_STOPS = true;
const uint8_t STOP_TUNNEL_TYPE    = 0x02;   // "Stop" in the engine's tunnel reports

const uint32_t DEBOUNCE_MS        = 30;
const uint32_t HOLD_MS            = 700;
const uint32_t SLIDER_POLL_MS     = 20;
const uint32_t SPEED_MIN_GAP_MS   = 100;    // at most ten speed commands a second per train
const uint32_t CONNECT_TIMEOUT_MS = 3000;
const uint32_t RETRY_BACKOFF_MS   = 10000;  // wait this long after a failed connect
const uint32_t SCAN_ROUND_MS      = 10000;  // the search restarts this often, because one
                                            // round reports each engine only once

static_assert(TRAIN_COUNT >= 1, "TRAIN_COUNT must be at least 1");
static_assert(sizeof(PINS) / sizeof(PINS[0]) >= TRAIN_COUNT, "PINS needs one row per train");
static_assert(sizeof(ENGINE_ADDRESSES) / sizeof(ENGINE_ADDRESSES[0]) >= TRAIN_COUNT,
              "ENGINE_ADDRESSES needs one entry per train");
#if defined(NIMBLE_MAX_CONNECTIONS) && (NIMBLE_MAX_CONNECTIONS < TRAIN_COUNT)
#error "Raise CONFIG_BT_NIMBLE_MAX_CONNECTIONS in the library's nimconfig.h to at least TRAIN_COUNT"
#endif

// ----------------------------------------------------------------------------
// Protocol constants
// ----------------------------------------------------------------------------
static const NimBLEUUID SERVICE_UUID("b11b0001-bf9b-4a20-ba07-9218fec577d7");
static const NimBLEUUID COMMAND_UUID("b11b0002-bf9b-4a20-ba07-9218fec577d7");
static const NimBLEUUID NOTIFY_UUID ("b11b0003-bf9b-4a20-ba07-9218fec577d7");
static const char*      ENGINE_NAME = "Smart 2.0";

const int8_t MAX_THROTTLE = 7;   // 7 steps forward, 7 steps reverse

// Light value = colour index * 16 + brightness. Colour names follow Paluche's
// table; they are that author's reading and may not match what you see
// (another source swaps Blue and Light blue). Reorder to taste.
struct LightColour { const char* name; uint8_t index; };
const LightColour COLOURS[] = {
  {"White", 10}, {"Yellow", 1}, {"Orange", 2}, {"Red", 3}, {"Pink", 4},
  {"Purple", 5}, {"Blue", 6}, {"Light blue", 7}, {"Cyan", 8}, {"Green", 9},
};
const uint8_t COLOUR_COUNT = sizeof(COLOURS) / sizeof(COLOURS[0]);

const char* const SOUND_NAMES[] = {"Honk", "Whistle", "Horn", "Spaceship"};
const uint8_t SOUND_COUNT = 4;   // sent as 0xF0 + n

// ----------------------------------------------------------------------------
// Types. Declared before the first function because the Arduino build
// generates function prototypes that refer to them.
// ----------------------------------------------------------------------------
enum ButtonEvent { EV_NONE, EV_CLICK, EV_HOLD };

struct Button {
  int8_t   pin            = -1;
  bool     clickOnRelease = false;  // false: click fires on press (fast).
                                    // true: click fires on release, unless it became a hold
  bool     pressed   = false;
  bool     lastRaw   = false;
  bool     holdFired = false;
  uint32_t changedAt = 0;
  uint32_t pressedAt = 0;
};

struct Train {
  uint8_t number = 0;                       // 1-based, for messages

  // Bluetooth
  NimBLEClient*               client = nullptr;
  NimBLERemoteCharacteristic* cmdChr = nullptr;
  volatile bool connected = false;
  volatile bool engineStopSeen = false;     // set by the notification callback
  bool          writeWithResponse = false;
  std::string   address;                    // fixed in settings, or learned
  bool          addressFixed = false;       // true = from ENGINE_ADDRESSES, never replaced
  uint32_t      retryAt = 0;                // do not try to connect before this time
  bool          retryWait = false;

  // What the panel last told the engine
  int8_t  throttle    = 0;                  // -7..+7, 0 = stopped
  bool    speedKnown  = true;               // false = engine may not be at 'throttle' any more
  uint8_t colourPos  = 0;                  // position in COLOURS[]
  bool    lightOn     = false;
  bool    lightChosen = false;              // the light button has been used
  uint8_t soundTheme  = 0;
  bool     lightResendPending = false;
  uint32_t lightResendAt      = 0;
  uint32_t lastSpeedAt        = 0;

  // Speed slider
  int8_t sliderPin   = -1;
  bool   sliderReady = false;               // at least one reading taken
  float  sliderMv    = 0.0f;                // smoothed reading
  int8_t sliderStep  = 0;                   // where the slider is: -7..+7
  bool   armed       = false;               // false = ignore the slider until it is at the middle

  Button light, sound;
};

// ----------------------------------------------------------------------------
// State
// ----------------------------------------------------------------------------
static Train  trains[TRAIN_COUNT];
static Button stopAllButton;

static NimBLEAddress   targetAddress;                    // engine to connect to
static volatile int8_t targetSlot = -1;                  // which train it becomes
static volatile bool   doConnect  = false;               // set in scan callback
static volatile bool   needScan   = false;               // set in disconnect callback

static uint8_t  serialTrain  = 0;   // train picked in the Serial Monitor (0-based)
static uint32_t lastSliderPoll = 0;

static bool hasSlider(const Train& t) { return SLIDERS_FITTED && t.sliderPin >= 0; }

// ----------------------------------------------------------------------------
// Sending commands
// ----------------------------------------------------------------------------
// Frame: AA | length | payload... | checksum
// checksum = the byte that makes (length + payload bytes + checksum) == 0 mod 256
static bool sendPayload(Train& t, const uint8_t* payload, uint8_t len) {
  uint8_t frame[8];
  if (len == 0 || len > sizeof(frame) - 3) return false;

  uint8_t sum = len;
  frame[0] = 0xAA;
  frame[1] = len;
  for (uint8_t i = 0; i < len; i++) {
    frame[2 + i] = payload[i];
    sum += payload[i];
  }
  frame[2 + len] = (uint8_t)(0 - sum);

  if (!t.connected || t.cmdChr == nullptr) {
    Serial.printf("  T%u not connected, command dropped\n", t.number);
    return false;
  }
  bool ok = t.cmdChr->writeValue(frame, (size_t)(len + 3), t.writeWithResponse);

  Serial.printf("  T%u %s:", t.number, ok ? "sent" : "SEND FAILED");
  for (uint8_t i = 0; i < len + 3; i++) Serial.printf(" %02x", frame[i]);
  Serial.println();
  return ok;
}

// 0 = stop, +1..+7 -> 0x02..0x08 forward, -1..-7 -> 0x12..0x18 reverse.
// (0x01 and 0x11 exist but are too weak to move the train, so they are skipped.)
static uint8_t speedByte(int8_t throttle) {
  if (throttle > 0) return (uint8_t)(throttle + 1);
  if (throttle < 0) return (uint8_t)(0x11 + (-throttle));
  return 0x00;
}

static void sendLight(Train& t) {
  uint8_t value = t.lightOn ? (uint8_t)(COLOURS[t.colourPos].index * 16 + LIGHT_BRIGHTNESS) : 0x00;
  Serial.printf("T%u light: %s\n", t.number, t.lightOn ? COLOURS[t.colourPos].name : "off");
  const uint8_t payload[] = {0x02, value};
  sendPayload(t, payload, sizeof(payload));
}

static void sendSpeed(Train& t) {
  Serial.printf("T%u throttle: %d\n", t.number, t.throttle);
  const uint8_t payload[] = {0x01, speedByte(t.throttle)};
  t.speedKnown = sendPayload(t, payload, sizeof(payload));   // a failed send is retried
  t.lastSpeedAt = millis();

  if (RESEND_LIGHT_AFTER_SPEED && t.lightChosen) {
    t.lightResendPending = true;
    t.lightResendAt = millis() + RESEND_LIGHT_DELAY_MS;
  }
}

// The train has been stopped by something other than its slider: ignore the
// slider until it has been back at the middle.
static void disarmSlider(Train& t) {
  const bool wasArmed = t.armed;
  t.armed = false;
  if (wasArmed && hasSlider(t) && t.sliderStep != 0) {   // say it once, not on every repeat
    Serial.printf("T%u: move the slider to the middle to drive again\n", t.number);
  }
}

static void sendSound(Train& t) {
  Serial.printf("T%u sound: %s\n", t.number, SOUND_NAMES[t.soundTheme]);
  const uint8_t payload[] = {0x56, 0xAA, (uint8_t)(0xF0 + t.soundTheme)};
  sendPayload(t, payload, sizeof(payload));
  // Per the protocol notes this command also stops the train. That is not
  // confirmed, so if the train was moving the speed is marked unknown: the
  // slider then sends a definite stop when it is back at the middle.
  // (If it was already stopped, no extra frame is sent that could cut the sound.)
  if (t.throttle != 0) t.speedKnown = false;
  t.throttle = 0;
  disarmSlider(t);
}

// ----------------------------------------------------------------------------
// Actions (shared by the controls and the Serial test keys)
// ----------------------------------------------------------------------------
static void actFaster(Train& t) { if (t.throttle <  MAX_THROTTLE) t.throttle++; sendSpeed(t); }
static void actSlower(Train& t) { if (t.throttle > -MAX_THROTTLE) t.throttle--; sendSpeed(t); }

static void actStop(Train& t) {
  t.throttle = 0;
  sendSpeed(t);
  disarmSlider(t);
}

static void actStopAll() {
  Serial.println("STOP ALL");
  for (Train& t : trains) {
    t.throttle = 0;
    if (t.connected) sendSpeed(t);
    disarmSlider(t);
  }
}

static void actLightNext(Train& t) {
  if (t.lightOn) t.colourPos = (t.colourPos + 1) % COLOUR_COUNT;   // first click just turns on
  t.lightOn = true;
  t.lightChosen = true;
  sendLight(t);
}
static void actLightOff(Train& t) {
  t.lightOn = false;
  t.lightChosen = true;
  sendLight(t);
}
static void actSoundPlay(Train& t) { sendSound(t); }
static void actSoundNext(Train& t) { t.soundTheme = (t.soundTheme + 1) % SOUND_COUNT; sendSound(t); }

// ----------------------------------------------------------------------------
// Speed sliders
// ----------------------------------------------------------------------------
// Slider position as -1.0 (fully down) .. 0 (middle) .. +1.0 (fully up).
static float sliderPosition(float mv) {
  float p;
  if (mv >= (float)SLIDER_CENTRE_MV) {
    p = (mv - (float)SLIDER_CENTRE_MV) / (float)(SLIDER_MAX_MV - SLIDER_CENTRE_MV);
  } else {
    p = (mv - (float)SLIDER_CENTRE_MV) / (float)(SLIDER_CENTRE_MV - SLIDER_MIN_MV);
  }
  if (p > 1.0f)  p = 1.0f;
  if (p < -1.0f) p = -1.0f;
  return SLIDER_INVERT ? -p : p;
}

// Position -> throttle step. The stop zone is around the middle; the rest of
// each half is split into 7 equal steps.
static int8_t stepOfPosition(float p) {
  const float a = (p < 0.0f) ? -p : p;
  if (a < SLIDER_DEAD_ZONE) return 0;
  int k = 1 + (int)((a - SLIDER_DEAD_ZONE) / (1.0f - SLIDER_DEAD_ZONE) * (float)MAX_THROTTLE);
  if (k > MAX_THROTTLE) k = MAX_THROTTLE;
  return (int8_t)((p > 0.0f) ? k : -k);
}

static void readSlider(Train& t) {
  if (!hasSlider(t)) return;

  int32_t sum = 0;
  for (uint8_t i = 0; i < 4; i++) sum += (int32_t)analogReadMilliVolts((uint8_t)t.sliderPin);
  const float mv = (float)sum / 4.0f;

  if (!t.sliderReady) {
    t.sliderMv = mv;
    t.sliderReady = true;
    t.sliderStep = stepOfPosition(sliderPosition(mv));
    return;
  }
  t.sliderMv += 0.3f * (mv - t.sliderMv);            // light smoothing

  // Only change step when the slider is clearly outside the current one.
  const float  p  = sliderPosition(t.sliderMv);
  const int8_t lo = stepOfPosition(p - SLIDER_HYSTERESIS);
  const int8_t hi = stepOfPosition(p + SLIDER_HYSTERESIS);
  if (t.sliderStep < lo || t.sliderStep > hi) t.sliderStep = stepOfPosition(p);
}

static void driveFromSlider(Train& t) {
  if (!hasSlider(t) || !t.sliderReady) return;

  if (!t.armed) {
    if (t.sliderStep != 0) return;       // still waiting for the middle
    t.armed = true;
  }
  if (!t.connected) return;
  if (t.speedKnown && t.sliderStep == t.throttle) return;
  if (millis() - t.lastSpeedAt < SPEED_MIN_GAP_MS) return;   // the newest position is sent next time

  t.throttle = t.sliderStep;
  sendSpeed(t);
}

static void printSliders() {
  if (!SLIDERS_FITTED) {
    Serial.println("SLIDERS_FITTED is false: sliders are not read");
    return;
  }
  for (const Train& t : trains) {
    if (t.sliderPin < 0) continue;
    Serial.printf("T%u slider: %d mV, position %+.2f, step %d%s\n", t.number, (int)t.sliderMv,
                  (double)sliderPosition(t.sliderMv), t.sliderStep,
                  t.armed ? "" : " (waiting for middle)");
  }
}

// ----------------------------------------------------------------------------
// Buttons (active low, internal pull-up, debounced)
// ----------------------------------------------------------------------------
static void beginButton(Button& b, int8_t pin, bool clickOnRelease) {
  b.pin = pin;
  b.clickOnRelease = clickOnRelease;
  if (pin >= 0) pinMode(pin, INPUT_PULLUP);
}

static ButtonEvent pollButton(Button& b) {
  if (b.pin < 0) return EV_NONE;
  const uint32_t now = millis();
  const bool raw = (digitalRead(b.pin) == LOW);

  if (raw != b.lastRaw) {
    b.lastRaw = raw;
    b.changedAt = now;
  }

  if (raw != b.pressed && (now - b.changedAt) >= DEBOUNCE_MS) {
    b.pressed = raw;
    if (raw) {                       // pressed down
      b.pressedAt = now;
      b.holdFired = false;
      if (!b.clickOnRelease) return EV_CLICK;
    } else {                         // released
      if (b.clickOnRelease && !b.holdFired) return EV_CLICK;
    }
  }

  if (b.pressed && !b.holdFired && (now - b.pressedAt) >= HOLD_MS) {
    b.holdFired = true;
    return EV_HOLD;
  }
  return EV_NONE;
}

static void pollTrainButtons(Train& t) {
  switch (pollButton(t.light)) {
    case EV_CLICK: actLightNext(t); break;
    case EV_HOLD:  actLightOff(t);  break;
    default: break;
  }
  switch (pollButton(t.sound)) {
    case EV_CLICK: actSoundPlay(t); break;
    case EV_HOLD:  actSoundNext(t); break;
    default: break;
  }
}

// ----------------------------------------------------------------------------
// Bluetooth
// ----------------------------------------------------------------------------
static uint8_t connectedCount() {
  uint8_t n = 0;
  for (const Train& t : trains) if (t.connected) n++;
  return n;
}

// Which train should the engine with this address become? -1 = none.
// 1. An engine we already know goes back to its own train.
// 2. An unknown engine takes the first train that has no engine yet.
// 3. Otherwise it replaces a learned (not fixed) engine that is not connected,
//    so a swapped-in engine, or one whose address changed, still gets a train.
static int8_t slotForAddress(const std::string& addr) {
  for (uint8_t i = 0; i < TRAIN_COUNT; i++) {
    if (trains[i].address == addr) return (int8_t)i;
  }
  for (uint8_t i = 0; i < TRAIN_COUNT; i++) {
    if (trains[i].address.empty()) return (int8_t)i;
  }
  for (uint8_t i = 0; i < TRAIN_COUNT; i++) {
    if (!trains[i].addressFixed && !trains[i].connected) return (int8_t)i;
  }
  return -1;
}

// Callbacks run on the Bluetooth task: keep them short, only set flags.
// The train table is only changed by loop() while doConnect is true, and this
// callback does nothing while doConnect is true, so the two never overlap.
class ScanCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    if (doConnect) return;

    const bool nameMatch = dev->haveName() && dev->getName().find(ENGINE_NAME) != std::string::npos;
    const bool svcMatch  = dev->isAdvertisingService(SERVICE_UUID);
    if (!nameMatch && !svcMatch) return;

    const int8_t slot = slotForAddress(dev->getAddress().toString());
    if (slot < 0) return;                                   // all trains taken by other engines
    const Train& t = trains[slot];
    if (t.connected) return;
    if (t.retryWait && (int32_t)(millis() - t.retryAt) < 0) return;   // recently failed

    // Set the flag before stopping: stop() ends the search round, and loop()
    // must already know a connect is pending when it sees that.
    targetAddress = dev->getAddress();
    targetSlot = slot;
    doConnect = true;
    NimBLEDevice::getScan()->stop();
  }

  // A search round ended (timed out or was stopped): let loop() start the next.
  void onScanEnd(const NimBLEScanResults& results, int reason) override {
    (void)results;
    (void)reason;
    needScan = true;
  }
};

class ClientCallbacks : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient* c, int reason) override {
    for (Train& t : trains) {
      if (t.client == c) {
        t.connected = false;
        Serial.printf("T%u disconnected (reason %d)\n", t.number, reason);
      }
    }
    needScan = true;
  }
};

static ScanCallbacks   scanCallbacks;
static ClientCallbacks clientCallbacks;

// Everything an engine tells us (button presses, action tunnels, command
// echoes) is printed, which helps when exploring the protocol. Two reports are
// also acted on: the roof stop button and the "Stop" tunnel. This runs on the
// Bluetooth task, so it only sets a flag; loop() does the rest.
// Report frame: AA | length | payload... | checksum
//   roof stop button:  payload 80 01
//   action tunnel:     payload 81 <type> ...   (type 02 = Stop)
static void onEngineNotification(uint8_t trainIndex, const uint8_t* data, size_t len) {
  const char* note = "";
  bool stopped = false;
  if (len >= 5 && data[0] == 0xAA && (size_t)data[1] + 3 <= len) {
    const uint8_t  payloadLen = data[1];
    const uint8_t* payload    = data + 2;
    if (payloadLen == 2 && payload[0] == 0x80 && payload[1] == 0x01) {
      note = "  <- stop button on the engine";
      stopped = true;
    } else if (payloadLen >= 2 && payload[0] == 0x81 && payload[1] == STOP_TUNNEL_TYPE) {
      note = "  <- stop sign / stop tunnel";
      stopped = true;
    }
  }
  if (stopped && FOLLOW_ENGINE_STOPS && trainIndex < TRAIN_COUNT) {
    trains[trainIndex].engineStopSeen = true;
  }

  Serial.printf("  T%u engine:", trainIndex + 1);
  for (size_t i = 0; i < len; i++) Serial.printf(" %02x", data[i]);
  Serial.println(note);
}

static void startScanIfNeeded() {
  if (connectedCount() >= TRAIN_COUNT) return;
  NimBLEScan* scan = NimBLEDevice::getScan();
  if (scan->isScanning()) return;
  // Milliseconds; onScanEnd asks for the next round. If the search could not
  // start, ask again so the panel never stops looking for dropped trains.
  if (!scan->start(SCAN_ROUND_MS)) needScan = true;
}

static bool connectTrain(Train& t) {
  const std::string addr = targetAddress.toString();

  if (t.client == nullptr) {
    t.client = NimBLEDevice::createClient();
    if (t.client == nullptr) {
      Serial.println("Could not create BLE client");
      return false;
    }
    t.client->setClientCallbacks(&clientCallbacks, false);
    t.client->setConnectTimeout(CONNECT_TIMEOUT_MS);
    // 15 ms connection interval (12 x 1.25 ms), which the library's own example
    // calls safe for 3 clients, and a 4 s link-loss timeout (400 x 10 ms) so a
    // train passing behind furniture is not dropped at once.
    t.client->setConnectionParams(12, 12, 0, 400);
  }

  Serial.printf("T%u connecting to %s ...\n", t.number, addr.c_str());
  if (!t.client->connect(targetAddress)) {
    Serial.printf("T%u connect failed\n", t.number);
    return false;
  }

  NimBLERemoteService* svc = t.client->getService(SERVICE_UUID);
  NimBLERemoteCharacteristic* chr = (svc != nullptr) ? svc->getCharacteristic(COMMAND_UUID) : nullptr;
  if (chr == nullptr) {
    Serial.println("Engine service/characteristic not found - not a Smart 2.0 engine?");
    t.client->disconnect();
    return false;
  }

  NimBLERemoteCharacteristic* ntf = svc->getCharacteristic(NOTIFY_UUID);
  if (ntf != nullptr && ntf->canNotify()) {
    const uint8_t trainIndex = (uint8_t)(t.number - 1);
    const bool ok = ntf->subscribe(true,
      [trainIndex](NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
        onEngineNotification(trainIndex, data, len);
      });
    if (!ok) Serial.printf("T%u notification subscribe failed (ignored)\n", t.number);
  }

  // The sources disagree on the write type (the app uses write-with-response,
  // the Rust libraries write-without-response), so use what the engine offers.
  t.writeWithResponse = !chr->canWriteNoResponse() && chr->canWrite();

  // Fresh connection: the panel does not know what the engine is doing (it may
  // have kept driving after a dropped link). Connecting never makes it move:
  // the slider is ignored until it is at the middle, and at that moment the
  // panel sends a stop so that "slider in the middle" always means stopped.
  t.cmdChr = chr;
  t.throttle = 0;
  t.speedKnown = false;
  t.armed = false;
  t.engineStopSeen = false;
  t.lightOn = false;
  t.lightChosen = false;
  t.lightResendPending = false;

  // The link may have dropped while services were being discovered.
  t.connected = t.client->isConnected();
  if (!t.connected) {
    Serial.printf("T%u link dropped during setup\n", t.number);
    return false;
  }

  if (!t.addressFixed) t.address = addr;        // remember: this engine is this train
  Serial.printf("T%u connected to %s (write %s response). %u of %u trains ready.\n",
                t.number, addr.c_str(), t.writeWithResponse ? "with" : "without",
                connectedCount(), (unsigned)TRAIN_COUNT);
  return true;
}

// ----------------------------------------------------------------------------
// Status LED and Serial test keys
// ----------------------------------------------------------------------------
static void updateLed() {
  if (PIN_LED < 0) return;
  const uint8_t n = connectedCount();
  const uint32_t now = millis();
  bool on;
  if (n >= TRAIN_COUNT) {
    on = true;                                   // all connected: solid
  } else if (n == 0) {
    on = (now / 500) % 2 == 0;                   // none: even slow blink
  } else {
    // n short flashes, then a pause. Each flash slot is 300 ms (150 on, 150 off).
    const uint32_t phase = now % (n * 300UL + 1000UL);
    on = phase < n * 300UL && (phase % 300UL) < 150UL;
  }
  digitalWrite(PIN_LED, (on == LED_ACTIVE_HIGH) ? HIGH : LOW);
}

static void pollSerial() {
  while (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch >= '1' && ch < '1' + TRAIN_COUNT) {
      serialTrain = (uint8_t)(ch - '1');
      Serial.printf("Serial keys now drive train %u\n", serialTrain + 1);
      continue;
    }
    Train& t = trains[serialTrain];
    switch (ch) {
      case 'f':
      case 'b':
        if (hasSlider(t)) {
          Serial.printf("T%u speed comes from its slider (SLIDERS_FITTED is true)\n", t.number);
        } else if (ch == 'f') {
          actFaster(t);
        } else {
          actSlower(t);
        }
        break;
      case 's': actStop(t);      break;
      case 'l': actLightNext(t); break;
      case 'o': actLightOff(t);  break;
      case 'h': actSoundPlay(t); break;
      case 't': actSoundNext(t); break;
      case 'x': actStopAll();    break;
      case 'r': printSliders();  break;
      default: break;            // ignore line endings and anything else
    }
  }
}

// ----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.printf("Stillverk, %u train(s), sliders %s\n", (unsigned)TRAIN_COUNT,
                SLIDERS_FITTED ? "ON" : "OFF (speed from Serial keys f/b/s)");

  if (PIN_LED >= 0) pinMode(PIN_LED, OUTPUT);
  beginButton(stopAllButton, PIN_STOP_ALL, false);

  for (uint8_t i = 0; i < TRAIN_COUNT; i++) {
    Train& t = trains[i];
    t.number  = i + 1;
    t.address = ENGINE_ADDRESSES[i];
    t.addressFixed = !t.address.empty();
    t.sliderPin = PINS[i][0];
    beginButton(t.light, PINS[i][1], true);
    beginButton(t.sound, PINS[i][2], true);
  }

  NimBLEDevice::init("Stillverk");
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&scanCallbacks, false);
  scan->setActiveScan(true);   // needed to receive the device name
  scan->setInterval(100);      // milliseconds
  scan->setWindow(60);         // leaves air time for the trains already connected
  Serial.println("Searching for engines...");
  startScanIfNeeded();
}

void loop() {
  if (doConnect) {
    const int8_t slot = targetSlot;
    if (slot >= 0 && slot < TRAIN_COUNT) {
      Train& t = trains[slot];
      if (connectTrain(t)) {
        t.retryWait = false;
      } else {
        t.retryAt = millis() + RETRY_BACKOFF_MS;
        t.retryWait = true;
      }
    }
    doConnect = false;          // only now may the scan callback pick a new engine
    needScan = true;
  }

  // Safety net in case a disconnect was missed by the callback.
  for (Train& t : trains) {
    if (t.connected && (t.client == nullptr || !t.client->isConnected())) {
      t.connected = false;
      needScan = true;
    }
  }
  if (needScan && !doConnect) {
    needScan = false;
    startScanIfNeeded();
  }

  if (pollButton(stopAllButton) == EV_CLICK) actStopAll();   // stop is checked first

  // The engine reported that it was stopped (stop sign or roof button): follow
  // it without sending anything, and wait for the slider to return to the middle.
  for (Train& t : trains) {
    if (t.engineStopSeen) {
      t.engineStopSeen = false;
      if (t.throttle != 0 || t.armed) Serial.printf("T%u was stopped at the engine\n", t.number);
      // The report is taken as "probably stopped", not as certain: if the train
      // was moving, the slider sends a definite stop once it is at the middle.
      if (t.throttle != 0) t.speedKnown = false;
      t.throttle = 0;
      t.lightResendPending = false;
      disarmSlider(t);
    }
  }

  if (millis() - lastSliderPoll >= SLIDER_POLL_MS) {
    lastSliderPoll = millis();
    for (Train& t : trains) readSlider(t);
  }
  for (Train& t : trains) {
    driveFromSlider(t);
    pollTrainButtons(t);
  }
  pollSerial();

  for (Train& t : trains) {
    if (t.lightResendPending && (int32_t)(millis() - t.lightResendAt) >= 0) {
      t.lightResendPending = false;
      if (t.connected) sendLight(t);
    }
  }

  updateLed();
  delay(5);
}
