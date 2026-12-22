/*
  WaVeMe RPM and velocity reader

  Features
  - Analog Hall sensor on GPIO34, 2 magnets on the shaft (set MAGNETS in Section 5)
  - RPM from the number of Hall pulses in each 500 ms measurement window
  - Velocity V = a + b * rpm / 60 (ISO 3455 form, with configurable a and b)
  - RECORD button (GPIO33 to GND): hold 500 ms to start a recording with a
    blinking recording icon; the recording summary is printed when it ends
  - NAV buttons (UP GPIO26, DOWN GPIO25, other side to GND): on the main screen,
    tap UP to start or reset average velocity, hold UP for the normal RPM view,
    and tap DOWN to cycle velocity units. Hold both NAV buttons to enter
    Calibration, where recording length can be set between recordings.
  - POWER button (GPIO32 to GND): hold 1.5 seconds on the idle main screen
    to enter deep sleep. Hold 500 ms to wake (the sketch restarts).
  - Battery reader: GPIO35 measures the battery (the board's built-in divider, battery
    volts = pin volts x BAT_DIVIDER). The charge percentage (estimated from the voltage)
    or the battery voltage is shown with a bar at the top right.
  - Display is drawn inside an adjustable "usable window" so everything stays
    visible when part of the screen is covered
  - Real-time clock (DS3231 module) gives the date and time of each recording
  - SD card logging: detailed readings are written during a recording to a
    dated file such as /Waveme/data/12-03-2026.csv. No summary records.csv
    file is created.
  - SD card detection: the module has no card-detect switch, so the sketch
    checks for card removal and reinsertion between recordings. The SD icon
    indicates when the card is ready.

  Wiring
    OLED + DS3231 clock (share the I2C bus), right header, top to bottom:
      3V3 -> VCC    GND -> GND    GPIO22 -> SCL    GPIO21 -> SDA
    SD card: built-in TF slot on the board (nothing to wire). Insert a card
      (FAT32) into the slot on the back of the board.
    Battery: 18650 in the board's holder (or a LiPo on the battery connector).
    NAV buttons (other side of each button to GND):
      NAV UP -> GPIO26     NAV DOWN -> GPIO25
    Sensor connector (4 pogo pins): 3 are used by the sensor (VCC, GND, signal).
      The spare 4th pin is the detect switch: on the SENSOR side join it to the
      sensor's GND pin; on the BOARD side it goes to GPIO27. No resistor needed.

  Serial Monitor (115200 baud, line ending = Newline):
    s                     print whether the sensor is connected
    l<n> r<n> t<n> b<n>   hidden pixels on left / right / top / bottom (e.g. r20)
    w                     toggle a border around the usable window
    z                     reset margins to 0
    T<date time>          set the clock, e.g.  T2026-11-15 14:30:05
    N                     print the current clock time
    p<n>                  seconds added/removed per NAV button press (e.g. p10)
    v                     print the battery voltage and percentage
    k                     toggle the NAV button debug (prints every raw change + counted press)
    i                     list the icons; i<s|c|r|d|f|o|a> [on|off|auto] adds / removes one
    d                     start / stop the debug run (fake sensor, RPM up to its maximum)
    help                  print this list of commands (also printed at boot)
    rotate                turn the display 180 degrees
    record [seconds]      start a recording (like the RECORD button); record stop cancels it
    power off | power on  power button from the Serial Monitor; power off deep = real deep sleep
  Copy your final margin numbers into SECTION 4 below.
*/

// ===========================================================================
// SECTION 0: FIRMWARE VERSION (edit this for each new build)
// ===========================================================================
#define FW_VERSION  "1.0 PRE11"     // shown on the OLED and printed at boot
#define SHOW_VERSION 1               // 1 = show it at the bottom-right of the display, 0 = hide it (still printed on Serial)

// ===========================================================================
// SECTION 1: LIBRARIES
// ===========================================================================
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <FS.h>
#include <SD.h>
#include <Preferences.h>
#include <RTClib.h>
#include <U8g2lib.h>
#include <WiFi.h>
#include <WebServer.h>
#include <atomic>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_timer.h"
#include "driver/rtc_io.h"
#include "esp_system.h"

//
// ===========================================================================
// SECTION 2: PIN DEFINITIONS
// ===========================================================================
// LILYGO T-A7670E R2 pinout. Where the pins are on the board:
//   LEFT header, top to bottom:
//     32 POWER | 33 RECORD | 34 hall | 35 battery sense (on-board, leave it free)
//     25 NAV DOWN | 26 NAV UP | 27 sensor-connected detect
//   RIGHT header, top to bottom:
//     3V3, GND, 22 SCL, 21 SDA (OLED + clock)
//   Built-in TF (SD) slot: CS 13, SCK 14, MISO 2, MOSI 15 (don't use these header pins)
// GPIO 25, 26, 27 and 33 are ALSO wired to the A7670E modem (DTR, TX, RX, RI); GPIO32 is not,
// so the POWER / wake-up button is on 32. GPIO12 is the board peripheral-power
// control and must be HIGH for the built-in SD slot to operate. Don't use GPIO 4,
// 12, 2, 13, 14, 15 for anything else (modem / SD card / boot pins).
// GPIO34-39 have no internal pull-up.
#define SDA_PIN      21   // I2C data  (OLED + DS3231 clock) - the board's Wire_SDA
#define SCL_PIN      22   // I2C clock (OLED + DS3231 clock) - the board's Wire_SCL
#define SD_CS        13   // built-in SD slot: chip select
#define SD_MOSI      15   // built-in SD slot: MOSI
#define SD_SCK       14   // built-in SD slot: SCK
#define SD_MISO      2    // built-in SD slot: MISO
#define KEEP_MODEM_OFF 1  // retained for compatibility; GPIO12 must be HIGH for SD power
#define MODEM_EN_PIN 12   // board peripheral-power control (A7670E / SD power enable)
#define SD_NEEDS_PERIPHERAL_POWER 1 // GPIO12 HIGH is required for the built-in SD slot
#define HALL_PIN     34   // analog Hall sensor (ADC1, input only)
#define BAT_PIN      35   // battery voltage sense (ADC1, input only, behind the board's divider)
#define BUTTON_PIN   33   // RECORD button (other side to GND)
#define POWER_PIN    32   // POWER-OFF button (other side to GND, wakes from sleep)
#define NAV_UP_PIN   26   // NAV button: longer recording (other side to GND)
#define NAV_DOWN_PIN 25   // NAV button: shorter recording (other side to GND)
#define SENSOR_DET_PIN 27 // spare 4th pogo pin: LOW = sensor connected (wired to sensor GND), HIGH = not

// ===========================================================================
// SECTION 3: DISPLAY SETTINGS
// ===========================================================================
#define OLED_ADDR    0x3C   // try 0x3D if the screen stays blank
#define DISPLAY_ROTATION U8G2_R2   // U8G2_R0 = normal, U8G2_R2 = rotated 180 degrees
#define PANEL_W      128
#define PANEL_H      64

// ===========================================================================
// SECTION 4: USABLE WINDOW (HIDDEN MARGINS)
// Pixels covered on each side. Adjustable live over Serial; put your final
// numbers here.
// ===========================================================================
int mL = 0;     // left
int mR = 0;     // right
int mT = 0;     // top
int mB = 0;     // bottom
bool showBorder = false;

// ===========================================================================
// SECTION 5: RPM DETECTION SETTINGS
// ===========================================================================
#define MAGNETS        2             // number of magnets on the shaft (pulses per revolution)
#define MAGNET_RAISES_SIGNAL  false  // the measured Hall reading drops as a magnet passes
#define TRIG_HIGH      2600          // signal must rise above this to count a pulse (0-4095)
#define TRIG_LOW       2300          // and fall below this before the next pulse
#define SAMPLE_US      500           // Hall sampling period (microseconds)
#define MIN_PERIOD_US  3000          // ignore pulses closer than this (noise / max ~10000 rpm with 2 magnets)

// ===========================================================================
// SECTION 5A: SENSOR-CONNECTED DETECTION SETTINGS
// ===========================================================================
#define SENSOR_DETECT_ENABLED  1     // 0 = feature off, sensor is always treated as connected
#define SENSOR_PRESENT_LEVEL   LOW   // pin level that means "sensor connected" (LOW = pin tied to GND)
#define SENSOR_DEBOUNCE_MS     100   // the level must be steady this long before it counts
                                     // (pogo pins bounce when plugged in / pulled out)
#define SENSOR_MISSING_MSG     "No sensor"

// ===========================================================================
// SECTION 6: VELOCITY SETTINGS
// ===========================================================================
// ISO 3455 form: V = a + b * rpm / 60
//   a = starting-velocity offset (m/s)
//   b = calibration coefficient (m/rev); initial baseline is pi * diameter
#define PROP_DIAMETER_M  0.00268f
#define BASELINE_VEL_A  0.0000f                 // m/s; no measured onset offset yet
#define BASELINE_VEL_B  (PI * PROP_DIAMETER_M)  // m/rev; approximately 0.00842 for this rotor
#define VEL_A           BASELINE_VEL_A
#define VEL_C           BASELINE_VEL_B
#define VEL_UNIT   "m/s"
#define CAL_ENTER_HOLD_MS  1000
#define CAL_A_MIN          -10.0f
#define CAL_A_MAX          10.0f
#define CAL_B_MIN          0.0001f
#define CAL_B_MAX          1.0f
#define CAL_PRESET_COUNT   10
#define CAL_PRESET_NAME_MAX 16

// ===========================================================================
// SECTION 6A: BATTERY READER SETTINGS
// ===========================================================================
// The T-A7670E has no battery fuel gauge: the only battery reading is GPIO35, which sees the
// battery through an on-board divider (half the voltage). The percentage is estimated from
// the voltage. While USB is plugged in and charging, the voltage reads high (so the
// percentage is too high) - judge the charge level on battery power.
// To calibrate: measure the battery with a multimeter, type v in the Serial
// Monitor, and set BAT_CAL = multimeter reading / reading shown by the sketch.
#define BAT_DIVIDER     2.0f    // battery volts = pin volts x this
#define BAT_CAL         1.00f   // fine adjustment (see above)
#define BAT_READ_MS     2000    // how often the battery is measured (ms)
#define BAT_SAMPLES     16      // readings collected for each measurement
#define BAT_SAMPLE_GAP_US 200   // time between battery samples taken before the timer starts
constexpr int64_t BAT_ADC_HEADROOM_US = 200;  // minimum time before the next timer alarm
#define BAT_TRIM_SAMPLES 2      // discard this many low and high samples before averaging
#define BAT_DROP_ALPHA   0.05f  // slow down sudden voltage drops caused by load/ADC glitches
#define BAT_RISE_ALPHA   0.30f  // allow recovery toward the real battery voltage
#define BAT_LOW_PCT     15      // below this percentage the display text blinks
#define BAT_MISSING_V   2.5f    // below this many volts no battery is connected ("--")
#define ESP_TEMP_READ_MS 10000  // read the ESP32 internal chip temperature every 10 seconds

// ===========================================================================
// SECTION 7: TIMING AND BUTTON SETTINGS
// ===========================================================================
#define UPDATE_MS          30       // display + RPM refresh interval (ms). Lower = faster
#define OLED_I2C_HZ        400000   // I2C speed for the OLED. If the screen glitches or stays
                                    // blank, go back to 400000

#define OLED_REFRESH_MS    1000     // re-send the screen at least this often (heals a glitched display)
constexpr uint32_t OLED_IDLE_MS = 30000;
constexpr uint32_t OLED_WAKE_RELEASE_MS = 25;

// Recording length (edited with the NAV buttons in Calibration)
uint32_t lengthStepS = 5;           // <-- seconds added or removed per button press (change this)
#define RECORD_LENGTH_DEFAULT_S      60       // length used at power-on (seconds)
#define RECORD_LENGTH_MIN_S          5        // shortest allowed recording (seconds)
#define RECORD_LENGTH_MAX_S          3600     // longest allowed recording (seconds)
#define NAV_PRESS_MS       20       // a NAV button must read pressed this long (ms) before the press counts
#define NAV_MIN_GAP_MS     200      // minimum time (ms) between two counted presses of the same button
#define NAV_RELEASE_MS     100      // a NAV button must read released (no pressed reading at all) this long (ms) before its next press counts
constexpr uint32_t NAV_AVERAGE_HOLD_MS = 600;

#define HOLD_TO_RECORD_MS  500      // hold RECORD button this long to start
#define HOLD_TO_SLEEP_MS   1500     // hold POWER this long to enter deep sleep
#define HOLD_TO_WAKE_MS     500     // hold POWER this long to wake from sleep or soft off
#define BUTTON_LOCKOUT     300      // ms after release before a new press counts
#define BLINK_MS           700      // "Recording" blink half-period
#define SPLASH_TEXT        "WaVeMe" // shown on power on and power off
#define SPLASH_SHOW_VERSION 1       // 1 = also show the version under the name, 0 = name only
#define SPLASH_VERSION_FONT u8g2_font_5x8_tr    // also used for main-screen labels
#define SPLASH_VERSION_SPACING 2    // extra space between the characters of the splash version (px, 0 = normal)
#define SPLASH_DOT_SIZE    2        // size of the dots in the version on the splash (px): 1 = tiny, 2 = clear
#define SPLASH_FLASHES     1        // startup animation; OLED is initialized before SD setup
#define SPLASH_ON_MS       300      // visible time per flash
#define SPLASH_OFF_MS      100      // blank time between flashes

// ===========================================================================
// SECTION 7A: DATA LOGGING SETTINGS (SD card)
// ===========================================================================
#define DATA_ROOT   "/Waveme"                   // top folder (created only if missing)
#define DATA_DIR    "/Waveme/data"              // data folder (created only if missing)
#define BACKUP_DIR  "/Waveme/backup"            // backup folder (created only if missing)
#define BACKUP_BLOCKS_PER_PASS 2                // 512-byte blocks per storage task pass
// Detailed log of each recording: /Waveme/data/MM-DD-YYYY.csv, one file per day
#define LOG_INTERVAL_MS 500                     // time between logged readings during a recording (ms)
constexpr uint32_t RPM_WINDOW_US = LOG_INTERVAL_MS * 1000UL;
#define LOG_BUFFER_SAMPLES 64                   // about 32 seconds of samples at 500 ms
#define LOG_FLUSH_MS    1000                    // how often the log is pushed to the card, so little is lost if power drops (ms)
#define LOG_SERIAL      1                       // 1 = also print every logged reading on the Serial Monitor, 0 = off
#define LOG_HEADER      "Session,Date and Time,Reading No.,RPM,Velocity (" VEL_UNIT ")"   // first row of each day's file
#define SD_FREQ     400000                      // normal SPI speed in Hz after the diagnostic low-speed attempt
#define SD_DIAGNOSTIC_FREQ 100000              // first speed tested; exposes battery/power startup problems
#define SD_BOOT_ATTEMPTS 5                      // first attempt is immediate; retries happen only after a failure
#define SD_RETRY_DELAY_MS 150                   // wait between failed mount attempts (ms)
#define SD_PRINT_DIAGNOSTICS 1                  // diagnostics are available through Serial only
#define SD_DEBUG    1                           // 1 = print which SD step fails to Serial, 0 = off
#define SD_CHECK_MS 1000                        // how often to check that the card is still in
#define SD_RETRY_MS 5000                        // how often to look for a card while none is in
#define STATUS_MSG_FONT u8g2_font_4x6_tr            // fallback for long OLED status messages

// ===========================================================================
// SECTION 7B: ON-SCREEN CLOCK SETTINGS
// ===========================================================================
#define CLOCK_SHOW          1        // 1 = show the time at the top-middle, 0 = hide it
#define CLOCK_ALIGN         0        // 0 = top-left, 1 = top-middle
#define CLOCK_SHOW_SECONDS  0        // 1 = HH:MM:SS, 0 = HH:MM
#define CLOCK_READ_MS       250      // how often the clock chip is read for the display (ms)
#define DATE_SHOW           1        // 1 = show MM-DD-YY at the top center
#define BATTERY_DISPLAY_DEFAULT_VOLTAGE 0
#define CAL_DISPLAY_REFRESH_MS 250   // calibration OLED refresh limit; reduces audible display activity

// ===========================================================================
// SECTION 7D: WIFI BROWSER TERMINAL
// ===========================================================================
// The access point is off by default. Change the SSID/password here if needed.
// The password must contain at least 8 characters for WPA2.
#define WIFI_AP_SSID       "WaVeMe-ESP32"
#define WIFI_AP_PASSWORD   "waveme123"
#define WIFI_DOUBLE_TAP_MS 450        // maximum gap between POWER taps
#define POWER_TAP_LIMIT_MS 500        // a Wi-Fi tap must be shorter than this
#define POWER_DEBOUNCE_MS  25         // minimum stable time for a POWER edge
#define WIFI_LOG_MAX       4096       // browser-side event history in RAM

// ===========================================================================
// SECTION 7C: DEBUG RUN SETTINGS (started with d in the Serial Monitor)
// ===========================================================================
#define DEBUG_RAMP_MS      10000     // time to climb from 0 to the maximum RPM (ms); then it drops to 0 and repeats
#define DEBUG_MAX_RPM      (60000000.0f / ((float)MIN_PERIOD_US * MAGNETS))   // highest RPM the sketch can measure

// ===========================================================================
// SECTION 8: GLOBAL OBJECTS AND VARIABLES
// ===========================================================================
U8G2_SSD1309_128X64_NONAME0_F_HW_I2C u8g2(DISPLAY_ROTATION, U8X8_PIN_NONE, SCL_PIN, SDA_PIN);
WebServer wifiServer(80);

std::atomic<bool> sensorPresent{true};  // shared with the Hall sampling timer
struct RpmWindow {
  float rpm;
  uint32_t session;
  uint32_t slot;
};
RpmWindow readRpmWindow();
portMUX_TYPE rpmWindowMux = portMUX_INITIALIZER_UNLOCKED;
RpmWindow latestRpmWindow{};
std::atomic<uint32_t> rpmCaptureSession{0};  // zero means no recording
uint32_t recordingRpmSession = 0;           // incremented on the main loop
std::atomic<uint32_t> hallDisplayActivity{0};  // accepted Hall pulses, read by the main loop

enum BatteryBatchState : uint8_t { BAT_IDLE, BAT_REQUESTED, BAT_READY };
std::atomic<BatteryBatchState> batteryBatchState{BAT_IDLE};
uint16_t batterySamples[BAT_SAMPLES];  // timer writes the batch, main loop reads it when ready
bool debugActive = false;             // true during a debug run (Section 10F)
bool softOff = false;                 // "powered off" from the Serial Monitor: screen off, still listening (Section 12)
bool startupLoading = false;          // show the greeting while boot services are being initialized
bool wifiActive = false;
bool wifiPopupVisible = false;
char wifiPopupUrl[sizeof("http://255.255.255.255")] = "";
String wifiTerminalLog;
uint32_t debugStartMs = 0;
uint32_t savedIconUntilMs = 0;        // the "saved" icon is shown until this time (Section 10G / 15)
// True if the sensor is plugged in, or a debug run is pretending it is
inline bool sensorOk() { return sensorPresent || debugActive; }
float rpmMeasured = 0;
struct VelocityDisplayUnit {
  const char *label;
  float factor;
  int decimals;
};
constexpr VelocityDisplayUnit velocityDisplayUnits[] = {
  {VEL_UNIT, 1.0f, 3}, {"mm/s", 1000.0f, 1}, {"ft/s", 1.0f / 0.3048f, 3}, {"km/h", 3.6f, 3},
};
constexpr size_t velocityUnitCount = sizeof(velocityDisplayUnits) / sizeof(velocityDisplayUnits[0]);
size_t velocityUnitIndex = 0;
bool averageMode = false;
double averageVelocitySum = 0;
uint32_t averageVelocityCount = 0;
uint32_t averageWindowSession = 0, averageWindowSlot = 0;
uint32_t averageDebugMs = 0;

// Runtime ISO 3455 calibration: v_hat = a + b * (RPM / 60).
float velA = VEL_A;
float velB = VEL_C;
Preferences velocityPreferences;

enum CalibrationState { CAL_OFF, CAL_SELECT, CAL_EDIT, CAL_PRESET, CAL_LENGTH };
enum { CAL_TARGET_A, CAL_TARGET_B, CAL_TARGET_PRESETS, CAL_TARGET_LENGTH, CAL_TARGET_COUNT };
CalibrationState calibrationState = CAL_OFF;
uint8_t calibrationTarget = CAL_TARGET_A;
bool displayNeedsRedraw = false;
bool oledIdleAsleep = false;
bool oledWakeSplashActive = false;
bool oledRevealAfterFrame = false;
uint32_t oledWakeSplashMs = 0;
uint32_t lastOledActivityMs = 0;
uint32_t lastOledHallPulse = 0;
enum ActionButton : uint8_t { ACTION_POWER, ACTION_RECORD, ACTION_NAV_UP, ACTION_NAV_DOWN, ACTION_BUTTON_COUNT };
bool readActionButton(ActionButton button);
constexpr uint8_t actionButtonPins[ACTION_BUTTON_COUNT] = {POWER_PIN, BUTTON_PIN, NAV_UP_PIN, NAV_DOWN_PIN};
struct WakeButtonState {
  bool blocked;
  bool releaseSeen;
  uint32_t releaseMs;
};
WakeButtonState wakeButtonStates[ACTION_BUTTON_COUNT]{};
uint8_t calibrationDigit = 0;
bool calibrationDigitEditing = false;
uint8_t calibrationPresetSlot = 0;
uint32_t editedRecordLenS = 0;
struct CalibrationPreset {
  float a;
  float b;
  char name[CAL_PRESET_NAME_MAX + 1];
  bool valid;
};
bool writePreset(uint8_t slot, const CalibrationPreset &preset);
const char *presetLabel(const CalibrationPreset &preset);
CalibrationPreset calPresets[CAL_PRESET_COUNT] = {};
bool batteryDisplayVoltage = BATTERY_DISPLAY_DEFAULT_VOLTAGE;
uint32_t calibrationBothSince = 0;
bool calibrationEntryLatched = false;
bool calibrationRecordDown = false;
bool calibrationPowerDown = false;
bool calibrationRecordPrevious = HIGH;
bool calibrationRecordRaw = HIGH;
uint32_t calibrationRecordChangedMs = 0;
bool calibrationPowerPrevious = HIGH;

// Recording state
bool recording = false;
uint32_t recStartMs = 0;
double recSum = 0;
uint32_t recCount = 0;
double velSum = 0;               // for the average velocity
char recStartDate[24] = "";      // date/time the recording was started

// Short message shown top-right on the display (e.g. "Saved", "SD error")
char statusMsg[16] = "";
uint32_t statusUntilMs = 0;

// Button state
bool lastButtonState = HIGH;     // RECORD button
uint32_t pressStartMs = 0;
uint32_t lastReleaseMs = 0;
bool pressActive = false;
bool pressHandled = false;
bool powerRawState = HIGH;
bool powerStableState = HIGH;
uint32_t powerRawChangedMs = 0;
uint32_t powerPressStartMs = 0;
uint32_t powerFirstTapReleaseMs = 0;
bool powerPressActive = false;
bool powerCanSleep = false;
bool powerTapPending = false;
bool powerSecondTap = false;

uint32_t lastUpdateMs = 0;

// Kept in RTC memory across deep sleep: true if we went to sleep while the
// POWER button was still held down (see sleepNow())
RTC_DATA_ATTR bool sleptWhileHeld = false;

// Recording length in seconds. RTC memory retains it across deep sleep.
RTC_DATA_ATTR uint32_t recordLenS = RECORD_LENGTH_DEFAULT_S;

// True if the rotate command has turned the display 180 degrees from DISPLAY_ROTATION.
// Kept in RTC memory so it survives the POWER button's deep sleep.
RTC_DATA_ATTR bool displayFlipped = false;

// NAV button state
bool navUpArmed = true;                 // true = ready for the next press
bool navDownArmed = true;
uint32_t navUpLastCountMs = 0, navDownLastCountMs = 0;     // when each button last counted
uint32_t navUpPressedSince = 0, navDownPressedSince = 0;   // when the button started reading pressed (0 = it is released)
bool navDebug = false;                  // button debug (serial command k)
uint32_t navUpReleasedSince = 0;        // when the button started reading released (0 = it is pressed)
uint32_t navDownReleasedSince = 0;
bool navUpTapPending = false, navDownTapPending = false;
uint32_t navUpActionSinceMs = 0;

// DS3231 real-time clock module (this is the separate clock chip, not the
// ESP32's internal "RTC" memory used above for deep sleep)
RTC_DS3231 clockRtc;
bool rtcOk = false;

// SD card on its own SPI bus (custom pins, see Section 2)
SPIClass sdSPI(HSPI);
std::atomic<bool> sdReady{false};  // card availability shared with the UI
uint32_t lastSdCheckMs = 0;

// ===========================================================================
// SECTION 9: HALL SENSOR SAMPLING (runs from an esp_timer task, not an interrupt)
// ===========================================================================
void publishRpmWindow(float rpm, uint32_t session, uint32_t slot) {
  portENTER_CRITICAL(&rpmWindowMux);
  latestRpmWindow = {rpm, session, slot};
  portEXIT_CRITICAL(&rpmWindowMux);
}

RpmWindow readRpmWindow() {
  if (!sensorPresent.load(std::memory_order_relaxed)) return {};
  portENTER_CRITICAL(&rpmWindowMux);
  const RpmWindow window = latestRpmWindow;
  portEXIT_CRITICAL(&rpmWindowMux);
  return window;
}

void sampleHall() {
  static int64_t windowStartUs = -1;
  static int64_t lastAcceptedUs = -MIN_PERIOD_US;
  static uint32_t pulseCount = 0;
  static uint32_t activeSession = 0;
  static uint32_t windowSlot = 0;
  static bool inPulse = true;  // wait for an idle reading before accepting a pulse

  if (!sensorPresent.load(std::memory_order_relaxed)) {
    if (windowStartUs >= 0) {
      windowStartUs = -1;
      pulseCount = 0;
      lastAcceptedUs = -MIN_PERIOD_US;
      inPulse = true;
      publishRpmWindow(0.0f, 0, 0);
    }
    return;
  }

  const int raw = analogRead(HALL_PIN);
  const int64_t nowUs = esp_timer_get_time();
  const uint32_t session = rpmCaptureSession.load(std::memory_order_relaxed);
  if (windowStartUs < 0 || session != activeSession) {
    activeSession = session;
    windowStartUs = nowUs;
    windowSlot = 0;
    pulseCount = 0;
  }

  const int64_t elapsedUs = nowUs - windowStartUs;
  if (elapsedUs >= RPM_WINDOW_US) {
    constexpr float samplingSeconds = RPM_WINDOW_US / 1000000.0f;
    const float revolutionsPerSecond = pulseCount / (MAGNETS * samplingSeconds);
    publishRpmWindow(60.0f * revolutionsPerSecond, activeSession, windowSlot + 1);

    // Keep fixed boundaries even if the timer wakes a little late. If it
    // wakes after several windows, leave the unobserved slots as gaps.
    const uint32_t windowsElapsed = elapsedUs / RPM_WINDOW_US;
    windowStartUs += static_cast<int64_t>(windowsElapsed) * RPM_WINDOW_US;
    windowSlot += windowsElapsed;
    pulseCount = 0;
  }

  const int signal = MAGNET_RAISES_SIGNAL ? raw : (4095 - raw);
  if (inPulse) {
    if (signal < TRIG_LOW) inPulse = false;
  } else if (signal > TRIG_HIGH) {
    inPulse = true;
    if (nowUs - lastAcceptedUs >= MIN_PERIOD_US) {
      ++pulseCount;
      lastAcceptedUs = nowUs;
      hallDisplayActivity.fetch_add(1, std::memory_order_relaxed);
    }
  }
}

void sampleBattery() {
  if (batteryBatchState.load(std::memory_order_acquire) != BAT_REQUESTED) return;

  // Defer the optional battery conversion if the timer is already too close
  // to its next alarm. Nothing in this routine waits for Hall sampling.
  const int64_t nextAlarm = esp_timer_get_next_alarm();
  if (nextAlarm - esp_timer_get_time() < BAT_ADC_HEADROOM_US) return;

  static size_t sampleIndex = 0;
  batterySamples[sampleIndex++] = static_cast<uint16_t>(analogReadMilliVolts(BAT_PIN));
  if (sampleIndex == BAT_SAMPLES) {
    sampleIndex = 0;
    batteryBatchState.store(BAT_READY, std::memory_order_release);
  }
}

void sampleCb(void *) {
  sampleHall();
  sampleBattery();
}

// ===========================================================================
// SECTION 10: RPM CALCULATION
// ===========================================================================
// Fake RPM for the debug run: climbs from 0 to the maximum, drops to 0, repeats
float debugRpm() {
  uint32_t el = (millis() - debugStartMs) % DEBUG_RAMP_MS;
  return DEBUG_MAX_RPM * (float)el / DEBUG_RAMP_MS;
}

float currentRpm() {
  if (debugActive) return debugRpm();
  return readRpmWindow().rpm;
}

// ===========================================================================
// SECTION 10A: VELOCITY AND STATUS MESSAGE
// ===========================================================================
float velocityFromRpm(float rpm) {
  return (rpm > 0) ? (velA + velB * rpm / 60.0f) : 0.0f;   // 0 when not turning
}

void formatDisplayVelocity(char *buf, size_t size, float metersPerSecond, int maxWidth) {
  const VelocityDisplayUnit &unit = velocityDisplayUnits[velocityUnitIndex];
  const float converted = metersPerSecond * unit.factor;
  for (int decimals = unit.decimals; decimals >= 0; --decimals) {
    snprintf(buf, size, "%.*f %s", decimals, converted, unit.label);
    if (u8g2.getStrWidth(buf) <= maxWidth) break;
  }
}

void resetVelocityAverage(uint32_t ms) {
  averageVelocitySum = 0;
  averageVelocityCount = 0;
  const RpmWindow window = readRpmWindow();
  averageWindowSession = window.session;
  averageWindowSlot = window.slot;
  averageDebugMs = ms;
}

void updateVelocityAverage(const RpmWindow &window, float velocity, uint32_t ms) {
  if (!averageMode) return;
  if (debugActive) {
    if (ms - averageDebugMs < LOG_INTERVAL_MS) return;
    averageDebugMs = ms;
  } else {
    if (window.session == averageWindowSession && window.slot == averageWindowSlot) return;
    averageWindowSession = window.session;
    averageWindowSlot = window.slot;
    if (!window.slot) return;
  }
  if (velocity == 0.0f) return;
  averageVelocitySum += velocity;
  ++averageVelocityCount;
}

void setStatus(const char *msg, uint32_t durationMs) {
  strncpy(statusMsg, msg, sizeof(statusMsg) - 1);
  statusMsg[sizeof(statusMsg) - 1] = 0;
  statusUntilMs = millis() + durationMs;
}

// ===========================================================================
// SECTION 10B: REAL-TIME CLOCK (DS3231)
// ===========================================================================
void initRTC() {
  rtcOk = clockRtc.begin();
  if (rtcOk && clockRtc.lostPower()) {
    // First run, or the clock battery was removed: start from the compile time.
    // Use the T command over Serial to set the exact time afterwards.
    clockRtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }
}

// Writes the current date/time as "YYYY-MM-DD HH:MM:SS" into buf
void formatNow(char *buf, size_t n) {
  if (!rtcOk) {
    snprintf(buf, n, "RTC error");
    return;
  }
  DateTime t = clockRtc.now();
  snprintf(buf, n, "%04d-%02d-%02d %02d:%02d:%02d",
           t.year(), t.month(), t.day(), t.hour(), t.minute(), t.second());
}

// Writes the time for the display (HH:MM or HH:MM:SS) into buf. The clock chip
// is only read every CLOCK_READ_MS; in between the last text is reused.
void formatClockText(char *buf, size_t n) {
  static char cached[12] = "";
  static uint32_t lastReadMs = 0;
  uint32_t ms = millis();
  if (cached[0] == 0 || ms - lastReadMs >= CLOCK_READ_MS) {
    lastReadMs = ms;
    if (!rtcOk) {
      snprintf(cached, sizeof(cached), CLOCK_SHOW_SECONDS ? "--:--:--" : "--:--");
    } else {
      DateTime t = clockRtc.now();
#if CLOCK_SHOW_SECONDS
      snprintf(cached, sizeof(cached), "%02d:%02d:%02d", t.hour(), t.minute(), t.second());
#else
      snprintf(cached, sizeof(cached), "%02d:%02d", t.hour(), t.minute());
#endif
    }
  }
  snprintf(buf, n, "%s", cached);
}

void formatDateText(char *buf, size_t n) {
  static char cached[12] = "";
  static uint32_t lastReadMs = 0;
  uint32_t ms = millis();
  if (cached[0] == 0 || ms - lastReadMs >= CLOCK_READ_MS) {
    lastReadMs = ms;
    if (!rtcOk) snprintf(cached, sizeof(cached), "--/--/--");
    else {
      DateTime t = clockRtc.now();
      snprintf(cached, sizeof(cached), "%02d-%02d-%02d",
               t.month(), t.day(), t.year() % 100);
    }
  }
  snprintf(buf, n, "%s", cached);
}

// ===========================================================================
// SECTION 10C: SD CARD LOGGING
// ===========================================================================
// Prints an SD status line to Serial (only when SD_DEBUG is 1), and only when
// the message changes, so a missing card does not flood the Serial Monitor.
const char *lastSdMsg = nullptr;
void sdDebug(const char *msg) {
#if SD_DEBUG
  if (msg != lastSdMsg) {
    Serial.println(msg);
    lastSdMsg = msg;
  }
#endif
}

// Defined in Section 10D. The declaration lets the SD diagnostic print the
// battery voltage before and after card initialization.
float readBootBatteryVolts();
void drawStartupHello();

// True if path exists as a folder (or was just created). Never touches
// anything that already exists.
bool ensureDir(const char *path) {
  if (SD.exists(path)) {
    File f = SD.open(path);
    bool isDir = f && f.isDirectory();
    if (f) f.close();
    return isDir;
  }
  return SD.mkdir(path);
}

// Mounts the card and makes sure /Waveme, /Waveme/data and /Waveme/backup exist.
// Detailed dated files are created only when a recording starts.
bool initSD(int maxAttempts = SD_BOOT_ATTEMPTS) {
  // Start immediately. The first attempt is deliberately very slow so the
  // battery-only failure can be distinguished from an SPI-speed problem.
  bool started = false;
  for (int attempt = 0; attempt < maxAttempts && !started; attempt++) {
    if (startupLoading) drawStartupHello();
    uint32_t frequency = (attempt == 0) ? SD_DIAGNOSTIC_FREQ : SD_FREQ;
#if SD_PRINT_DIAGNOSTICS
    if (startupLoading) {
      Serial.printf("SD diagnostic: attempt %d/%d, SPI %lu Hz, battery before %.3f V\n",
                    attempt + 1, maxAttempts, (unsigned long)frequency, readBootBatteryVolts());
    } else {
      Serial.printf("SD diagnostic: attempt %d/%d, SPI %lu Hz\n",
                    attempt + 1, maxAttempts, (unsigned long)frequency);
    }
#endif
    SD.end();
    sdSPI.end();                                           // release the SPI bus first
    pinMode(SD_CS, OUTPUT);
    digitalWrite(SD_CS, HIGH);                              // keep the card deselected while SPI starts
    sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
    started = SD.begin(SD_CS, sdSPI, frequency);
#if SD_PRINT_DIAGNOSTICS
    const char *result = started ? "mount succeeded" : "mount failed";
    if (startupLoading) {
      Serial.printf("SD diagnostic: %s, battery after %.3f V\n", result, readBootBatteryVolts());
    } else {
      Serial.printf("SD diagnostic: %s\n", result);
    }
#endif
    if (!started && attempt + 1 < maxAttempts) {
      if (startupLoading) drawStartupHello();
      delay(SD_RETRY_DELAY_MS);
    }
  }
  if (!started) { sdDebug("SD: card did not start"); return false; }

#if SD_PRINT_DIAGNOSTICS
  const char *typeName = "unknown";
  switch (SD.cardType()) {
    case CARD_MMC:  typeName = "MMC";  break;
    case CARD_SD:   typeName = "SDSC"; break;
    case CARD_SDHC: typeName = "SDHC"; break;
    default: break;
  }
  Serial.printf("SD diagnostic: card type %s, capacity %llu MB\n",
                typeName, (unsigned long long)(SD.cardSize() / (1024ULL * 1024ULL)));
#endif

  if (SD.cardType() == CARD_NONE) { sdDebug("SD: card type unknown"); return false; }
  if (!ensureDir(DATA_ROOT)) { sdDebug("SD: problem with the /Waveme folder"); return false; }
  if (!ensureDir(DATA_DIR)) { sdDebug("SD: problem with the /Waveme/data folder"); return false; }
  if (!ensureDir(BACKUP_DIR)) sdDebug("SD: problem with the /Waveme/backup folder");   // not fatal
  lastSdMsg = nullptr;
  sdDebug("SD: card ready");
  return true;
}

// True if the card still answers. The module has no card-detect pin, and the
// file system remembers recently used folders, so just looking for a folder
// can say "yes" after the card is pulled out. Reading a byte of the data file
// forces a real read from the card.
bool sdPresent() {
  if (SD.cardType() == CARD_NONE) return false;
  File f = SD.open(DATA_DIR, FILE_READ);
  if (!f) return false;
  bool ok = f.isDirectory() || f.size() >= 0;
  f.close();
  return ok;
}

// Checks for removal or insertion. After boot, only the storage task calls it.
void checkSD(uint32_t ms) {
  uint32_t interval = sdReady ? SD_CHECK_MS : SD_RETRY_MS;
  if (ms - lastSdCheckMs < interval) return;
  lastSdCheckMs = ms;

  if (sdReady) {
    if (!sdPresent()) {          // card pulled out
      sdReady = false;
      SD.end();
      sdDebug("SD: card stopped answering");
    }
  } else {
    sdReady = initSD(1);         // card inserted? one quick attempt (also recreates folders/file)
  }
}

// ===========================================================================
// SECTION 10C2: SESSION LOG (a reading every LOG_INTERVAL_MS, one file per day)
// ===========================================================================
File logFile;                      // today's file, open while a recording runs
bool logFailed = false;            // storage-task state
uint32_t logSession = 0;           // session number within today's file
uint32_t logWritten = 0;           // rows successfully sent to the SD file
uint32_t logFlushedMs = 0;
char logPath[48] = "";

enum LogWorkType : uint8_t { LOG_BEGIN, LOG_SAMPLE, LOG_END, LOG_SHUTDOWN };
struct LogWork {
  LogWorkType type;
  uint32_t number;
  float rpm, velocity;
};
struct LogResult {
  uint32_t session, written;
  bool failed;
};
QueueHandle_t sdWorkQueue = nullptr;
QueueHandle_t sdResultQueue = nullptr;

// The main loop owns the capture state. recStartDate stays read-only between
// the LOG_BEGIN event and receipt of the storage task's completion result.
bool logActive = false;
bool logEndQueued = false;
bool recordingCompleted = false;
uint32_t recordedLengthMs = 0;
uint32_t logReadingNo = 0;         // actual measurements taken
uint32_t logMaxReadings = 0;       // intervals in a full-length recording
uint32_t logSlot = 0;              // most recent sampling interval covered
uint32_t logMissedSlots = 0;
uint32_t logDropped = 0;
double logRpmSum = 0;              // sums of the logged readings (for the averages)
double logVelSum = 0;

// Build the filename from the captured time, keeping I2C on the main loop.
void buildLogPath(char *out, size_t n, bool shortName) {
  int year, month, day;
  if (sscanf(recStartDate, "%4d-%2d-%2d", &year, &month, &day) != 3) {
    snprintf(out, n, "%s/%s", DATA_DIR, shortName ? "NOCLOCK.csv" : "no-clock.csv");
    return;
  }
  if (shortName) snprintf(out, n, "%s/%02d%02d%04d.csv", DATA_DIR, month, day, year);
  else           snprintf(out, n, "%s/%02d-%02d-%04d.csv", DATA_DIR, month, day, year);
}

// Session number on the last row of the file (0 if it only has the header)
uint32_t lastSessionInFile(const char *path) {
  File f = SD.open(path, FILE_READ);
  if (!f) return 0;
  size_t size = f.size();
  if (size == 0) { f.close(); return 0; }
  size_t take = size < 200 ? size : 200;
  f.seek(size - take);
  char buf[201];
  size_t n = f.read((uint8_t *)buf, take);
  f.close();
  buf[n] = 0;
  while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r')) buf[--n] = 0;   // drop trailing line end
  char *start = buf;
  for (size_t i = 0; i < n; i++) if (buf[i] == '\n') start = buf + i + 1;      // start of the last line
  return strtoul(start, nullptr, 10);                                          // the header gives 0
}

// ---- Backup of today's file into /Waveme/backup (done a little at a time) ----
File bkSrc, bkDst;
bool bkActive = false;
uint32_t bkRemaining = 0;           // bytes still to copy
uint32_t bkTotal = 0;
char bkName[64] = "";

void cancelBackup() {
  if (!bkActive) return;
  bkSrc.close();
  bkDst.close();
  bkActive = false;
}

// Starts copying srcPath to /Waveme/backup/<same name>, replacing an older copy
void startBackup(const char *srcPath) {
  cancelBackup();
  if (!sdReady) return;
  const char *name = strrchr(srcPath, '/');
  name = name ? name + 1 : srcPath;
  char dst[64];
  snprintf(dst, sizeof(dst), "%s/%s", BACKUP_DIR, name);
  snprintf(bkName, sizeof(bkName), "%s", name);
  if (!ensureDir(BACKUP_DIR)) {
    Serial.println("Backup: could not use the /Waveme/backup folder");
    return;
  }
  bkSrc = SD.open(srcPath, FILE_READ);
  if (!bkSrc) {
    Serial.printf("Backup: could not read %s\n", srcPath);
    return;
  }
  if (SD.exists(dst)) SD.remove(dst);                  // replace the older copy
  bkDst = SD.open(dst, FILE_WRITE);
  if (!bkDst) {
    bkSrc.close();
    Serial.printf("Backup: could not create %s\n", dst);
    return;
  }
  bkTotal = bkRemaining = bkSrc.size();                // only what is in the file now
  bkActive = true;
  Serial.printf("Backup: copying %s to %s (%lu bytes)\n", srcPath, dst, (unsigned long)bkTotal);
}

// Copy a few blocks per storage task pass until the backup is done.
void serviceBackup() {
  if (!bkActive) return;
  if (!sdReady) {                                      // card went away
    cancelBackup();
    Serial.println("Backup: stopped (no SD card)");
    return;
  }
  uint8_t buf[512];
  for (int i = 0; i < BACKUP_BLOCKS_PER_PASS && bkRemaining > 0; i++) {
    size_t want = bkRemaining < sizeof(buf) ? bkRemaining : sizeof(buf);
    size_t got = bkSrc.read(buf, want);
    if (got == 0 || bkDst.write(buf, got) != got) {
      cancelBackup();
      Serial.println("Backup: failed (card error)");
      return;
    }
    bkRemaining -= got;
  }
  if (bkRemaining == 0) {
    bkDst.flush();
    cancelBackup();                                    // closes both files
    Serial.printf("Backup: %s saved in %s (%lu bytes)\n", bkName, BACKUP_DIR, (unsigned long)bkTotal);
  }
}

// SD task only: open today's file and work out the session number.
void openLogOnSd() {
  logFailed = false;
  logSession = 1;
  logWritten = 0;

  if (!sdReady) sdReady = initSD(1);
  if (!sdReady) {
    logFailed = true;
    Serial.println("Log: no SD card - readings are shown here but not saved");
  } else {
    buildLogPath(logPath, sizeof(logPath), false);
    File f = SD.open(logPath, FILE_APPEND);
    if (!f) {                                          // maybe long names are not supported
      buildLogPath(logPath, sizeof(logPath), true);
      f = SD.open(logPath, FILE_APPEND);
      if (f) Serial.println("Log: long file names not accepted, using MMDDYYYY.csv");
    }
    if (!f) {
      logFailed = true;
      Serial.printf("Log: could not open %s\n", logPath);
    } else {
      bool isNew = (f.size() == 0);
      if (isNew && f.print(LOG_HEADER "\r\n") != sizeof(LOG_HEADER "\r\n") - 1) {
        logFailed = true;
        Serial.println("Log: could not write the CSV header");
      }
      f.close();
      if (!logFailed) {
        logSession = isNew ? 1 : lastSessionInFile(logPath) + 1;
        startBackup(logPath);                            // snapshot size before the new rows
        logFile = SD.open(logPath, FILE_APPEND);
        if (!logFile) {
          logFailed = true;
          Serial.printf("Log: could not open %s\n", logPath);
        } else {
          logFlushedMs = millis();
        }
      }
    }
  }
  Serial.printf("--- Session %lu started %s%s%s ---\n", (unsigned long)logSession, recStartDate,
                logFile ? " -> " : "", logFile ? logPath : "");
#if LOG_SERIAL
  Serial.println(LOG_HEADER);
#endif
}

// SD task only: writes one sample to the CSV and USB Serial.
void writeLogSample(uint32_t number, float rpm, float vel) {
  char line[96];
  snprintf(line, sizeof(line), "%lu,%s,%lu,%.1f,%.3f\r\n", (unsigned long)logSession, recStartDate,
           (unsigned long)number, rpm, vel);
#if LOG_SERIAL
  Serial.print(line);
#endif
  if (logFile && !logFailed) {
    if (logFile.print(line) != strlen(line)) {
      logFailed = true;
      Serial.println("Log: write failed - card removed?");
    } else {
      ++logWritten;
      if (millis() - logFlushedMs >= LOG_FLUSH_MS) {
        logFile.flush();
        logFlushedMs = millis();
      }
    }
  }
}

void closeLogOnSd() {
  if (logFile) {
    logFile.flush();
    logFile.close();
  }
}

// Once setup finishes, this task owns the SD and backup file handles. New
// log work takes priority over backup chunks and idle card checks.
void storageTask(void *) {
  bool sessionOpen = false;
  for (;;) {
    LogWork work;
    const TickType_t wait = bkActive ? 0 : pdMS_TO_TICKS(25);
    if (xQueueReceive(sdWorkQueue, &work, wait) != pdTRUE) {
      if (bkActive) {
        serviceBackup();
        vTaskDelay(1);
      } else if (!sessionOpen) {
        checkSD(millis());
      }
      continue;
    }

    switch (work.type) {
      case LOG_BEGIN:
        openLogOnSd();
        sessionOpen = true;
        break;
      case LOG_SAMPLE:
        writeLogSample(work.number, work.rpm, work.velocity);
        break;
      case LOG_END: {
        closeLogOnSd();
        sessionOpen = false;
        const LogResult result = {logSession, logWritten, logFailed};
        xQueueSend(sdResultQueue, &result, portMAX_DELAY);
        break;
      }
      case LOG_SHUTDOWN: {
        cancelBackup();
        SD.end();
        const LogResult result = {};
        xQueueSend(sdResultQueue, &result, portMAX_DELAY);
        vTaskDelete(nullptr);
        return;
      }
    }
  }
}

void startStorageTask() {
  sdWorkQueue = xQueueCreate(LOG_BUFFER_SAMPLES, sizeof(LogWork));
  sdResultQueue = xQueueCreate(1, sizeof(LogResult));
  if (sdWorkQueue && sdResultQueue &&
      xTaskCreate(storageTask, "sd_log", 6144, nullptr, tskIDLE_PRIORITY + 1, nullptr) == pdPASS) return;

  if (sdWorkQueue) vQueueDelete(sdWorkQueue);
  if (sdResultQueue) vQueueDelete(sdResultQueue);
  sdWorkQueue = nullptr;
  sdResultQueue = nullptr;
  sdReady = false;
  SD.end();
  setStatus("SD task failed", 4000);
  Serial.println("Log: could not start the SD task");
}

// Queue one fresh reading for the most recent due interval. Missing intervals
// appear as gaps in the CSV reading numbers.
void captureLogSample(uint32_t due, float rpm, float velocity) {
  if (due <= logSlot) return;
  if (due > logMaxReadings) {
    logMissedSlots += logMaxReadings - logSlot;
    logSlot = logMaxReadings;
    return;
  }
  logMissedSlots += due - logSlot - 1;
  logSlot = due;
  ++logReadingNo;
  logRpmSum += rpm;
  logVelSum += velocity;
  const LogWork work = {LOG_SAMPLE, due, rpm, velocity};
  if (sdWorkQueue && xQueueSend(sdWorkQueue, &work, 0) != pdTRUE) ++logDropped;
}

// ===========================================================================
// SECTION 10D: BATTERY READER (GPIO35)
// ===========================================================================
float batVolts = 0;              // battery voltage in volts (smoothed)
float latestBatteryVolts = 0;    // latest trimmed measurement for the Serial command
int batPercent = -1;             // 0-100, or -1 if no battery is connected
uint32_t lastBatMs = 0;
bool batFirst = true;
float espTempC = NAN;             // ESP32 internal chip temperature, not ambient temperature
uint32_t lastEspTempMs = 0;
bool espTempFirst = true;

// Typical resting voltage of a Li-ion / 18650 cell against its charge level
// (approximate). The voltage sags under load and reads high while charging.
const float BAT_V[]   = {4.20, 4.15, 4.11, 4.08, 4.02, 3.98, 3.95, 3.91, 3.87, 3.85, 3.84,
                         3.82, 3.80, 3.79, 3.77, 3.75, 3.73, 3.71, 3.69, 3.61, 3.27};
const int   BAT_PCT[] = { 100,   95,   90,   85,   80,   75,   70,   65,   60,   55,   50,
                           45,   40,   35,   30,   25,   20,   15,   10,    5,    0};
#define BAT_POINTS (sizeof(BAT_V) / sizeof(BAT_V[0]))

int voltsToPercent(float v) {
  if (v >= BAT_V[0]) return 100;
  if (v <= BAT_V[BAT_POINTS - 1]) return 0;
  for (size_t i = 1; i < BAT_POINTS; i++) {
    if (v >= BAT_V[i]) {
      float f = (v - BAT_V[i]) / (BAT_V[i - 1] - BAT_V[i]);   // position between two table points
      return (int)(BAT_PCT[i] + f * (BAT_PCT[i - 1] - BAT_PCT[i]) + 0.5f);
    }
  }
  return 0;
}

// One measurement: a trimmed average of several readings, converted to battery volts.
// Trimming helps when GPIO35 briefly reports an implausibly low/high value as
// the sensor is connected or disconnected.
float batteryVoltsFromSamples(uint16_t *samples) {
  for (int i = 1; i < BAT_SAMPLES; i++) {
    uint16_t value = samples[i];
    int j = i - 1;
    while (j >= 0 && samples[j] > value) {
      samples[j + 1] = samples[j];
      j--;
    }
    samples[j + 1] = value;
  }

  const int first = BAT_TRIM_SAMPLES;
  const int last = BAT_SAMPLES - BAT_TRIM_SAMPLES;
  uint32_t mvSum = 0;
  for (int i = first; i < last; i++) mvSum += samples[i];
  float pinVolts = (mvSum / (float)(last - first)) / 1000.0f;
  return pinVolts * BAT_DIVIDER * BAT_CAL;
}

// Direct ADC reads are used here only before the sampling timer starts.
float readBootBatteryVolts() {
  uint16_t samples[BAT_SAMPLES];
  for (int i = 0; i < BAT_SAMPLES; i++) {
    samples[i] = static_cast<uint16_t>(analogReadMilliVolts(BAT_PIN));
    delayMicroseconds(BAT_SAMPLE_GAP_US);
  }
  return batteryVoltsFromSamples(samples);
}

void applyBatteryReading(float v) {
  latestBatteryVolts = v;
  if (batFirst) {
    batVolts = v;
  } else {
    // Sensor connection can create a short-lived ADC or supply disturbance.
    // Let the displayed value fall gradually, but recover normally.
    float alpha = (v < batVolts) ? BAT_DROP_ALPHA : BAT_RISE_ALPHA;
    batVolts += alpha * (v - batVolts);
  }
  batFirst = false;
  batPercent = (batVolts < BAT_MISSING_V) ? -1 : voltsToPercent(batVolts);
}

// Main loop consumes completed batches and requests new ones between recordings.
void updateBattery(uint32_t ms) {
  const BatteryBatchState state = batteryBatchState.load(std::memory_order_acquire);
  if (state == BAT_READY) {
    applyBatteryReading(batteryVoltsFromSamples(batterySamples));
    batteryBatchState.store(BAT_IDLE, std::memory_order_release);
  } else if (state == BAT_IDLE && !recording && ms - lastBatMs >= BAT_READ_MS) {
    lastBatMs = ms;
    batteryBatchState.store(BAT_REQUESTED, std::memory_order_release);
  }
}

// Reads the ESP32's internal die temperature. This is useful for observing
// chip heating, but it is not an ambient, battery, or regulator temperature.
void updateEspTemperature(uint32_t ms) {
  if (!espTempFirst && ms - lastEspTempMs < ESP_TEMP_READ_MS) return;
  lastEspTempMs = ms;
  espTempC = temperatureRead();
  espTempFirst = false;
}

// ===========================================================================
// SECTION 10E: SENSOR-CONNECTED DETECTION (spare pogo pin, GPIO27)
// ===========================================================================
// The pin has the internal pull-up on, so it reads HIGH when nothing is plugged
// in. Inside the sensor the spare pogo pin is wired to GND, so plugging the
// sensor in pulls the pin LOW. Call from loop().
void updateSensorDetect(uint32_t ms) {
#if SENSOR_DETECT_ENABLED
  static bool candidate = sensorPresent;      // what the pin says right now
  static uint32_t candidateSinceMs = 0;       // since when it has said that

  bool reading = (digitalRead(SENSOR_DET_PIN) == SENSOR_PRESENT_LEVEL);
  if (reading != candidate) {
    candidate = reading;
    candidateSinceMs = ms;
  }
  if (candidate == sensorPresent || ms - candidateSinceMs < SENSOR_DEBOUNCE_MS) return;

  sensorPresent = candidate;                  // steady long enough: it really changed
  if (sensorPresent) {
    Serial.println("Sensor connected");
    setStatus("Sensor ok", 2000);
  } else {
    Serial.println("Sensor disconnected");
    if (recording && !debugActive) {          // data would be meaningless: cancel, don't save
      recording = false;
      Serial.println("Recording cancelled: sensor removed (not saved)");
      setStatus("Sensor lost", 4000);
    }
  }
#endif
}

// ===========================================================================
// SECTION 10F: DEBUG RUN (fake sensor + RPM, started with d over Serial)
// ===========================================================================
void startDebug() {
  debugActive = true;
  debugStartMs = millis();
  Serial.printf("Debug run started: RPM climbs to %.0f over %d ms, then repeats. Type d to stop\n",
                DEBUG_MAX_RPM, DEBUG_RAMP_MS);
}

void stopDebug(const char *why) {
  debugActive = false;
  Serial.printf("Debug run %s\n", why);
  if (recording && !sensorPresent) {          // the real sensor is not there: a recording can't continue
    recording = false;
    Serial.println("Recording cancelled: no real sensor (not saved)");
    setStatus("Sensor lost", 4000);
  }
}

// ===========================================================================
// SECTION 10G: STATUS ICONS (bottom-right, above the version)
// ===========================================================================
// Each icon is only drawn while its thing is available. For testing, each one
// can be forced on (add) or off (remove) from the Serial Monitor (Section 16).
#define ICON_SIZE 12                 // status and action icons are 12x12 pixels
#define ICON_GAP  2                  // space between icons
#define SAVED_ICON_MS    3000        // how long the "saved" icon stays after a recording is saved (ms)

static const uint8_t ICON_BMP_SENSOR[] U8X8_PROGMEM = {
  0xE0, 0x01, 0xE0, 0x03, 0xF0, 0x07, 0xF0, 0x03,
  0x40, 0x00, 0xE7, 0x00, 0xFF, 0x06, 0xEF, 0x0E,
  0x1F, 0x0F, 0x9E, 0x0F, 0x80, 0x0F, 0x00, 0x07,
};
static const uint8_t ICON_BMP_SDCARD[] U8X8_PROGMEM = {
  0xFC, 0x03, 0xD4, 0x02, 0xD4, 0x02, 0xFC, 0x03,
  0xFE, 0x03, 0xFE, 0x03, 0xFE, 0x03, 0xFE, 0x03,
  0xFE, 0x03, 0xFE, 0x03, 0xFE, 0x03, 0xFE, 0x03,
};
static const uint8_t ICON_BMP_CLOCK[] U8X8_PROGMEM = {
  0xFC, 0x03, 0x0C, 0x03, 0x04, 0x02, 0xF8, 0x01,
  0xF8, 0x01, 0x60, 0x00, 0xF0, 0x00, 0x98, 0x01,
  0xF8, 0x01, 0xF8, 0x01, 0xFC, 0x03, 0xFC, 0x03,
};
static const uint8_t ICON_BMP_DEBUG[] U8X8_PROGMEM = {
  0x80, 0x01, 0xC0, 0x00, 0xC0, 0x00, 0xC0, 0x08,
  0xE0, 0x0F, 0xF0, 0x07, 0x78, 0x00, 0x3C, 0x00,
  0x3E, 0x00, 0x1F, 0x00, 0x0D, 0x00, 0x07, 0x00,
};
static const uint8_t ICON_BMP_REC[] U8X8_PROGMEM = {
  0xF8, 0x01, 0x9C, 0x03, 0x06, 0x06, 0xF3, 0x0C,
  0xFB, 0x0D, 0xF9, 0x09, 0xF9, 0x09, 0xFB, 0x0D,
  0xF3, 0x0C, 0x06, 0x06, 0x9C, 0x03, 0xF8, 0x01,
};
static const uint8_t ICON_BMP_SAVED[] U8X8_PROGMEM = {
  0xFF, 0x03, 0xFF, 0x07, 0xFF, 0x0F, 0x0F, 0x0F,
  0xFF, 0x0F, 0xFF, 0x0F, 0xFF, 0x0F, 0x07, 0x0E,
  0xFB, 0x0D, 0xFB, 0x0D, 0xFB, 0x0D, 0xFB, 0x0D,
};
// Order = left to right. The first IC_STATUS_COUNT are the status icons above the
// version; recording and saved go under the battery.
enum { IC_SENSOR, IC_SD, IC_RTC, IC_DEBUG, IC_REC, IC_SAVED, IC_COUNT };
#define IC_STATUS_COUNT IC_REC
enum { ICONMODE_AUTO, ICONMODE_ON, ICONMODE_OFF };
uint8_t iconMode[IC_COUNT] = { ICONMODE_AUTO, ICONMODE_AUTO, ICONMODE_AUTO,
                               ICONMODE_AUTO, ICONMODE_AUTO, ICONMODE_AUTO };
const uint8_t *const iconBmp[IC_COUNT] = { ICON_BMP_SENSOR, ICON_BMP_SDCARD, ICON_BMP_CLOCK,
                                           ICON_BMP_DEBUG, ICON_BMP_REC, ICON_BMP_SAVED };
const char *const iconName[IC_COUNT]   = { "sensor", "SD card", "clock (RTC)", "debug", "recording", "saved" };

// Is the thing behind this icon available right now?
// recNow = the recording icon's blink is in its "on" phase
bool iconAvailable(int i, bool recNow) {
  switch (i) {
    case IC_SENSOR: return sensorOk();       // real sensor, or a debug run pretending
    case IC_SD:     return sdReady;
    case IC_RTC:    return rtcOk;
    case IC_DEBUG:  return debugActive;
    case IC_REC:    return recNow;
    case IC_SAVED:  return (int32_t)(savedIconUntilMs - millis()) > 0;
  }
  return false;
}

// Should this icon be drawn? (a forced mode wins over the real state)
bool iconShown(int i, bool recNow) {
  if (iconMode[i] == ICONMODE_ON)  return true;
  if (iconMode[i] == ICONMODE_OFF) return false;
  return iconAvailable(i, recNow);
}

void printIcons() {
  Serial.println("Icons (mode / drawn now):");
  for (int i = 0; i < IC_COUNT; i++) {
    Serial.printf("  %-12s %-4s %s\n", iconName[i],
                  iconMode[i] == ICONMODE_ON ? "ON" : iconMode[i] == ICONMODE_OFF ? "OFF" : "auto",
                  iconShown(i, recording) ? "shown" : "hidden");
  }
  Serial.println("Use: i<s|c|r|d|f|o|a> [on|off|auto]");
  Serial.println("  s sensor, c SD card, r clock, d debug, f saved (floppy), o recording, a all");
}

// ===========================================================================
// SECTION 11: DISPLAY DRAWING
// ===========================================================================
constexpr uint8_t OLED_CORNER_RADIUS = 2;
// Writes a length in seconds as e.g. "45 s", "2 min" or "1 min 30 s"
void formatLength(char *buf, size_t n, uint32_t totalS, bool compact) {
  unsigned long m = totalS / 60;
  unsigned long s = totalS % 60;
  if (m > 0 && s > 0) snprintf(buf, n, compact ? "%lum %lus" : "%lu min %lu s", m, s);
  else if (m > 0)     snprintf(buf, n, compact ? "%lum" : "%lu min", m);
  else                snprintf(buf, n, compact ? "%lus" : "%lu s", s);
}

// Draw the battery reading and the hotspot indicator in the top row.
void drawTopRow(const char *clock, const char *date, const char *battery,
                bool showBatteryText, int baseline, int winW) {
  constexpr int barWidth = 2;
  constexpr int barGap = 1;
  constexpr int barCount = 4;
  constexpr int signalWidth = barCount * barWidth + (barCount - 1) * barGap;
  const int batteryRight = mL + winW - 2;
  u8g2.setFont(u8g2_font_5x8_tr);
  const int batteryWidth = u8g2.getStrWidth(battery);
  const int batteryX = batteryRight - batteryWidth;
  const int reservedWidth = max(batteryWidth, (int)u8g2.getStrWidth(batteryDisplayVoltage ? "0.00V" : "100%"));
  int headerRight = batteryRight - reservedWidth - 3;

  if (showBatteryText) u8g2.drawStr(batteryX, baseline, battery);
  if (batPercent > 0) {
    const int fill = (batteryWidth * batPercent + 50) / 100;
    if (fill > 0) u8g2.drawHLine(batteryX, baseline + 2, fill);
  }

  const int signalX = headerRight - signalWidth;
  if (wifiActive && signalX >= mL) {
    for (int i = 0; i < barCount; i++) {
      const int height = 2 * (i + 1);
      u8g2.drawBox(signalX + i * (barWidth + barGap), baseline + 1 - height, barWidth, height);
    }
    headerRight = signalX - 2;
  }

  const int clockWidth = u8g2.getStrWidth(clock);
  int clockX = mL;
  if (CLOCK_ALIGN == 1 && !date[0]) {
    clockX = min(mL + (winW - clockWidth) / 2, headerRight - clockWidth);
  }
  const bool showClock = clock[0] && clockX >= mL && clockX + clockWidth <= headerRight;
  if (showClock) u8g2.drawStr(clockX, baseline, clock);

  if (date[0]) {
    u8g2.setFont(u8g2_font_4x6_tr);
    const int dateWidth = u8g2.getStrWidth(date);
    const int dateX = min(mL + (winW - dateWidth) / 2, headerRight - dateWidth);
    const int left = showClock ? clockX + clockWidth + 2 : mL;
    if (dateX >= left) u8g2.drawStr(dateX, baseline, date);
  }
}

void drawFooter(const char *temperature, const char *notice,
                int baseline, int winW) {
  const int right = mL + winW;
  char durationText[24];
  formatLength(durationText, sizeof(durationText), recordLenS, false);
  const char *duration = durationText;
  const uint8_t *durationFont = u8g2_font_5x8_tr;
  u8g2.setFont(durationFont);
  int durationWidth = u8g2.getStrWidth(duration);

  const char *rightText = notice;
#if SHOW_VERSION
  if (!rightText) rightText = FW_VERSION;
#endif
  const uint8_t *rightFont = notice ? u8g2_font_5x8_tr : u8g2_font_4x6_tr;
  int rightWidth = 0;
  if (rightText) {
    u8g2.setFont(rightFont);
    rightWidth = u8g2.getStrWidth(rightText);
    if (notice && durationWidth + ICON_GAP + rightWidth > winW) {
      rightFont = STATUS_MSG_FONT;
      u8g2.setFont(rightFont);
      rightWidth = u8g2.getStrWidth(rightText);
    }
  }

  u8g2.setFont(u8g2_font_4x6_tr);
  const int tempWidth = u8g2.getStrWidth(temperature);
  const int otherWidth = tempWidth + ICON_GAP + (rightWidth ? rightWidth + ICON_GAP : 0);
  if (durationWidth + otherWidth > winW) {
    durationFont = u8g2_font_4x6_tr;
    durationWidth = u8g2.getStrWidth(duration);
  }
  char compactDuration[16];
  if (durationWidth > winW) {
    formatLength(compactDuration, sizeof(compactDuration), recordLenS, true);
    duration = compactDuration;
    durationWidth = u8g2.getStrWidth(duration);
  }

  u8g2.setFont(durationFont);
  u8g2.drawStr(mL, baseline, duration);

  const int leftEnd = mL + durationWidth + ICON_GAP;
  int tempRight = right;
  if (rightText && right - rightWidth >= leftEnd) {
    u8g2.setFont(rightFont);
    u8g2.drawStr(right - rightWidth, baseline, rightText);
    tempRight = right - rightWidth - ICON_GAP;
  }
  const int tempX = max(leftEnd, min(mL + (winW - tempWidth) / 2, tempRight - tempWidth));
  if (tempX + tempWidth <= tempRight) {
    u8g2.setFont(u8g2_font_4x6_tr);
    u8g2.drawStr(tempX, baseline, temperature);
  }
}

int iconRowWidth(int count) {
  return count > 0 ? count * ICON_SIZE + (count - 1) * ICON_GAP : 0;
}

// Draws count icons (indices in idx[]) in one row, right-aligned to rightX, top at y
void drawIconRow(const int *idx, int count, int rightX, int y) {
  int x = rightX - iconRowWidth(count);
  for (int k = 0; k < count; k++) {
    if (x >= mL) u8g2.drawXBM(x, y, ICON_SIZE, ICON_SIZE, iconBmp[idx[k]]);
    x += ICON_SIZE + ICON_GAP;
  }
}

// Keep the readings clear of the icon columns, including with custom margins.
void drawReading(const char *text, int baseline, int rightX) {
  if (rightX <= mL) return;
  u8g2.setFont(u8g2_font_6x10_tr);
  u8g2.setClipWindow(mL, mT, rightX, PANEL_H - mB);
  u8g2.drawStr(mL, baseline, text);
  u8g2.setClipWindow(mL, mT, PANEL_W - mR, PANEL_H - mB);
}

void drawPopupOk(int x, int y, int width) {
  u8g2.setFont(u8g2_font_4x6_tr);
  const int okWidth = 22;
  const int okX = x + (width - okWidth) / 2;
  u8g2.drawRBox(okX, y, okWidth, 7, OLED_CORNER_RADIUS);
  u8g2.setDrawColor(0);
  u8g2.drawStr(okX + (okWidth - u8g2.getStrWidth("OK")) / 2, y + 6, "OK");
  u8g2.setDrawColor(1);
}

// Draw over the existing main screen so it remains visible around the edges.
void drawWifiPopup(int winW, int winH) {
  const bool compact = winH < 56;
  const int width = winW >= 96 ? winW - 8 : winW;
  const int height = compact ? min(winH, 34) : 54;
  const int x = mL + (winW - width) / 2;
  const int y = mT + (winH - height) / 2;
  const int textX = x + 4;
  const int textWidth = width - 8;
  const int nameY = y + (compact ? 7 : 18);
  const int passwordY = y + (compact ? 13 : 27);
  const int addressY = y + (compact ? 20 : 38);

  u8g2.setDrawColor(0);
  u8g2.drawRBox(x, y, width, height, OLED_CORNER_RADIUS);
  u8g2.setDrawColor(1);
  u8g2.drawRFrame(x, y, width, height, OLED_CORNER_RADIUS);
  u8g2.setClipWindow(x + 1, y + 1, x + width - 1, y + height - 1);

  if (!compact) {
    u8g2.setFont(u8g2_font_5x8_tr);
    const char *title = "Wi-Fi hotspot";
    u8g2.drawStr(x + (width - u8g2.getStrWidth(title)) / 2, y + 8, title);
    u8g2.drawHLine(x + 1, y + 10, width - 2);
  }

  const char *ssid = "Name: " WIFI_AP_SSID;
  const char *password = "Pass: " WIFI_AP_PASSWORD;
  const char *url = wifiPopupUrl;
  u8g2.setFont(u8g2_font_5x8_tr);
  if (compact || u8g2.getStrWidth(ssid) > textWidth ||
      u8g2.getStrWidth(password) > textWidth || u8g2.getStrWidth(url) > textWidth) {
    u8g2.setFont(u8g2_font_4x6_tr);
  }
  if (u8g2.getStrWidth(ssid) > textWidth) ssid = WIFI_AP_SSID;
  if (u8g2.getStrWidth(password) > textWidth) password = WIFI_AP_PASSWORD;
  if (u8g2.getStrWidth(url) > textWidth) url += sizeof("http://") - 1;

  u8g2.drawStr(textX, nameY, ssid);
  u8g2.drawStr(textX, passwordY, password);
  u8g2.drawRFrame(x + 2, y + (compact ? 14 : 29), width - 4, compact ? 8 : 12, OLED_CORNER_RADIUS);
  u8g2.drawStr(textX, addressY, url);

  drawPopupOk(x, y + height - 8, width);
}

void sendScreenFrame() {
  u8g2.sendBuffer();
  if (oledRevealAfterFrame) {
    for (uint8_t i = 0; i < ACTION_BUTTON_COUNT; ++i) {
      if (digitalRead(actionButtonPins[i]) == LOW) {
        wakeButtonStates[i].blocked = true;
        wakeButtonStates[i].releaseSeen = false;
      }
    }
    oledRevealAfterFrame = false;
    u8g2.setPowerSave(0);
  }
  u8g2.setMaxClipWindow();
}

void draw(float rpm, bool showRecording) {
  if (oledIdleAsleep || oledWakeSplashActive || softOff) return;

  int winW = PANEL_W - mL - mR;
  int winH = PANEL_H - mT - mB;

  // Layout, top to bottom (baselines, in pixels from the top of the window):
  //   top row        : main-screen button guide
  //   header    (tb) : clock, date, hotspot signal bars, and battery reading
  //   RPM or average velocity (l1 label, v1 value)
  //   Live velocity (l2 label, v2 value)
  //   icons          : recording / saved icons under the battery; status icons bottom-right,
  //                    just above the version
  //   bottom line    : recording length on the left, ESP32 temperature in the center, and
  //                    version (or a notification) on the right
  const uint8_t *labelFont = u8g2_font_5x8_tr;
  const bool showGuide = winH >= 62 && winW >= 64;
  const int tb = showGuide ? 14 : 7;
  const int l1 = showGuide ? 23 : 16;
  const int v1 = showGuide ? 34 : 29;
  const int v2 = showGuide ? min(54, winH - 10) : 52;
  const int l2 = showGuide ? v2 - 11 : 39;

  // Work out the notification (bottom line), then skip the (slow) I2C transfer
  // if nothing visible has changed since the last frame
  const char *notice = nullptr;
  if (logActive && recordingCompleted) notice = "Saving...";
  else if (!recording && statusMsg[0] && (int32_t)(statusUntilMs - millis()) > 0) notice = statusMsg;

  // Top-right battery text. The percentage blinks when charge is low.
  char batStr[8];
  if (batteryDisplayVoltage) {
    if (batVolts < BAT_MISSING_V) snprintf(batStr, sizeof(batStr), "--.--V");
    else                          snprintf(batStr, sizeof(batStr), "%.2fV", batVolts);
  } else {
    if (batPercent < 0) snprintf(batStr, sizeof(batStr), "--");
    else                snprintf(batStr, sizeof(batStr), "%d%%", batPercent);
  }
  const bool showBatteryText = batteryDisplayVoltage || batPercent < 0 ||
                               batPercent >= BAT_LOW_PCT || ((millis() / 700) % 2 == 0);

  // Time for the top-middle of the display
  char clockStr[12] = "";
#if CLOCK_SHOW
  formatClockText(clockStr, sizeof(clockStr));
#endif
  char dateStr[12] = "";
#if DATE_SHOW
  formatDateText(dateStr, sizeof(dateStr));
#endif

  char tempStr[16];
  if (isnan(espTempC)) snprintf(tempStr, sizeof(tempStr), "--.-C");
  else                snprintf(tempStr, sizeof(tempStr), "%.1fC", espTempC);

  // Time left in the recording as M:SS (rounded up to whole seconds), e.g. 1:05
  char cdStr[12] = "";
  if (recording && iconMode[IC_REC] != ICONMODE_OFF) {
    uint32_t totalMs = recordLenS * 1000UL;
    uint32_t elapsed = millis() - recStartMs;
    uint32_t remS = (elapsed >= totalMs) ? 0 : (totalMs - elapsed + 999) / 1000;
    snprintf(cdStr, sizeof(cdStr), "%lu:%02lu", (unsigned long)(remS / 60), (unsigned long)(remS % 60));
  }

  // Which status icons to draw (one bit per icon)
  uint8_t iconMask = 0;
  for (int i = 0; i < IC_COUNT; i++) if (iconShown(i, showRecording)) iconMask |= (1 << i);

  int statusIcons[IC_STATUS_COUNT];
  int statusCount = 0;
  for (int i = 0; i < IC_STATUS_COUNT; i++) {
    if (iconMask & (1 << i)) statusIcons[statusCount++] = i;
  }

  uint8_t topSlots = iconMask & ~((1 << IC_STATUS_COUNT) - 1);
  const bool showCountdown = cdStr[0] != 0;
  if (showCountdown) topSlots |= (1 << IC_REC);
  int topCount = 0;
  for (int i = IC_STATUS_COUNT; i < IC_COUNT; i++) {
    if (topSlots & (1 << i)) topCount++;
  }
  const int right = mL + winW;
  const int topIconX = right - iconRowWidth(topCount);
  u8g2.setFont(u8g2_font_5x8_tr);
  const int countdownX = topIconX - 2 - u8g2.getStrWidth(cdStr);

  const int upperRight = (showCountdown ? countdownX : topIconX) - 2;
  const int velocityRight = right - iconRowWidth(statusCount) - 2;
  char upperReading[24], liveReading[24];
  const char *velocityUnit = velocityDisplayUnits[velocityUnitIndex].label;
  u8g2.setFont(u8g2_font_6x10_tr);
  if (averageMode) {
    if (averageVelocityCount > 0) {
      formatDisplayVelocity(upperReading, sizeof(upperReading),
                            averageVelocitySum / averageVelocityCount, upperRight - mL);
    } else {
      snprintf(upperReading, sizeof(upperReading), "-- %s", velocityUnit);
    }
  } else if (sensorOk()) {
    snprintf(upperReading, sizeof(upperReading), "%.0f", rpm);
  } else {
    snprintf(upperReading, sizeof(upperReading), "--");
  }

  if (sensorOk()) {
    formatDisplayVelocity(liveReading, sizeof(liveReading), velocityFromRpm(rpm), velocityRight - mL);
  } else {
    snprintf(liveReading, sizeof(liveReading), "-- %s", velocityUnit);
  }

  static char lastSig[208] = "";
  char sig[sizeof(lastSig)];
  snprintf(sig, sizeof(sig), "%d|%lu|%s|%s|%s|%s|%s|%s|%s|%s|%d|%d|%d|%d|%d|%d%d%d%d%d%d",
           averageMode, (unsigned long)recordLenS, upperReading, liveReading, notice ? notice : "", batStr, clockStr, dateStr, tempStr, cdStr, iconMask,
           batPercent, showBatteryText, wifiActive, wifiPopupVisible, mL, mR, mT, mB, showBorder, displayFlipped);
  static uint32_t lastSendMs = 0;
  uint32_t nowMs = millis();
  bool refresh = (nowMs - lastSendMs) >= OLED_REFRESH_MS;
  if (strcmp(sig, lastSig) == 0 && !refresh && !displayNeedsRedraw) return;
  displayNeedsRedraw = false;
  strcpy(lastSig, sig);
  lastSendMs = nowMs;

  u8g2.clearBuffer();
  u8g2.setClipWindow(mL, mT, mL + winW, mT + winH);

  // Labels
  u8g2.setDrawColor(1);
  if (showGuide) {
    const bool compact = winW < 100;
    const char *recordGuide = compact ? "rec" : "record";
    const char *averageGuide = averageMode ? "reset" : "ave";
    u8g2.setFont(u8g2_font_4x6_tr);
    const int wifiWidth = u8g2.getStrWidth("wifi");
    const int recordWidth = u8g2.getStrWidth(recordGuide);
    const int unitWidth = u8g2.getStrWidth("unit");
    const int averageWidth = u8g2.getStrWidth(averageGuide);
    // Keep the middle labels anchored when the last label changes.
    const int reservedAverageWidth = u8g2.getStrWidth(compact ? "ave" : "ave/reset");
    const int gapSpace = winW - wifiWidth - recordWidth - unitWidth - reservedAverageWidth;
    const int minGap = winW - wifiWidth - recordWidth - unitWidth - averageWidth >= 6 ? 2 : 0;
    const int averageX = right - averageWidth;
    const int unitX = min(mL + wifiWidth + recordWidth + 2 * gapSpace / 3 + 16,
                          averageX - unitWidth - minGap);
    const int recordX = min(mL + wifiWidth + gapSpace / 3 + 9, unitX - recordWidth - minGap);
    u8g2.drawStr(mL, mT + 5, "wifi");
    u8g2.drawStr(recordX, mT + 5, recordGuide);
    u8g2.drawStr(unitX, mT + 5, "unit");
    u8g2.drawStr(averageX, mT + 5, averageGuide);
  }
  u8g2.setFont(labelFont);
  u8g2.drawStr(mL, mT + l1, averageMode ? "Avg velocity" : "RPM");
  u8g2.drawStr(mL, mT + l2, "Velocity");
  drawReading(upperReading, mT + v1, upperRight);
  drawReading(liveReading, mT + v2, velocityRight);

  const int by = mT + winH - 1;
  // Keep the raised status row above the footer text.
  drawIconRow(statusIcons, statusCount, right, by - ICON_SIZE - 9);

  // Recording / saved icons, right-aligned just under the battery. While recording, the
  // time left (cdStr) is drawn to the left of the recording icon. The recording slot is
  // kept even while the icon blinks off, so nothing shifts around.
  {
    int iy = mT + tb + 8;
    int x = topIconX;
    if (showCountdown && countdownX >= mL) {
      u8g2.setFont(u8g2_font_5x8_tr);
      u8g2.drawStr(countdownX, iy + ICON_SIZE / 2 + 2, cdStr);
    }
    for (int i = IC_STATUS_COUNT; i < IC_COUNT; i++) {
      if (!(topSlots & (1 << i))) continue;
      if (x >= mL && (iconMask & (1 << i))) {
        u8g2.drawXBM(x, iy, ICON_SIZE, ICON_SIZE, iconBmp[i]);
      }
      x += ICON_SIZE + ICON_GAP;
    }
  }

  drawTopRow(clockStr, dateStr, batStr, showBatteryText, mT + tb, winW);

  drawFooter(tempStr, notice, by, winW);
  if (showBorder) u8g2.drawRFrame(mL, mT, winW, winH, OLED_CORNER_RADIUS);
  if (wifiPopupVisible) drawWifiPopup(winW, winH);

  sendScreenFrame();
}

// ===========================================================================
// SECTION 11A: SPLASH SCREEN (flashes "WaVeMe" on power on and power off)
// ===========================================================================
// Draws str at (x, baseline y) in the current font, but every '.' is drawn as a plain
// square dot (dot x dot pixels) so it can't look like a + on the display
// spacing = extra pixels added between characters
void drawStrSquareDots(int x, int y, const char *str, int dot, int spacing) {
  for (const char *c = str; *c; c++) {
    char one[2] = { *c, 0 };
    int cw = u8g2.getStrWidth(one);
    if (*c == '.') u8g2.drawBox(x + (cw - dot) / 2, y - dot + 1, dot, dot);
    else           u8g2.drawStr(x, y, one);
    x += cw + spacing;
  }
}

// Width of str when drawn with drawStrSquareDots and the given spacing
int widthSquareDots(const char *str, int spacing) {
  int n = strlen(str);
  return u8g2.getStrWidth(str) + (n > 1 ? (n - 1) * spacing : 0);
}

void drawSplashFrame() {
  int winW = PANEL_W - mL - mR;
  int winH = PANEL_H - mT - mB;

  // Use the big font if the text fits in the usable window, otherwise a smaller one
  const uint8_t *titleFont = u8g2_font_9x15B_tr;
  u8g2.setFont(titleFont);
  if (u8g2.getStrWidth(SPLASH_TEXT) > winW) { titleFont = u8g2_font_6x10_tr; u8g2.setFont(titleFont); }

  int w = u8g2.getStrWidth(SPLASH_TEXT);
  int h = u8g2.getAscent();
  int x = mL + (winW - w) / 2;          // centred in the usable window

  // Version line (small font) under the name; the pair is centred together
  int vh = 0, vw = 0, vgap = 5;
#if SPLASH_SHOW_VERSION
  const uint8_t *verFont = SPLASH_VERSION_FONT;
  u8g2.setFont(verFont);
  if (widthSquareDots(FW_VERSION, SPLASH_VERSION_SPACING) > winW) verFont = u8g2_font_4x6_tr;
  u8g2.setFont(verFont);
  vh = u8g2.getAscent();
  vw = widthSquareDots(FW_VERSION, SPLASH_VERSION_SPACING);
  u8g2.setFont(titleFont);
#endif
  int total = h + (vh ? vgap + vh : 0);
  int y  = mT + (winH - total) / 2 + h; // baseline of the name
  int vx = mL + (winW - vw) / 2;
  int vy = y + vgap + vh;               // baseline of the version

  u8g2.clearBuffer();
  u8g2.setClipWindow(mL, mT, mL + winW, mT + winH);
  u8g2.drawStr(x, y, SPLASH_TEXT);
#if SPLASH_SHOW_VERSION
  u8g2.setFont(verFont);
  drawStrSquareDots(vx, vy, FW_VERSION, SPLASH_DOT_SIZE, SPLASH_VERSION_SPACING);
#endif
  u8g2.sendBuffer();
  u8g2.setMaxClipWindow();
}

void showSplash() {
  for (int i = 0; i < SPLASH_FLASHES; i++) {
    drawSplashFrame();
    delay(SPLASH_ON_MS);

    u8g2.clearBuffer();                 // text off
    u8g2.sendBuffer();
    delay(SPLASH_OFF_MS);
  }
}

// Large, simple loading greeting shown while startup services initialize.
// Reuse the calibration editor font and center the greeting in the usable window.
void drawStartupHello() {
  int winW = PANEL_W - mL - mR;
  int winH = PANEL_H - mT - mB;
  u8g2.clearBuffer();
  u8g2.setClipWindow(mL, mT, mL + winW, mT + winH);
  u8g2.setFont(u8g2_font_9x15B_tr);
  const char *hello = "hello";
  int x = mL + (winW - u8g2.getStrWidth(hello)) / 2;
  int y = mT + (winH - u8g2.getAscent() - u8g2.getDescent()) / 2 + u8g2.getAscent();
  u8g2.drawStr(x, y, hello);
  u8g2.sendBuffer();
  u8g2.setMaxClipWindow();
}

// ===========================================================================
// SECTION 11B: RESET REASON (shown briefly on the main screen)
// ===========================================================================
void showResetReason() {
  const char *why = nullptr;
  switch (esp_reset_reason()) {
    case ESP_RST_BROWNOUT: why = "Brownout";   break;   // supply voltage dipped
    case ESP_RST_PANIC:    why = "Crash";      break;
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      why = "Watchdog";   break;
    default: break;                                      // power-on, deep sleep, etc.: show nothing
  }
  if (!why) return;
  // Queue it for the normal main-screen notice area. This preserves useful
  // reset information without blocking OLED startup or the splash animation.
  setStatus(why, 3000);
}

// ===========================================================================
// SECTION 12: OLED IDLE AND POWER OFF
// ===========================================================================
bool readActionButton(ActionButton button) {
  if (oledIdleAsleep || oledWakeSplashActive || oledRevealAfterFrame || wakeButtonStates[button].blocked) return HIGH;
  return digitalRead(actionButtonPins[button]);
}

void wakeIdleOled() {
  if (!oledIdleAsleep) return;
  oledIdleAsleep = false;
  oledRevealAfterFrame = false;
  // Load the splash while the panel is still dark.
  drawSplashFrame();
  u8g2.setPowerSave(0);
  oledWakeSplashMs = millis();
  oledWakeSplashActive = true;
}

void serviceOledIdle(uint32_t ms) {
  if (softOff) return;

  const uint32_t hallPulses = hallDisplayActivity.load(std::memory_order_relaxed);
  bool buttonPressed = false;
  for (uint8_t i = 0; i < ACTION_BUTTON_COUNT; ++i) {
    WakeButtonState &wake = wakeButtonStates[i];
    if (digitalRead(actionButtonPins[i]) == LOW) {
      buttonPressed = true;
      if (oledIdleAsleep || oledWakeSplashActive || oledRevealAfterFrame) wake.blocked = true;
      wake.releaseSeen = false;
    } else if (wake.blocked) {
      // Hide wake and splash presses until the button is released cleanly.
      if (!wake.releaseSeen) {
        wake.releaseSeen = true;
        wake.releaseMs = ms;
      } else if (ms - wake.releaseMs >= OLED_WAKE_RELEASE_MS) {
        wake = {};
      }
    }
  }
  // Check the keys first so a hold that spans the splash end stays blocked.
  if (oledWakeSplashActive && ms - oledWakeSplashMs >= SPLASH_ON_MS) {
    oledWakeSplashActive = false;
    // Reveal the next screen only after all pixel rows have been sent.
    u8g2.setPowerSave(1);
    oledRevealAfterFrame = true;
    displayNeedsRedraw = true;
    lastUpdateMs = ms - UPDATE_MS;
  }

  if (recording || hallPulses != lastOledHallPulse || buttonPressed) {
    lastOledHallPulse = hallPulses;
    lastOledActivityMs = ms;
    wakeIdleOled();
  } else if (!oledIdleAsleep && ms - lastOledActivityMs >= OLED_IDLE_MS) {
    oledIdleAsleep = true;
    oledRevealAfterFrame = false;
    u8g2.setPowerSave(1);
  }
}

// Puts the ESP32 into deep sleep right away (display is not touched here).
// It does NOT wait for the button to be released: the ESP32 would wake
// instantly if it slept with the button still held (pressed = LOW) and a
// "wake on LOW" trigger. So if the button is still held, it sleeps with a
// "wake on HIGH" trigger instead (i.e. when you let go). That wake is
// recognised in setup() via sleptWhileHeld and the board goes straight back
// to sleep, now waiting for a normal press.
void sleepNow() {
  delay(50);                                               // debounce
  rtc_gpio_pullup_en((gpio_num_t)POWER_PIN);               // keep pull-up in sleep
  rtc_gpio_pulldown_dis((gpio_num_t)POWER_PIN);
  if (digitalRead(POWER_PIN) == LOW) {
    sleptWhileHeld = true;
    esp_sleep_enable_ext0_wakeup((gpio_num_t)POWER_PIN, 1);  // wake on release (HIGH)
  } else {
    sleptWhileHeld = false;
    esp_sleep_enable_ext0_wakeup((gpio_num_t)POWER_PIN, 0);  // wake on press (LOW)
  }
  esp_deep_sleep_start();
}

// "Soft" power off, used by the Serial Monitor command power off: flash "WaVeMe",
// turn the OLED off, but keep running so Serial (power on) or the POWER button
// can turn it back on. Deep sleep can't hear the Serial Monitor.
void enterSoftOff() {
  oledWakeSplashActive = false;
  oledRevealAfterFrame = false;
  wifiPopupVisible = false;
  if (debugActive) stopDebug("stopped");
  if (!oledIdleAsleep) showSplash();
  u8g2.setPowerSave(1);                                    // OLED off
  softOff = true;
  Serial.println("Power: OFF (screen off). Type power on, or hold the POWER button, to turn it on");
}

// Discard a partial gesture when returning from another screen or waking.
void resetPowerGesture(uint32_t ms) {
  powerRawState = powerStableState = readActionButton(ACTION_POWER);
  powerRawChangedMs = ms;
  powerPressActive = false;
  powerTapPending = false;
}

void leaveSoftOff() {
  u8g2.setPowerSave(0);                                    // OLED on
  showSplash();                                            // flash "WaVeMe" like a power on
  softOff = false;
  oledIdleAsleep = false;
  for (WakeButtonState &wake : wakeButtonStates) wake = {};
  const uint32_t ms = millis();
  lastOledActivityMs = ms;
  lastUpdateMs = ms - UPDATE_MS;
  displayNeedsRedraw = true;
  resetPowerGesture(ms);
  Serial.println("Power: ON");
}

// Normal power off: flash "WaVeMe", turn the OLED off, then sleep
void goToSleep() {
  if (logActive) {
    setStatus("Saving...", 1500);
    Serial.println("Log: wait for the SD write to finish before sleeping");
    return;
  }

  if (!oledIdleAsleep) showSplash();                        // flash "WaVeMe"
  u8g2.setPowerSave(1);                                    // OLED off
  if (sdWorkQueue) {
    const LogWork work = {LOG_SHUTDOWN, 0, 0, 0};
    LogResult result;
    xQueueSend(sdWorkQueue, &work, portMAX_DELAY);
    xQueueReceive(sdResultQueue, &result, portMAX_DELAY);
  } else {
    SD.end();
  }
  sleepNow();
}

// ===========================================================================
// SECTION 12A: NAV BUTTONS (add / remove seconds from the recording length)
// ===========================================================================
// True once per physical press. The button must read pressed steadily for
// NAV_PRESS_MS (rejects spikes / chatter), and after a press is counted it must
// read released for NAV_RELEASE_MS before the next one can count (rejects bounce
// and a held button).
bool navPressEdge(bool pin, bool &armed, uint32_t &releasedSince, uint32_t &pressedSince,
                  uint32_t &lastCountMs, uint32_t ms) {
  if (pin == HIGH) {                                   // released
    pressedSince = 0;
    if (releasedSince == 0) releasedSince = ms ? ms : 1;
    else if (!armed && ms - releasedSince >= NAV_RELEASE_MS) armed = true;
    return false;
  }
  releasedSince = 0;                                   // pressed (or bouncing): restart the release timer
  if (pressedSince == 0) pressedSince = ms ? ms : 1;
  if (armed && ms - pressedSince >= NAV_PRESS_MS && ms - lastCountMs >= NAV_MIN_GAP_MS) {
    armed = false;
    lastCountMs = ms;
    return true;
  }
  return false;
}

bool validCalibration(float a, float b) {
  return isfinite(a) && isfinite(b) && a >= CAL_A_MIN && a <= CAL_A_MAX &&
         b >= CAL_B_MIN && b <= CAL_B_MAX;
}

void loadVelocityCalibration() {
  velocityPreferences.begin("vel321", true);
  velA = velocityPreferences.getFloat("a", VEL_A);
  velB = velocityPreferences.getFloat("b", VEL_C);
  batteryDisplayVoltage = velocityPreferences.getBool("batv", BATTERY_DISPLAY_DEFAULT_VOLTAGE);
  for (int i = 0; i < CAL_PRESET_COUNT; i++) {
    CalibrationPreset preset = {};
    char key[8];
    snprintf(key, sizeof(key), "p%02dv1", i);
    if (velocityPreferences.isKey(key) && velocityPreferences.getBytesLength(key) == sizeof(preset)) {
      velocityPreferences.getBytes(key, &preset, sizeof(preset));
    } else {
      // Older firmware stored each field separately and had no name.
      snprintf(key, sizeof(key), "p%02dav", i);
      preset.valid = velocityPreferences.getBool(key, false);
      if (preset.valid) {
        snprintf(key, sizeof(key), "p%02daa", i);
        preset.a = velocityPreferences.getFloat(key, VEL_A);
        snprintf(key, sizeof(key), "p%02dbb", i);
        preset.b = velocityPreferences.getFloat(key, VEL_C);
      }
    }
    preset.name[CAL_PRESET_NAME_MAX] = '\0';
    calPresets[i] = preset.valid && validCalibration(preset.a, preset.b) ? preset : CalibrationPreset{};
  }
  velocityPreferences.end();
  if (!isfinite(velA) || velA < CAL_A_MIN || velA > CAL_A_MAX) velA = VEL_A;
  if (!isfinite(velB) || velB < CAL_B_MIN || velB > CAL_B_MAX) velB = VEL_C;
}

void saveVelocityCalibration() {
  velocityPreferences.begin("vel321", false);
  velocityPreferences.putFloat("a", velA);
  velocityPreferences.putFloat("b", velB);
  velocityPreferences.end();
  if (averageMode) resetVelocityAverage(millis());
}

void saveBatteryDisplayMode() {
  velocityPreferences.begin("vel321", false);
  velocityPreferences.putBool("batv", batteryDisplayVoltage);
  velocityPreferences.end();
}

bool writePreset(uint8_t slot, const CalibrationPreset &preset) {
  char key[8];
  snprintf(key, sizeof(key), "p%02dv1", slot);
  if (!velocityPreferences.begin("vel321", false)) return false;
  // Commit the name and both coefficients together. An empty entry also masks
  // any legacy copy so a deleted preset stays deleted after reboot.
  const size_t written = velocityPreferences.putBytes(key, &preset, sizeof(preset));
  velocityPreferences.end();
  if (written != sizeof(preset)) return false;
  calPresets[slot] = preset;
  displayNeedsRedraw = true;
  return true;
}

const char *presetLabel(const CalibrationPreset &preset) {
  return preset.name[0] ? preset.name : "Unnamed";
}

bool validPresetName(const String &name) {
  if (name.length() > CAL_PRESET_NAME_MAX) return false;
  for (unsigned i = 0; i < name.length(); i++) {
    const char character = name.charAt(i);
    if (character < ' ' || character > '~') return false;
  }
  return true;
}

void printCurrentCalibration() {
  Serial.printf("Current calibration: a=%.4f m/s, b=%.5f m/rev\n", velA, velB);
}

uint8_t calibrationDigitCount() { return calibrationTarget == CAL_TARGET_A ? 7 : 6; }

void adjustCalibrationDigit(int direction) {
  if (calibrationTarget == CAL_TARGET_A) {
    if (calibrationDigit == 0) {
      velA = -velA;
      return;
    }
    const int units[] = {100000, 10000, 1000, 100, 10, 1};
    long scaled = lroundf(fabsf(velA) * 10000.0f);
    int place = units[calibrationDigit - 1];
    int digit = (scaled / place) % 10;
    digit = (digit + direction + 10) % 10;
    scaled += (digit - ((scaled / place) % 10)) * place;
    float value = copysignf(scaled / 10000.0f, velA);
    velA = constrain(value, CAL_A_MIN, CAL_A_MAX);
  } else {
    const int units[] = {100000, 10000, 1000, 100, 10, 1};
    long scaled = lroundf(velB * 100000.0f);
    int place = units[calibrationDigit];
    int digit = (scaled / place) % 10;
    digit = (digit + direction + 10) % 10;
    scaled += (digit - ((scaled / place) % 10)) * place;
    velB = constrain(scaled / 100000.0f, CAL_B_MIN, CAL_B_MAX);
  }
}

void formatCalibrationValue(char *buf, size_t n, char which, bool blinkOff) {
  if (which == 'a') {
    int scaled = lroundf(fabsf(velA) * 10000.0f);
    snprintf(buf, n, "%c%02d.%04d", copysignf(1.0f, velA) < 0 ? '-' : '+', scaled / 10000, scaled % 10000);
    if (blinkOff) {
      const int pos[] = {0, 1, 2, 4, 5, 6, 7};
      if (calibrationDigit < 7) buf[pos[calibrationDigit]] = '_';
    }
  } else {
    int scaled = lroundf(velB * 100000.0f);
    snprintf(buf, n, "%d.%05d", scaled / 100000, scaled % 100000);
    if (blinkOff) {
      const int pos[] = {0, 2, 3, 4, 5, 6};
      if (calibrationDigit < 6) buf[pos[calibrationDigit]] = '_';
    }
  }
}

void enterCalibrationMode() {
  calibrationState = CAL_SELECT;
  displayNeedsRedraw = true;
  calibrationTarget = CAL_TARGET_A;
  calibrationDigit = 0;
  calibrationPresetSlot = 0;
  calibrationRecordRaw = calibrationRecordPrevious = readActionButton(ACTION_RECORD);
  calibrationRecordChangedMs = millis();
  calibrationPowerPrevious = readActionButton(ACTION_POWER);
  calibrationRecordDown = false;
  calibrationPowerDown = false;
  // Do not treat the two buttons still being held for entry as adjustments.
  navUpArmed = false;
  navDownArmed = false;
  navUpReleasedSince = 0;
  navDownReleasedSince = 0;
}

void exitCalibrationMode() {
  calibrationState = CAL_OFF;
  displayNeedsRedraw = true;
  calibrationBothSince = 0;
  calibrationEntryLatched = true;
  calibrationRecordDown = false;
  calibrationPowerDown = false;
  resetPowerGesture(millis());
}

void startCalibrationEdit() {
  calibrationState = CAL_EDIT;
  calibrationDigit = 0;
  calibrationDigitEditing = false;
}

void confirmCalibrationEdit() {
  saveVelocityCalibration();
  calibrationState = CAL_SELECT;
}

// Detects the requested hold-both-buttons gesture while normal operation is active.
void checkCalibrationEntry(uint32_t ms) {
  if (calibrationState != CAL_OFF) return;
  bool bothHeld = readActionButton(ACTION_NAV_UP) == LOW && readActionButton(ACTION_NAV_DOWN) == LOW;
  if (bothHeld) {
    if (calibrationBothSince == 0) {
      calibrationBothSince = ms ? ms : 1;
      navUpTapPending = navDownTapPending = false;
      navUpArmed = navDownArmed = false;
      navUpReleasedSince = navDownReleasedSince = 0;
    }
    if (!calibrationEntryLatched && ms - calibrationBothSince >= CAL_ENTER_HOLD_MS) {
      enterCalibrationMode();
      calibrationEntryLatched = true;
    }
  } else {
    calibrationBothSince = 0;
    calibrationEntryLatched = false;
  }
}

// NAV moves the digit cursor until RECORD selects it for adjustment.
// RECORD returns to cursor movement; POWER saves the whole value.
void handleCalibrationButtons(uint32_t ms) {
  bool upPressed = navPressEdge(readActionButton(ACTION_NAV_UP), navUpArmed,
                                navUpReleasedSince, navUpPressedSince,
                                navUpLastCountMs, ms);
  bool downPressed = navPressEdge(readActionButton(ACTION_NAV_DOWN), navDownArmed,
                                  navDownReleasedSince, navDownPressedSince,
                                  navDownLastCountMs, ms);

  if (calibrationState == CAL_SELECT) {
    if (upPressed != downPressed) {
      const int direction = upPressed ? 1 : -1;
      calibrationTarget = (calibrationTarget + CAL_TARGET_COUNT + direction) % CAL_TARGET_COUNT;
    }
  } else if (calibrationState == CAL_EDIT) {
    if (upPressed != downPressed) {
      const int direction = upPressed ? 1 : -1;
      if (calibrationDigitEditing) {
        adjustCalibrationDigit(direction);
      } else {
        const int count = calibrationDigitCount();
        calibrationDigit = (calibrationDigit + count + direction) % count;
      }
    }
  } else if (calibrationState == CAL_LENGTH && upPressed != downPressed) {
    if (upPressed) {
      editedRecordLenS += min(lengthStepS, RECORD_LENGTH_MAX_S - editedRecordLenS);
    } else {
      editedRecordLenS -= min(lengthStepS, editedRecordLenS - RECORD_LENGTH_MIN_S);
    }
  } else if (calibrationState == CAL_PRESET) {
    if (upPressed) calibrationPresetSlot = (calibrationPresetSlot + 1) % CAL_PRESET_COUNT;
    if (downPressed) calibrationPresetSlot = (calibrationPresetSlot + CAL_PRESET_COUNT - 1) % CAL_PRESET_COUNT;
  }

  const bool rawRecord = readActionButton(ACTION_RECORD);
  if (rawRecord != calibrationRecordRaw) {
    calibrationRecordRaw = rawRecord;
    calibrationRecordChangedMs = ms;
  }
  const bool record = ms - calibrationRecordChangedMs >= POWER_DEBOUNCE_MS ?
                      calibrationRecordRaw : calibrationRecordPrevious;
  if (calibrationRecordPrevious == HIGH && record == LOW) calibrationRecordDown = true;
  if (calibrationRecordPrevious == LOW && record == HIGH && calibrationRecordDown) {
    calibrationRecordDown = false;
    if (calibrationState == CAL_SELECT) {
      if (calibrationTarget == CAL_TARGET_PRESETS) calibrationState = CAL_PRESET;
      else if (calibrationTarget == CAL_TARGET_LENGTH) {
        editedRecordLenS = recordLenS;
        calibrationState = CAL_LENGTH;
      } else startCalibrationEdit();
    } else if (calibrationState == CAL_EDIT) {
      calibrationDigitEditing = !calibrationDigitEditing;
    } else if (calibrationState == CAL_LENGTH) {
      recordLenS = editedRecordLenS;
      calibrationState = CAL_SELECT;
    } else if (calibrationState == CAL_PRESET) {
      const CalibrationPreset &preset = calPresets[calibrationPresetSlot];
      if (preset.valid) {
        velA = preset.a;
        velB = preset.b;
        saveVelocityCalibration();
        setStatus("Preset loaded", 2500);
      }
    }
  }
  calibrationRecordPrevious = record;

  bool power = readActionButton(ACTION_POWER);
  if (calibrationPowerPrevious == HIGH && power == LOW) calibrationPowerDown = true;
  if (calibrationPowerPrevious == LOW && power == HIGH && calibrationPowerDown) {
    calibrationPowerDown = false;
    if (calibrationState == CAL_EDIT) confirmCalibrationEdit();
    else if (calibrationState == CAL_PRESET || calibrationState == CAL_LENGTH) calibrationState = CAL_SELECT;
    else exitCalibrationMode();
  }
  calibrationPowerPrevious = power;
}

void drawCalibrationEditPopup(int winW, int winH, bool blinkOff) {
  const int width = min(winW, 104);
  const int height = min(winH - 7, 49);
  const bool compact = height < 43;
  const int x = mL + (winW - width) / 2;
  const int y = mT + 7 + (winH - 7 - height) / 2;
  const bool editA = calibrationTarget == CAL_TARGET_A;
  char value[16];
  formatCalibrationValue(value, sizeof(value), editA ? 'a' : 'b', blinkOff);

  u8g2.setDrawColor(0);
  u8g2.drawRBox(x, y, width, height, OLED_CORNER_RADIUS);
  u8g2.setDrawColor(1);
  u8g2.drawRFrame(x, y, width, height, OLED_CORNER_RADIUS);

  u8g2.setFont(compact ? u8g2_font_4x6_tr : u8g2_font_5x8_tr);
  const char *title = editA ? "Edit a (m/s)" : "Edit b (m/rev)";
  if (u8g2.getStrWidth(title) > width - 4) title = editA ? "Edit a" : "Edit b";
  u8g2.drawStr(x + (width - u8g2.getStrWidth(title)) / 2, y + (compact ? 7 : 9), title);

  u8g2.drawRFrame(x + 2, y + (compact ? 9 : 12), width - 4, compact ? 11 : 17, OLED_CORNER_RADIUS);
  u8g2.setFont(compact ? u8g2_font_5x8_tr : u8g2_font_9x15B_tr);
  if (u8g2.getStrWidth(value) > width - 8) u8g2.setFont(u8g2_font_5x8_tr);
  if (u8g2.getStrWidth(value) > width - 8) u8g2.setFont(u8g2_font_4x6_tr);
  u8g2.drawStr(x + (width - u8g2.getStrWidth(value)) / 2, y + (compact ? 17 : 25), value);

  if (height >= 30) drawPopupOk(x, y + height - 8, width);
}

void drawCalibrationGuide(int x, int y, int w) {
  const bool editing = calibrationState == CAL_EDIT;
  const bool length = calibrationState == CAL_LENGTH;
  const bool presets = calibrationState == CAL_PRESET;
  const bool adjusting = length || (editing && calibrationDigitEditing);
  const char *left = editing ? "Save" : (length || presets) ? "Back" : "Exit";
  const char *center = "Confirm";
  if (editing) center = calibrationDigitEditing ? "Done" : "Edit";
  else if (length) center = "Save";
  else if (presets) center = "Load";
  const char *right = adjusting ? "+/-" : presets ? "Slot" : "Move";
  u8g2.setFont(u8g2_font_4x6_tr);
  if (w < 64) center = "OK";
  if (w < 44 && !adjusting) right = presets ? "Sel" : "Mov";
  const int centerWidth = u8g2.getStrWidth(center);
  const int centerInset = (editing || presets) ? 10 : 18;
  const int rightInset = presets ? 4 : 16;
  const int centerX = max(x + u8g2.getStrWidth(left) + 2, x + (w - centerWidth) / 2 - centerInset);
  const int rightX = max(centerX + centerWidth + 2, x + w - u8g2.getStrWidth(right) - rightInset);
  u8g2.drawStr(x, y, left);
  u8g2.drawStr(centerX, y, center);
  u8g2.drawStr(rightX, y, right);
}

void drawCalibration(float rpm) {
  if (oledIdleAsleep || oledWakeSplashActive || softOff) return;

  bool blinkOn = ((millis() / 600UL) % 2UL) == 0;
  bool blinkOff = !blinkOn;
  static char lastCalibrationSignature[128] = "";
  static uint32_t lastCalibrationSendMs = 0;
  uint32_t now = millis();
  const bool showingPresets = calibrationState == CAL_PRESET;
  const int w = PANEL_W - mL - mR;
  const int h = PANEL_H - mT - mB;
  const uint32_t length = calibrationState == CAL_LENGTH ? editedRecordLenS : recordLenS;
  const bool compact = h < 61;
  const bool showTitle = h >= 47;
  const int frameTop = mT + (showTitle ? (compact ? 14 : 17) : 6);
  const int frameBottom = mT + h - 1;
  const int rowX = mL + 3;
  const int firstRow = frameTop + (compact ? 6 : 8);
  const int rowHeight = compact ? 5 : 8;
  const int lastRow = firstRow + (showingPresets ? 3 * rowHeight : (CAL_TARGET_COUNT - 1) * rowHeight + 1);

  const int liveBaseline = frameBottom - 2;
  const int liveWidth = w - 5;
  const uint8_t *liveFont = u8g2_font_6x10_tr;
  u8g2.setFont(liveFont);
  if (liveBaseline - u8g2.getAscent() <= lastRow) {
    liveFont = u8g2_font_4x6_tr;
    u8g2.setFont(liveFont);
  }
  const bool showLive = liveBaseline - u8g2.getAscent() > lastRow;
  char rpmPrefix[20];
  char velocity[24];
  char live[48];
  const float calibrated = velocityFromRpm(rpm);
  snprintf(rpmPrefix, sizeof(rpmPrefix), "RPM %.0f V ", rpm);
  int velocityWidth = liveWidth - u8g2.getStrWidth(rpmPrefix);
  formatDisplayVelocity(velocity, sizeof(velocity), calibrated, velocityWidth);
  if (u8g2.getStrWidth(velocity) > velocityWidth) {
    snprintf(rpmPrefix, sizeof(rpmPrefix), "%.0f RPM ", rpm);
    velocityWidth = liveWidth - u8g2.getStrWidth(rpmPrefix);
    formatDisplayVelocity(velocity, sizeof(velocity), calibrated, velocityWidth);
  }
  snprintf(live, sizeof(live), "%s%s", rpmPrefix, velocity);
  char calibrationSignature[128];
  snprintf(calibrationSignature, sizeof(calibrationSignature), "%d|%d|%d|%d|%d|%d|%+.5f|%.6f|%s|%lu|%d|%d|%d|%d",
           (int)calibrationState, calibrationTarget, calibrationDigit, calibrationDigitEditing,
           calibrationPresetSlot, !showingPresets && blinkOn, velA, velB, live,
           (unsigned long)length, mL, mR, mT, mB);
  if (!displayNeedsRedraw) {
    if (strcmp(calibrationSignature, lastCalibrationSignature) == 0) return;
    if (lastCalibrationSignature[0] != 0 && now - lastCalibrationSendMs < CAL_DISPLAY_REFRESH_MS) return;
  }
  displayNeedsRedraw = false;
  strcpy(lastCalibrationSignature, calibrationSignature);
  lastCalibrationSendMs = now;

  u8g2.clearBuffer();
  u8g2.setClipWindow(mL, mT, PANEL_W - mR, PANEL_H - mB);
  u8g2.setDrawColor(1);
  drawCalibrationGuide(mL, mT + 5, w);
  if (showTitle) {
    u8g2.setFont(compact || w < 70 ? u8g2_font_4x6_tr : u8g2_font_6x10_tr);
    u8g2.drawStr(rowX, mT + (compact ? 12 : 15), showingPresets ? "PRESETS" : "CALIBRATION");
  }
  u8g2.drawRFrame(mL, frameTop, w, frameBottom - frameTop + 1, OLED_CORNER_RADIUS);
  u8g2.setClipWindow(mL + 1, frameTop + 1, PANEL_W - mR - 1, frameBottom);
  u8g2.setFont(compact || w < 92 ? u8g2_font_4x6_tr : u8g2_font_5x8_tr);
  if (showingPresets) {
    const CalibrationPreset &preset = calPresets[calibrationPresetSlot];
    char line[32];
    snprintf(line, sizeof(line), "SLOT %02d/%02d", calibrationPresetSlot + 1, CAL_PRESET_COUNT);
    u8g2.drawStr(rowX, firstRow, line);
    u8g2.drawStr(rowX, firstRow + rowHeight, preset.valid ? presetLabel(preset) : "EMPTY");
    if (preset.valid) {
      snprintf(line, sizeof(line), "a=%+.4f", preset.a);
      u8g2.drawStr(rowX, firstRow + 2 * rowHeight, line);
      snprintf(line, sizeof(line), "b=%.5f", preset.b);
      u8g2.drawStr(rowX, firstRow + 3 * rowHeight, line);
    }
  } else {
    char aValue[16], bValue[16];
    char aLine[32], bLine[32], lengthText[24], lengthLine[36];
    formatCalibrationValue(aValue, sizeof(aValue), 'a', false);
    formatCalibrationValue(bValue, sizeof(bValue), 'b', false);
    snprintf(aLine, sizeof(aLine), "a = %s m/s", aValue);
    snprintf(bLine, sizeof(bLine), "b = %s m/rev", bValue);
    formatLength(lengthText, sizeof(lengthText), length, w < 100);
    snprintf(lengthLine, sizeof(lengthLine), "%s %s", w < 100 ? "Len:" : "Rec length:", lengthText);
    const char *rows[CAL_TARGET_COUNT] = {aLine, bLine, "Presets", lengthLine};
    for (int i = 0; i < CAL_TARGET_COUNT; i++) {
      const int baseline = firstRow + i * rowHeight;
      u8g2.drawStr(rowX, baseline, rows[i]);
      if (calibrationTarget == i && ((calibrationState == CAL_SELECT && blinkOn) || calibrationState == CAL_LENGTH)) {
        const int underlineWidth = min(w - 6, (int)u8g2.getStrWidth(rows[i]));
        u8g2.drawHLine(rowX, baseline + 1, underlineWidth);
      }
    }
  }
  if (showLive) {
    u8g2.setFont(liveFont);
    u8g2.drawStr(rowX, liveBaseline, live);
  }
  u8g2.setClipWindow(mL, mT, PANEL_W - mR, PANEL_H - mB);
  if (calibrationState == CAL_EDIT) drawCalibrationEditPopup(w, h, blinkOff);
  sendScreenFrame();
}

void handleNavButtons(uint32_t ms) {
  bool upPin = readActionButton(ACTION_NAV_UP);
  bool downPin = readActionButton(ACTION_NAV_DOWN);

  if (navDebug) {                                      // print every raw change
    static bool lastUp = HIGH, lastDown = HIGH;
    if (upPin != lastUp)     { Serial.printf("NAV up   %s at %lu ms\n", upPin ? "released" : "PRESSED", (unsigned long)ms);   lastUp = upPin; }
    if (downPin != lastDown) { Serial.printf("NAV down %s at %lu ms\n", downPin ? "released" : "PRESSED", (unsigned long)ms); lastDown = downPin; }
  }

  bool upPressed = navPressEdge(upPin, navUpArmed, navUpReleasedSince, navUpPressedSince, navUpLastCountMs, ms);
  bool downPressed = navPressEdge(downPin, navDownArmed, navDownReleasedSince, navDownPressedSince, navDownLastCountMs, ms);
  if (navDebug && upPressed)   Serial.printf("  -> UP counted at %lu ms\n", (unsigned long)ms);
  if (navDebug && downPressed) Serial.printf("  -> DOWN counted at %lu ms\n", (unsigned long)ms);

  if (upPressed) {
    navUpTapPending = true;
    navUpActionSinceMs = navUpPressedSince;
  }
  if (downPressed) navDownTapPending = true;

  if (navUpTapPending) {
    const bool released = upPin == HIGH && ms - navUpReleasedSince >= NAV_PRESS_MS;
    const uint32_t heldMs = (upPin == HIGH ? navUpReleasedSince : ms) - navUpActionSinceMs;
    if (released || (upPin == LOW && heldMs >= NAV_AVERAGE_HOLD_MS)) {
      navUpTapPending = false;
      averageMode = heldMs < NAV_AVERAGE_HOLD_MS;
      if (averageMode) resetVelocityAverage(ms);
      displayNeedsRedraw = true;
    }
  }

  if (navDownTapPending && downPin == HIGH && ms - navDownReleasedSince >= NAV_PRESS_MS) {
    navDownTapPending = false;
    velocityUnitIndex = (velocityUnitIndex + 1) % velocityUnitCount;
    displayNeedsRedraw = true;
  }
}

// ===========================================================================
// SECTION 13: RECORD BUTTON (hold to start recording)
// ===========================================================================
// Starts a recording (used by the RECORD button and the Serial Monitor).
// Returns false if recording is unavailable.
bool startRecording(uint32_t requestedSeconds) {
  if (logActive) {
    setStatus("Saving...", 1500);
    Serial.println("Log: previous recording is still being saved");
    return false;
  }
  if (!sensorOk()) {
    setStatus(SENSOR_MISSING_MSG, 2000);
    Serial.println("No sensor - nothing to record");
    return false;
  }
  formatNow(recStartDate, sizeof(recStartDate));
  const LogWork work = {LOG_BEGIN, 0, 0, 0};
  if (sdWorkQueue && xQueueSend(sdWorkQueue, &work, 0) != pdTRUE) {
    setStatus("SD busy", 2000);
    return false;
  }
  recordLenS = requestedSeconds;
  recStartMs = millis();
  recSum = 0;
  recCount = 0;
  velSum = 0;
  logReadingNo = logSlot = logMissedSlots = logDropped = 0;
  logRpmSum = logVelSum = 0;
  logMaxReadings = recordLenS * 1000UL / LOG_INTERVAL_MS;
  logEndQueued = recordingCompleted = false;
  logActive = recording = true;
  if (++recordingRpmSession == 0) ++recordingRpmSession;  // zero is reserved for idle
  rpmCaptureSession.store(recordingRpmSession, std::memory_order_relaxed);
  wakeIdleOled();  // Serial and Web Serial can start a recording with the OLED asleep.
  return true;
}

void handleRecordButton(uint32_t ms) {
  bool state = readActionButton(ACTION_RECORD);

  if (lastButtonState == HIGH && state == LOW) {           // pressed
    pressActive = (ms - lastReleaseMs) > BUTTON_LOCKOUT;   // lockout check
    pressStartMs = ms;
    pressHandled = false;
  }

  if (state == LOW && pressActive && !pressHandled && !recording &&
      (ms - pressStartMs) >= HOLD_TO_RECORD_MS) {          // held long enough
    pressHandled = true;
    if (!startRecording(recordLenS)) {
      lastButtonState = state;
      return;
    }
  }

  if (lastButtonState == LOW && state == HIGH) {           // released
    lastReleaseMs = ms;
    pressActive = false;
  }
  lastButtonState = state;
}

// ===========================================================================
// SECTION 14: POWER BUTTON (double tap for Wi-Fi, hold to sleep)
// ===========================================================================
void startWifiAccessPoint();
void stopWifiAccessPoint();

void handlePowerButton(uint32_t ms) {
  const bool raw = readActionButton(ACTION_POWER);
  if (raw != powerRawState) {
    powerRawState = raw;
    powerRawChangedMs = ms;
  }

  if (raw != powerStableState && ms - powerRawChangedMs >= POWER_DEBOUNCE_MS) {
    powerStableState = raw;
    if (raw == LOW) {
      powerPressActive = true;
      powerCanSleep = !recording && !wifiPopupVisible;
      powerPressStartMs = powerRawChangedMs;
      powerSecondTap = powerTapPending &&
                       powerPressStartMs - powerFirstTapReleaseMs <= WIFI_DOUBLE_TAP_MS;
      powerTapPending = false;
    } else if (powerPressActive) {
      powerPressActive = false;
      if (wifiPopupVisible) {
        wifiPopupVisible = false;
        return; // Consume the OK press before it can become a Wi-Fi tap.
      }
      if (powerRawChangedMs - powerPressStartMs < POWER_TAP_LIMIT_MS) {
        if (powerSecondTap) {
          if (wifiActive) stopWifiAccessPoint();
          else startWifiAccessPoint();
        } else {
          powerFirstTapReleaseMs = powerRawChangedMs;
          powerTapPending = true;
        }
      }
    }
  }

  if (raw == HIGH && powerStableState == HIGH && powerTapPending &&
      ms - powerFirstTapReleaseMs > WIFI_DOUBLE_TAP_MS) {
    powerTapPending = false;
  }

  if (raw == LOW && powerStableState == LOW && powerPressActive &&
      powerCanSleep && !recording && ms - powerPressStartMs >= HOLD_TO_SLEEP_MS) {
    powerPressActive = false;
    goToSleep();
  }
}

// ===========================================================================
// SECTION 15: FINISH RECORDING (close the SD log and report the results)
// ===========================================================================
void wifiAppendLog(const String &line);

void finishRecording(uint32_t lengthMs) {
  recording = false;
  recordedLengthMs = lengthMs;
  recordingCompleted = true;
}

void publishRecordingSummary(uint32_t session, uint32_t written, bool sdFailed) {
  // Average the samples actually taken. Use the live sampler if no log slot was reached.
  float avgRpm = logReadingNo ? (float)(logRpmSum / logReadingNo) : (recCount ? (float)(recSum / recCount) : 0);
  float avgVel = logReadingNo ? (float)(logVelSum / logReadingNo) : (recCount ? (float)(velSum / recCount) : 0);

  const uint32_t lengthS = (recordedLengthMs + 500) / 1000;
  const bool saved = !sdFailed && written > 0 && written == logReadingNo;
  const char *sdStatus = saved ? "SD card:           Saved" :
                         written > 0 ? "SD card:           Partial log" : "SD card:           Not saved";
  char summary[576];
  snprintf(summary, sizeof(summary),
           "============ Recording summary ============\n"
           "Session:           %lu\n"
           "Date and time:     %s\n"
           "Recording length:  %lu s\n"
           "Readings:          %lu\n"
           "Rows on SD:        %lu\n"
           "Missed intervals:  %lu\n"
           "SD buffer drops:   %lu\n"
           "Average RPM:       %.1f\n"
           "Average velocity:  %.3f %s\n"
           "%s\n"
           "===========================================",
           (unsigned long)session, recStartDate, (unsigned long)lengthS,
           (unsigned long)logReadingNo, (unsigned long)written, (unsigned long)logMissedSlots,
           (unsigned long)logDropped, avgRpm, avgVel, VEL_UNIT, sdStatus);
  Serial.println(summary);
  wifiAppendLog(summary);

  // The detailed dated file was already written during the recording. There
  // is intentionally no separate summary records.csv file.
  if (saved) {
    savedIconUntilMs = millis() + SAVED_ICON_MS;      // shows the floppy icon
  } else {
    setStatus(written > 0 ? "Partial log" : "Not saved", 4000);
  }
}

// Close only after queued samples have drained, then report the SD outcome.
void serviceRecordingLog() {
  if (!logActive || recording) return;
  rpmCaptureSession.store(0, std::memory_order_relaxed);

  LogResult result = {1, 0, true};
  if (sdWorkQueue) {
    if (!logEndQueued) {
      const LogWork work = {LOG_END, 0, 0, 0};
      if (xQueueSend(sdWorkQueue, &work, 0) != pdTRUE) return;
      logEndQueued = true;
    }
    if (xQueueReceive(sdResultQueue, &result, 0) != pdTRUE) return;
  }

  logActive = false;
  if (recordingCompleted) {
    publishRecordingSummary(result.session, result.written, result.failed);
  } else {
    Serial.printf("--- Session %lu cancelled: %lu rows on SD ---\n",
                  (unsigned long)result.session, (unsigned long)result.written);
  }
}

// ===========================================================================
// SECTION 16: SERIAL COMMANDS (adjust usable window)
// ===========================================================================
// Applies displayFlipped to the OLED: 180 degrees from DISPLAY_ROTATION when set.
// (The margins are swapped by the caller, so the hidden edges stay on the same physical sides.)
void applyDisplayRotation() {
  bool useR2 = (DISPLAY_ROTATION == U8G2_R2) != displayFlipped;
  u8g2.setDisplayRotation(useR2 ? U8G2_R2 : U8G2_R0);
}

void swapMargins() {
  int t;
  t = mL; mL = mR; mR = t;
  t = mT; mT = mB; mB = t;
}

// ===========================================================================
// SECTION 15A: WIFI BROWSER TERMINAL
// ===========================================================================
void handleSerialLine(String line, bool fromWeb);

void wifiAppendLog(const String &line) {
  wifiTerminalLog += line;
  wifiTerminalLog += '\n';
  if (wifiTerminalLog.length() > WIFI_LOG_MAX)
    wifiTerminalLog.remove(0, wifiTerminalLog.length() - WIFI_LOG_MAX);
}

String wifiStatusText() {
  String ip = WiFi.softAPIP().toString();
  char line[256];
  snprintf(line, sizeof(line),
           "WiFi: %s | IP: %s | RPM: %.0f | Velocity: %.3f %s | Battery: %.2f V (%d%%) | SD: %s | Recording: %s",
           wifiActive ? "ON" : "OFF", ip.c_str(), rpmMeasured, velocityFromRpm(rpmMeasured), VEL_UNIT,
           batVolts, batPercent, sdReady ? "READY" : "NOT READY", recording ? "YES" : "NO");
  return String(line);
}

String wifiConnectedDevicesText() {
  if (!wifiActive) return "Connected devices: hotspot off";
  wifi_sta_list_t stations = {};
  if (esp_wifi_ap_get_sta_list(&stations) != ESP_OK) {
    return "Connected devices: unavailable";
  }

  char line[56];
  snprintf(line, sizeof(line), "Connected devices (%d)", (int)stations.num);
  String devices(line);
  for (int i = 0; i < stations.num; i++) {
    const wifi_sta_info_t &station = stations.sta[i];
    snprintf(line, sizeof(line), "\n%02X:%02X:%02X:%02X:%02X:%02X  %d dBm",
             (unsigned)station.mac[0], (unsigned)station.mac[1],
             (unsigned)station.mac[2], (unsigned)station.mac[3],
             (unsigned)station.mac[4], (unsigned)station.mac[5], (int)station.rssi);
    devices += line;
  }
  return devices;
}

const char WIFI_TERMINAL_PAGE[] PROGMEM = R"rawliteral(
<!doctype html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>WaVeMe Web Serial</title>
<style>
body{background:#111;color:#eee;font-family:monospace;margin:16px;max-width:900px}
h2{margin:0 0 8px;color:#7ee787}#status{color:#9da7b3;margin:8px 0;white-space:pre-wrap}
#log{background:#000;border:1px solid #555;border-radius:6px;padding:10px;height:55vh;overflow:auto;white-space:pre-wrap}
form{display:flex;gap:8px;margin-top:10px}input{flex:1;min-width:0;background:#222;color:#fff;border:1px solid #777;padding:10px;font:inherit;border-radius:4px}
button{background:#238636;color:#fff;border:0;border-radius:4px;padding:10px 16px;font:inherit}
small{color:#9da7b3}
</style></head><body>
<h2>WaVeMe Web Serial</h2><small>Enter the same commands used by the USB Serial Monitor.</small>
<div id="status">Connecting...</div><pre id="log"></pre>
<form id="form">
  <input id="cmd" aria-label="Command" autocomplete="off" placeholder="Enter a command">
  <button type="submit">Send</button>
  <button type="button" id="help">Help</button>
</form>
<script>
const log = document.getElementById('log');
const statusLabel = document.getElementById('status');
const cmd = document.getElementById('cmd');
let updating = false;
let sending = false;

async function update() {
  if (updating) return;
  updating = true;
  try {
    const logResponse = await fetch('/api/log', {cache: 'no-store'});
    const nextLog = await logResponse.text();
    if (nextLog !== log.textContent) {
      // Keep the reader's position when they scroll up to read the help.
      const atBottom = log.scrollHeight - log.scrollTop - log.clientHeight < 4;
      const previousScroll = log.scrollTop;
      log.textContent = nextLog;
      log.scrollTop = atBottom ? log.scrollHeight : previousScroll;
    }
    const statusResponse = await fetch('/api/status', {cache: 'no-store'});
    statusLabel.textContent = await statusResponse.text();
  } catch {
    statusLabel.textContent = 'Connection lost';
  } finally {
    updating = false;
  }
}

async function sendCommand(command) {
  if (!command || sending) return false;
  sending = true;
  try {
    const response = await fetch('/api/command?cmd=' + encodeURIComponent(command), {cache: 'no-store'});
    if (!response.ok) {
      statusLabel.textContent = await response.text();
      return false;
    }
    await update();
    return true;
  } catch {
    statusLabel.textContent = 'Connection lost';
    return false;
  } finally {
    sending = false;
  }
}

document.getElementById('form').onsubmit = async event => {
  event.preventDefault();
  const entered = cmd.value;
  if (await sendCommand(entered.trim()) && cmd.value === entered) cmd.value = '';
};
document.getElementById('help').onclick = () => sendCommand('help');
update();
setInterval(update, 1000);
cmd.focus();
</script></body></html>
)rawliteral";

void wifiHandleRoot() {
  wifiServer.send(200, "text/html", WIFI_TERMINAL_PAGE);
}

void wifiHandleLog() {
  wifiServer.send(200, "text/plain", wifiTerminalLog);
}

void wifiHandleStatus() {
  String status = wifiStatusText();
  status += '\n';
  status += wifiConnectedDevicesText();
  wifiServer.send(200, "text/plain", status);
}

void wifiHandleCommand() {
  if (!wifiServer.hasArg("cmd")) {
    wifiServer.send(400, "text/plain", "Missing cmd argument");
    return;
  }
  String line = wifiServer.arg("cmd");
  line.trim();
  if (line.length() == 0) {
    wifiServer.send(400, "text/plain", "Empty command");
    return;
  }
  wifiAppendLog(String("> ") + line);
  handleSerialLine(line, true);
  wifiAppendLog(wifiStatusText());
  String response = String("Command processed\n") + wifiStatusText();
  wifiServer.send(200, "text/plain", response);
}

void configureWifiServer() {
  static bool configured = false;
  if (configured) return;
  wifiServer.on("/", HTTP_GET, wifiHandleRoot);
  wifiServer.on("/api/log", HTTP_GET, wifiHandleLog);
  wifiServer.on("/api/status", HTTP_GET, wifiHandleStatus);
  wifiServer.on("/api/command", HTTP_GET, wifiHandleCommand);
  configured = true;
}

void startWifiAccessPoint() {
  if (wifiActive) return;
  configureWifiServer();
  WiFi.mode(WIFI_AP);
  bool started = WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD);
  if (!started) {
    wifiAppendLog("WiFi hotspot failed to start");
    Serial.println("WiFi hotspot failed to start");
    setStatus("WiFi error", 3000);
    return;
  }
  wifiActive = true;
  wifiServer.begin();
  const String ip = WiFi.softAPIP().toString();
  snprintf(wifiPopupUrl, sizeof(wifiPopupUrl), "http://%s", ip.c_str());
  wifiPopupVisible = true;
  String message = String("WiFi hotspot ON: ") + WIFI_AP_SSID + "  IP: " + ip;
  wifiAppendLog(message);
  Serial.println(message);
  setStatus("WiFi on", 3000);
}

void stopWifiAccessPoint() {
  if (!wifiActive) return;
  wifiServer.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  wifiActive = false;
  wifiPopupVisible = false;
  wifiAppendLog("WiFi hotspot OFF");
  Serial.println("WiFi hotspot OFF");
  setStatus("WiFi off", 3000);
}

void serviceWifi(uint32_t ms) {
  (void)ms;
  if (wifiActive) wifiServer.handleClient();
}

// Prints every Serial Monitor command. KEEP THIS LIST UP TO DATE when a command is added.
const char COMMAND_HELP[] =
  "\n=== WaVeMe " FW_VERSION " - commands (type one, press Enter) ===\n"
  "help | ? | h               show this list\n"
  "-- buttons --\n"
  "record [seconds]           start a recording (RECORD button); no number = current length\n"
  "record stop                cancel the recording in progress (not saved)\n"
  "power off                  POWER button: screen off, Serial stays on\n"
  "power off deep             real deep sleep (only the POWER button wakes it)\n"
  "power on                   turn on again after power off\n"
  "-- recording --\n"
  "p<n>                       set the NAV step for editing recording length, e.g. p10\n"
  "d                          start / stop the debug run (fake sensor, RPM cycling up to max)\n"
  "k                          toggle the NAV button debug\n"
  "-- display --\n"
  "NAV UP                     tap to start/reset average velocity, hold to return to RPM\n"
  "NAV DOWN                   cycle velocity units: m/s, mm/s, ft/s, km/h\n"
  "Hold both NAV buttons      open Calibration to set coefficients or recording length\n"
  "rotate                     turn the display 180 degrees\n"
  "i                          list the icons; i<s|c|r|d|f|o|a> [on|off|auto]\n"
  "                           (s sensor, c SD card, r clock, d debug, f saved, o recording, a all)\n"
  "l<n> r<n> t<n> b<n>        hidden pixels left / right / top / bottom, e.g. r20\n"
  "w                          toggle a border around the usable window\n"
  "z                          reset margins to 0\n"
  "-- info --\n"
  "T<date time>               set the clock, e.g. T2026-11-15 14:30:05\n"
  "N                          print the current clock time\n"
  "s                          print whether the sensor is connected\n"
  "v                          print the latest battery voltage and percentage\n"
  "battery voltage|percent    choose voltage or percentage in the top-right\n"
  "cal current                print the active a and b values\n"
  "cal list                   list the 10 calibration presets\n"
  "cal save <1-10> <a> <b> [name]  save a preset; name up to 16 ASCII characters\n"
  "cal name <1-10> <name>      rename a saved preset\n"
  "cal load <1-10>            load a preset into the active calibration\n"
  "cal remove <1-10>          remove a preset\n"
  "cal clear                  remove all presets\n"
  "cal set <a> <b>            set the active calibration directly\n"
  "WIFI                       double-tap POWER on the main screen to toggle hotspot\n"
  "                           press POWER once to close the Wi-Fi details\n"
  "                           hold POWER on the idle main screen to enter deep sleep\n"
  "=====================================================================\n";

void printCommands() {
  Serial.print(COMMAND_HELP);
}

void handleSerialLine(String line, bool fromWeb) {
  line.trim();
  if (line.length() == 0) return;

  String low = line;
  low.toLowerCase();

  auto reply = [fromWeb](const char *message) {
    Serial.println(message);
    if (fromWeb) wifiAppendLog(message);
  };

  // help: list every command
  if (low == "help" || low == "?" || low == "h") {
    if (fromWeb) wifiAppendLog(COMMAND_HELP);
    else printCommands();
    return;
  }

  // rotate: turn the display 180 degrees
  if (low == "rotate") {
    displayFlipped = !displayFlipped;
    swapMargins();                                       // hidden edges stay on the same physical sides
    applyDisplayRotation();
    Serial.printf("Display rotated 180 degrees (%s). Margins now L%d R%d T%d B%d\n",
                  displayFlipped ? "flipped" : "original", mL, mR, mT, mB);
    return;
  }

  // power on / power off / power off deep: the POWER button
  if (low.startsWith("power")) {
    String a = low.substring(5);
    a.trim();
    if (a == "off" || a == "off deep" || a == "deep") {
      if (recording) {
        Serial.println("Recording in progress - wait for it to finish (or type: record stop)");
        return;
      }
      if (softOff) {
        Serial.println("Already off");
        return;
      }
      if (a == "off") {
        enterSoftOff();
      } else {
        Serial.println("Power: OFF (deep sleep) - only the POWER button turns it on");
        goToSleep();
      }
    } else if (a == "on") {
      if (softOff) leaveSoftOff();
      else Serial.println("Already on");
    } else {
      Serial.println("Use: power on | power off | power off deep");
    }
    return;
  }

  // record [seconds] / record stop: the RECORD button
  if (low.startsWith("record")) {
    String a = low.substring(6);
    a.trim();
    if (a == "stop") {
      if (!recording) {
        Serial.println("Not recording");
      } else {
        recording = false;                      // queued rows are closed by the storage task
        Serial.println("Recording stopped");
      }
      return;
    }
    if (softOff) {
      Serial.println("The device is off - type power on first");
      return;
    }
    if (recording) {
      Serial.println("Already recording (type record stop to cancel)");
      return;
    }
    if (calibrationState != CAL_OFF) {
      reply("Exit calibration before starting a recording");
      return;
    }
    uint32_t requestedSeconds = recordLenS;
    if (a.length() > 0) {
      for (unsigned i = 0; i < a.length(); i++) {
        if (!isDigit(a.charAt(i))) {
          Serial.println("Use: record [seconds]   or   record stop");
          return;
        }
      }
      long secs = a.toInt();
      if (secs < (long)RECORD_LENGTH_MIN_S || secs > (long)RECORD_LENGTH_MAX_S) {
        secs = (secs < (long)RECORD_LENGTH_MIN_S) ? (long)RECORD_LENGTH_MIN_S : (long)RECORD_LENGTH_MAX_S;
        Serial.printf("Length limited to %ld s (allowed %d-%d s)\n", secs, (int)RECORD_LENGTH_MIN_S, (int)RECORD_LENGTH_MAX_S);
      }
      requestedSeconds = secs;
    }
    if (startRecording(requestedSeconds))
      Serial.printf("Recording %lu s started from the Serial Monitor\n", (unsigned long)recordLenS);
    return;
  }

  if (low.startsWith("battery")) {
    String arg = low.substring(7); arg.trim();
    if (arg == "voltage") batteryDisplayVoltage = true;
    else if (arg == "percent" || arg == "percentage") batteryDisplayVoltage = false;
    else { Serial.printf("Battery display: %s\n", batteryDisplayVoltage ? "voltage" : "percentage"); return; }
    saveBatteryDisplayMode();
    Serial.printf("Battery display set to %s\n", batteryDisplayVoltage ? "voltage" : "percentage");
    return;
  }

  if (low.startsWith("cal")) {
    String arg = line.substring(3); arg.trim();
    String cmd = arg; int sp = cmd.indexOf(' ');
    String op = sp < 0 ? cmd : cmd.substring(0, sp); op.toLowerCase();
    String rest = sp < 0 ? "" : cmd.substring(sp + 1); rest.trim();
    if (op == "current" || op == "") { printCurrentCalibration(); return; }
    if (op == "list") {
      reply("Calibration presets");
      for (int i = 0; i < CAL_PRESET_COUNT; i++) {
        const CalibrationPreset &preset = calPresets[i];
        char message[64];
        if (preset.valid)
          snprintf(message, sizeof(message), "  %d: %s  a=%.4f b=%.5f", i + 1, presetLabel(preset), preset.a, preset.b);
        else
          snprintf(message, sizeof(message), "  %d: empty", i + 1);
        reply(message);
      }
      return;
    }
    if (op == "clear") {
      bool cleared = true;
      for (int i = 0; i < CAL_PRESET_COUNT; i++) {
        if (calPresets[i].valid && !writePreset(i, {})) cleared = false;
      }
      reply(cleared ? "All calibration presets removed" : "Could not remove every calibration preset");
      return;
    }
    if (op == "set") {
      float a, b;
      if (sscanf(rest.c_str(), "%f %f", &a, &b) != 2 || !validCalibration(a, b)) {
        Serial.println("Use: cal set <a> <b> (a -10..10, b 0.0001..1.0)"); return;
      }
      velA = a; velB = b; saveVelocityCalibration(); printCurrentCalibration(); return;
    }
    if (op == "save" || op == "name" || op == "load" || op == "remove") {
      int slot = 0, slotEnd = 0;
      char message[64];
      if (sscanf(rest.c_str(), "%d%n", &slot, &slotEnd) != 1 || slot < 1 || slot > CAL_PRESET_COUNT ||
          (rest.charAt(slotEnd) && !isspace((unsigned char)rest.charAt(slotEnd)))) {
        reply("Use a preset slot from 1 to 10");
        return;
      }
      CalibrationPreset preset = calPresets[slot - 1];
      String values = rest.substring(slotEnd);
      values.trim();
      if (op != "save" && !preset.valid) {
        snprintf(message, sizeof(message), "Preset %d is empty", slot);
        reply(message);
        return;
      }
      if (op == "load") {
        velA = preset.a;
        velB = preset.b;
        saveVelocityCalibration();
        snprintf(message, sizeof(message), "Preset %d loaded: %s", slot, presetLabel(preset));
        reply(message);
        return;
      }
      if (op == "remove") {
        if (writePreset(slot - 1, {})) {
          snprintf(message, sizeof(message), "Preset %d removed", slot);
          reply(message);
        } else reply("Could not remove preset");
        return;
      }
      if (op == "save") {
        int aEnd = 0, bEnd = 0;
        if (sscanf(values.c_str(), "%f%n %f%n", &preset.a, &aEnd, &preset.b, &bEnd) != 2 ||
            !isspace((unsigned char)values.charAt(aEnd)) ||
            (values.charAt(bEnd) && !isspace((unsigned char)values.charAt(bEnd))) ||
            !validCalibration(preset.a, preset.b)) {
          reply("Use: cal save <1-10> <a> <b> [name]");
          return;
        }
        values = values.substring(bEnd);
        values.trim();
        preset.valid = true;
      } else if (values.length() == 0) {
        reply("Use: cal name <1-10> <name>");
        return;
      }
      if (!validPresetName(values)) {
        reply("Preset names can use up to 16 printable ASCII characters");
        return;
      }
      if (values.length() > 0) values.toCharArray(preset.name, sizeof(preset.name));
      if (!writePreset(slot - 1, preset)) {
        reply("Could not save preset");
        return;
      }
      snprintf(message, sizeof(message), "Preset %d saved: %s  a=%.4f b=%.5f",
               slot, presetLabel(preset), preset.a, preset.b);
      reply(message);
      return;
    }
    reply("Use cal current|list|save|name|load|remove|clear|set"); return;
  }

  char cmd = line.charAt(0);
  int val = line.substring(1).toInt();
  if (val < 0) val = 0;

  // Clock commands: T<date time> sets the clock, N prints it
  if (cmd == 'T' || cmd == 'N') {
    if (!rtcOk) {
      Serial.println("Clock not found - check SDA/SCL wiring");
      return;
    }
    if (cmd == 'T') {
      int y, mo, d, h, mi, s;
      if (sscanf(line.c_str() + 1, "%d-%d-%d %d:%d:%d", &y, &mo, &d, &h, &mi, &s) != 6 ||
          y < 2000 || y > 2099 || mo < 1 || mo > 12 || d < 1 || d > 31 ||
          h < 0 || h > 23 || mi < 0 || mi > 59 || s < 0 || s > 59) {
        Serial.println("Use: T2026-11-15 14:30:05");
        return;
      }
      clockRtc.adjust(DateTime(y, mo, d, h, mi, s));
    }
    char buf[24];
    formatNow(buf, sizeof(buf));
    Serial.printf("Clock: %s\n", buf);
    return;
  }

  // i: icons. "i" lists them; "i<s|c|r|d|f|o|a> [on|off|auto]" forces one
  // (s sensor, c SD card, r clock, d debug, f saved, o recording, a all):
  // on = add, off = remove, auto = normal.
  // With no on/off/auto the icon steps through auto -> on -> off.
  if (cmd == 'i') {
    String arg = line.substring(1);
    arg.trim();
    arg.toLowerCase();
    if (arg.length() == 0) { printIcons(); return; }
    char which = arg.charAt(0);
    String m = arg.substring(1);
    m.trim();
    int idx;
    switch (which) {
      case 's': idx = IC_SENSOR; break;
      case 'c': idx = IC_SD;     break;
      case 'r': idx = IC_RTC;    break;
      case 'd': idx = IC_DEBUG;  break;
      case 'f': idx = IC_SAVED;  break;           // floppy = saved
      case 'o': idx = IC_REC;    break;           // record dot = recording
      case 'a': idx = -1;        break;           // all icons
      default:
        Serial.println("Use: i<s|c|r|d|f|o|a> [on|off|auto]");
        return;
    }
    int mode = -1;
    if (m == "on")        mode = ICONMODE_ON;
    else if (m == "off")  mode = ICONMODE_OFF;
    else if (m == "auto") mode = ICONMODE_AUTO;
    else if (m.length() == 0) {
      if (idx >= 0) mode = (iconMode[idx] + 1) % 3;   // step auto -> on -> off
      else          mode = ICONMODE_AUTO;             // "ia" alone resets all
    } else {
      Serial.println("Use: i<s|c|r|d|f|o|a> [on|off|auto]");
      return;
    }
    for (int i = 0; i < IC_COUNT; i++) if (idx < 0 || idx == i) iconMode[i] = mode;
    printIcons();
    return;
  }

  // k: toggle the NAV button debug
  if (cmd == 'k') {
    navDebug = !navDebug;
    Serial.printf("NAV button debug %s\n", navDebug ? "ON" : "off");
    return;
  }

  // d: start / stop the debug run
  if (cmd == 'd') {
    if (debugActive) stopDebug("stopped");
    else startDebug();
    return;
  }

  // s: print whether the sensor is connected
  if (cmd == 's') {
#if SENSOR_DETECT_ENABLED
    Serial.printf("Sensor: %s (detect pin GPIO%d reads %s)\n",
                  sensorPresent ? "connected" : "NOT connected",
                  SENSOR_DET_PIN, digitalRead(SENSOR_DET_PIN) ? "HIGH" : "LOW");
#else
    Serial.println("Sensor detection is disabled (SENSOR_DETECT_ENABLED 0)");
#endif
    return;
  }

  // p<n>: seconds added/removed per NAV button press
  // v: print the battery reading (compare it with a multimeter to set BAT_CAL)
  if (cmd == 'v') {
    const float v = latestBatteryVolts;
    Serial.printf("Battery: %.3f V (%d%%)  [divider %.2f, cal %.3f]\n",
                  v, voltsToPercent(v), BAT_DIVIDER, BAT_CAL);
    return;
  }

  if (cmd == 'p') {
    if (val < 1) {
      Serial.println("Use: p<seconds>, e.g. p10");
      return;
    }
    lengthStepS = min(val, RECORD_LENGTH_MAX_S - RECORD_LENGTH_MIN_S);
    Serial.printf("Length step: %lu s\n", (unsigned long)lengthStepS);
    return;
  }

  int nL = mL, nR = mR, nT = mT, nB = mB;
  switch (cmd) {
    case 'l': nL = val; break;
    case 'r': nR = val; break;
    case 't': nT = val; break;
    case 'b': nB = val; break;
    case 'w': showBorder = !showBorder; break;
    case 'z': nL = nR = nT = nB = 0; break;
    default: Serial.println("Unknown command - type help for the list"); return;
  }

  if (PANEL_W - nL - nR < 40 || PANEL_H - nT - nB < 30) {
    Serial.println("Window too small - margins not changed");
    return;
  }
  mL = nL; mR = nR; mT = nT; mB = nB;
  Serial.printf("Window %dx%d | margins L%d R%d T%d B%d\n",
                PANEL_W - mL - mR, PANEL_H - mT - mB, mL, mR, mT, mB);
}

void handleSerial() {
  if (!Serial.available()) return;
  handleSerialLine(Serial.readStringUntil('\n'), false);
}

// ===========================================================================
// SECTION 17: SETUP
// ===========================================================================
void setup() {
  Serial.begin(115200);
  Serial.printf("\nFirmware %s\n", FW_VERSION);

#if KEEP_MODEM_OFF
  pinMode(MODEM_EN_PIN, OUTPUT);
  // The board documentation calls GPIO12 peripheral power control. SD needs
  // this HIGH; the modem is not started by this sketch, so it remains idle.
#if SD_NEEDS_PERIPHERAL_POWER
  digitalWrite(MODEM_EN_PIN, HIGH);
#else
  digitalWrite(MODEM_EN_PIN, LOW);
#endif
#endif

  // Buttons
  rtc_gpio_deinit((gpio_num_t)POWER_PIN);        // release pin after deep sleep
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(POWER_PIN, INPUT_PULLUP);
  pinMode(NAV_UP_PIN, INPUT_PULLUP);
  pinMode(NAV_DOWN_PIN, INPUT_PULLUP);
#if SENSOR_DETECT_ENABLED
  pinMode(SENSOR_DET_PIN, INPUT_PULLUP);
  sensorPresent = (digitalRead(SENSOR_DET_PIN) == SENSOR_PRESENT_LEVEL);
#endif
  Serial.printf("Boot: reset reason %d, wake cause %d, POWER pin GPIO%d is %s\n",
                (int)esp_reset_reason(), (int)esp_sleep_get_wakeup_cause(),
                POWER_PIN, digitalRead(POWER_PIN) ? "HIGH" : "LOW");
  navUpArmed = (digitalRead(NAV_UP_PIN) == HIGH);      // a button held at start is not a press
  navDownArmed = (digitalRead(NAV_DOWN_PIN) == HIGH);

  // Woke from deep sleep: only stay on if POWER is held for HOLD_TO_WAKE_MS,
  // otherwise go straight back to sleep (display is never switched on)
  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0) {
    if (sleptWhileHeld) {
      // This wake was just the button being released after power off:
      // go straight back to sleep, now waiting for a normal press
      sleepNow();
    }
    uint32_t t0 = millis();
    while (digitalRead(POWER_PIN) == LOW && (millis() - t0) < HOLD_TO_WAKE_MS) delay(5);
    if (digitalRead(POWER_PIN) == HIGH) sleepNow();  // released too early
  }

  // Start from the button's current state so a button that is still held
  // after waking is not mistaken for a new press (no wait for release needed)
  resetPowerGesture(millis());
  WiFi.mode(WIFI_OFF);
  wifiTerminalLog.reserve(WIFI_LOG_MAX);

  // Configure the ADC before SD start-up so the SD diagnostic can compare the
  // battery voltage before and after the card is powered and mounted.
  analogReadResolution(12);
  analogSetPinAttenuation(HALL_PIN, ADC_11db);
  analogSetPinAttenuation(BAT_PIN, ADC_11db);
  loadVelocityCalibration();

  // I2C bus (the OLED and the DS3231 clock share it)
  Wire.begin(SDA_PIN, SCL_PIN);

  // OLED
  u8g2.setI2CAddress(OLED_ADDR * 2);             // U8g2 uses the 8-bit address
  u8g2.setBusClock(OLED_I2C_HZ);
  u8g2.begin();
  if (displayFlipped) {                          // rotate was used before the last deep sleep
    swapMargins();
    applyDisplayRotation();
  }
  showResetReason();                             // only appears after a brownout / crash / watchdog restart
  showSplash();                                  // flash "WaVeMe" on power on

  // Keep the OLED useful instead of leaving it blank while the card and the
  // remaining startup services are being initialized.
  startupLoading = true;
  drawStartupHello();

#if SD_PRINT_DIAGNOSTICS
  Serial.printf("SD diagnostic: battery before SD = %.3f V\n", readBootBatteryVolts());
#endif

  // Start SD after the OLED animation so the display becomes visible without
  // waiting for card initialization. The ADC is already configured above.
  sdReady = initSD(SD_BOOT_ATTEMPTS);

  const float batteryAfterSd = readBootBatteryVolts();
  applyBatteryReading(batteryAfterSd);
  lastBatMs = millis();
#if SD_PRINT_DIAGNOSTICS
  Serial.printf("SD diagnostic: battery after SD = %.3f V\n", batteryAfterSd);
#endif

  // Real-time clock
  initRTC();
  if (!rtcOk) setStatus("RTC error", 4000);   // a missing card just leaves out the SD icon
  lastSdCheckMs = millis();

  // Start Hall sampling timer
  esp_timer_handle_t timer;
  esp_timer_create_args_t args = {};
  args.callback = &sampleCb;
  args.dispatch_method = ESP_TIMER_TASK;
  args.name = "hall_sample";
  esp_timer_create(&args, &timer);
  esp_timer_start_periodic(timer, SAMPLE_US);

  startupLoading = false;
  startStorageTask();

  printCommands();                               // show every Serial Monitor command at boot
  lastOledActivityMs = millis();
}

// ===========================================================================
// SECTION 18: MAIN LOOP
// ===========================================================================
void loop() {
  uint32_t ms = millis();
  serviceOledIdle(ms);
  serviceRecordingLog();

  // "Powered off" from the Serial Monitor: screen off, only listen for power on / the POWER button
  if (softOff) {
    static uint32_t softHeldSince = 0;
    handleSerial();
    if (digitalRead(POWER_PIN) == LOW) {
      if (softHeldSince == 0) softHeldSince = ms ? ms : 1;
      else if (ms - softHeldSince >= HOLD_TO_WAKE_MS) {
        softHeldSince = 0;
        leaveSoftOff();
      }
    } else {
      softHeldSince = 0;
    }
    delay(20);
    return;
  }

  serviceWifi(ms);

  if (!wifiPopupVisible && !recording) checkCalibrationEntry(ms);
  if (calibrationState != CAL_OFF) {
    handleCalibrationButtons(ms);
    updateBattery(ms);
    updateEspTemperature(ms);
    if (calibrationState != CAL_OFF && ms - lastUpdateMs >= UPDATE_MS) {
      lastUpdateMs = ms;
      rpmMeasured = currentRpm();
      drawCalibration(rpmMeasured);
    }
    return;
  }

  // Suppress normal NAV/POWER handling while the two-button entry gesture
  // is still being held, so it cannot change recording length or power state.
  if (!recording && calibrationBothSince != 0 &&
      readActionButton(ACTION_NAV_UP) == LOW && readActionButton(ACTION_NAV_DOWN) == LOW) {
    resetPowerGesture(ms);
    updateBattery(ms);
    updateEspTemperature(ms);
    if (ms - lastUpdateMs >= UPDATE_MS) {
      lastUpdateMs = ms;
      rpmMeasured = currentRpm();
      draw(rpmMeasured, false);
    }
    return;
  }

  handleRecordButton(ms);
  handleNavButtons(ms);
  handlePowerButton(ms);
  handleSerial();
  updateSensorDetect(ms);
  updateBattery(ms);
  updateEspTemperature(ms);

  ms = millis();  // button handling can start a recording during this pass
  if (ms - lastUpdateMs >= UPDATE_MS) {
    lastUpdateMs = ms;

    // Read the latest completed RPM measurement window
    const RpmWindow measurement = readRpmWindow();
    rpmMeasured = debugActive ? debugRpm() : measurement.rpm;

    const float velocity = velocityFromRpm(rpmMeasured);
    updateVelocityAverage(measurement, velocity, ms);

    // Recording uses the calibrated value in m/s.
    if (recording) {
      recSum += rpmMeasured;
      recCount++;
      velSum += velocity;
      const uint32_t elapsedMs = ms - recStartMs;
      const uint32_t recordMs = recordLenS * 1000UL;
      if (debugActive) {
        captureLogSample(elapsedMs / LOG_INTERVAL_MS, rpmMeasured, velocity);
      } else if (measurement.session == recordingRpmSession) {
        captureLogSample(measurement.slot, rpmMeasured, velocity);
      }
      const bool finalWindowProcessed = elapsedMs >= recordMs && logSlot == logMaxReadings;
      if (finalWindowProcessed || elapsedMs >= recordMs + LOG_INTERVAL_MS) {
        logMissedSlots += logMaxReadings - logSlot;
        finishRecording(elapsedMs);
      }
    }

    // Update display
    bool blinkOn = recording && (((ms - recStartMs) / BLINK_MS) % 2 == 0);
    draw(rpmMeasured, blinkOn);
  }
}
