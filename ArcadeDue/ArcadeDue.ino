// Implements two Joysticks, one Keyboard and a Mouse running
// on the Arduino Due connected to my arcade machine.
// 
// by Renato Grottesi
// 09/08/2021
//--------------------------------------------------------------------

#include <Keyboard.h>
#include <Mouse.h>
/* From: http://github.com/kristopher/PS2-Mouse-Arduino */
#include "PS2Mouse.h"
/* From: https://github.com/MHeironimus/ArduinoJoystickLibrary */
#include <Joystick.h>
/* From: https://github.com/ElectronicCats/mpu6050 */
#include "I2Cdev.h"
#include "MPU6050.h"
#include "Wire.h"
/* Local ASETNIOP implementation */
#include "Asetniop.h"

MPU6050 accelgyro;
bool mpuConnected = false;

Joystick_ JoystickLeft(
  0x03, JOYSTICK_TYPE_GAMEPAD,
  20, 0,                  // 20 buttons (PLAYER_ONE uses 0..19), 0 hat switches
  true, true, true,       // X, Y, Z
  true, false, false,     // Rx, no Ry, no Rz
  false, false, false, false, false // no unused simulator axes
);
Joystick_ JoystickRight(
  0x04, JOYSTICK_TYPE_GAMEPAD,
  20, 0,                  // 20 buttons (match JoystickLeft), 0 hat switches
  true, true, true,       // X, Y, Z (match JoystickLeft)
  true, false, false,     // Rx, no Ry, no Rz (match JoystickLeft)
  false, false, false, false, false // no unused simulator axes
);

// Keyboard Matrix Size
#define KMS 6
const byte rows[KMS] = {42, 44, 46, 48, 50, 12};
const byte cols[KMS] = {43, 45, 47, 49, 51, 53};
byte keys[KMS*KMS] = {0, };
byte old_keys[KMS*KMS] = {0, };
unsigned long keyLockoutUntil[KMS*KMS] = {0, };
const unsigned long KEY_DEBOUNCE_MS = 5;
const byte immediate_keys[KMS*KMS] = {
  'q', 'w', 'e', 'r', 't', 'y',
  'u', 'i', 'o', 'p', 'a', 's',
  'd', 'f', 'g', 'h', 'j', 'k',
  'l', 'z', 'x', 'c', 'v', 'b',
  'n', 'm', '0', '1', '2', '3',
  '4', '5', '6', '7', '8', '9',
};

/* Key Names */
enum struct KN: byte{
  C1, N1, C2, C3, C4, N2,
  P2, P1, P3, P4, P5, N3,
  R8, RL, R6, R5, R7, RU,
  R4, RD, R2, R1, R3, RR,
  L4, LR, L2, L3, L1, LD,
  L8, LU, L6, L7, L5, LL
};

enum struct Modes: byte{
  PLAYER_ONE,
  PLAYER_TWO,
  ASETNIOP,
  PINBALL_JOY,
  KEYBOARD_IMMEDIATE_MODE,
};

#define KEY(kn) keys[static_cast<byte>(KN::kn)]

#define TRACKBALL_DATA 5
#define TRACKBALL_CLOCK 6
PS2Mouse trackball(TRACKBALL_CLOCK, TRACKBALL_DATA, STREAM);

unsigned char cumulativeMask = 0x00;
unsigned long asetniopCooldownUntil = 0;
const unsigned long ASETNIOP_COOLDOWN_MS = 50;

/* Pinball accelerometer nudge state & tuning (MPU6050 @ +-2g, 20 Hz DLPF) */
enum struct NudgeState: byte {
  IDLE,
  PULSING,
  COOLDOWN,
};
const int16_t NUDGE_X_THRESHOLD = 1700;       // Flipper mash peaks ~960; real side nudges 2000..4200
const int16_t NUDGE_Z_THRESHOLD = 1600;       // Flipper mash peaks ~470; real front pushes 2000..3500
const int16_t NUDGE_SETTLE_THRESHOLD = 800;   // Cabinet must settle below this before re-arming
const int16_t NUDGE_BASE_TRACK_LIMIT = 600;   // Only adapt resting EMA baseline while calm
const unsigned long NUDGE_PULSE_MS = 80;      // Duration to hold digital nudge output
const unsigned long NUDGE_COOLDOWN_MS = 400;  // Minimum lockout after nudge starts
const unsigned long NUDGE_SETTLE_MS = 120;    // Continuous quiet time required to re-arm
const unsigned long MPU_SAMPLE_MS = 5;        // Fixed 200 Hz sampling (independent of loop speed)

NudgeState nudgeState = NudgeState::IDLE;
unsigned long nudgeStartMs = 0;
unsigned long nudgeQuietSinceMs = 0;
unsigned long lastMpuSampleMs = 0;
int8_t nudgeDirX = 0;
int8_t nudgeDirY = 0;
bool mpuBaseInit = false;
float mpuBaseX = 0.0f;
float mpuBaseZ = 0.0f;
int8_t lastPinballX = 0;
int8_t lastPinballY = 0;
int8_t lastNudgeX = 0;
int8_t lastNudgeY = 0;

/* USB enumeration state tracking (avoid sending HID reports mid-enumeration) */
bool usbWasConfigured = false;
unsigned long usbConfiguredAt = 0;
bool initialHidSent = false;
const unsigned long USB_SETTLE_MS = 500;

Modes mode = Modes::PLAYER_TWO;
Modes old_mode = mode;
bool mirrorMode = false;

/* LEDs Names */
enum struct LEDN: byte{
  MS,
  C1, C2, C3, C4,
  P1, P2, P3, P4, P5,
  R1, R2, R3, R4, R5, R6, R7, R8,
  L1, L2, L3, L4, L5, L6, L7, L8,
};

const byte LEDrows[] = {
  19, 
  15, 16, 17, 18, 
  15, 14, 16, 17, 18, 
  15, 16, 17, 18, 15, 16, 17, 18, 
  15, 16, 17, 18, 15, 16, 17, 18, 
};

const byte LEDcols[] = {
  38, 
  26, 26, 26, 26, 
  28, 28, 28, 28, 28, 
  32, 32, 32, 32, 30, 30, 30, 30, 
  34, 34, 34, 34, 36, 36, 36, 36, 
};

const byte LED_ROW_COUNT = 6;
const byte LED_COL_COUNT = 7;
const byte ledRowPins[LED_ROW_COUNT] = {14, 15, 16, 17, 18, 19};
const byte ledColPins[LED_COL_COUNT] = {26, 28, 30, 32, 34, 36, 38};

Pio* ledRowPio[LED_ROW_COUNT];
uint32_t ledRowBit[LED_ROW_COUNT];
Pio* ledColPio[LED_COL_COUNT];
uint32_t ledColBit[LED_COL_COUNT];

volatile uint8_t ledColRows[LED_COL_COUNT] = {0, };
volatile byte ledScanCol = 0;

void TC3_Handler() {
  TC_GetStatus(TC1, 0);

  // Blank previous column first to prevent ghosting
  ledColPio[ledScanCol]->PIO_SODR = ledColBit[ledScanCol];

  // Find next active column (skips empty columns to maximize brightness)
  byte nextCol = ledScanCol;
  uint8_t rowBits = 0;
  for (byte i = 0; i < LED_COL_COUNT; i++) {
    nextCol = (nextCol + 1) % LED_COL_COUNT;
    rowBits = ledColRows[nextCol];
    if (rowBits != 0) break;
  }
  ledScanCol = nextCol;

  // Set row anode levels for this column
  for (byte r = 0; r < LED_ROW_COUNT; r++) {
    if (rowBits & (1 << r)) {
      ledRowPio[r]->PIO_SODR = ledRowBit[r];
    } else {
      ledRowPio[r]->PIO_CODR = ledRowBit[r];
    }
  }

  // Enable column cathode if any LED in this column is lit
  if (rowBits != 0) {
    ledColPio[ledScanCol]->PIO_CODR = ledColBit[ledScanCol];
  }
}

static void setLedInBuffer(uint8_t buf[LED_COL_COUNT], LEDN led) {
  byte idx = static_cast<byte>(led);
  byte rPin = LEDrows[idx];
  byte cPin = LEDcols[idx];
  for (byte c = 0; c < LED_COL_COUNT; c++) {
    if (ledColPins[c] == cPin) {
      for (byte r = 0; r < LED_ROW_COUNT; r++) {
        if (ledRowPins[r] == rPin) {
          buf[c] |= (1 << r);
          return;
        }
      }
    }
  }
}

static void updateModeLeds() {
  uint8_t buf[LED_COL_COUNT] = {0, };
  setLedInBuffer(buf, LEDN::MS);

  if (mode == Modes::PLAYER_TWO) {
    setLedInBuffer(buf, LEDN::C1); setLedInBuffer(buf, LEDN::C2);
    setLedInBuffer(buf, LEDN::C3); setLedInBuffer(buf, LEDN::C4);
    setLedInBuffer(buf, LEDN::L1); setLedInBuffer(buf, LEDN::L2);
    setLedInBuffer(buf, LEDN::L3); setLedInBuffer(buf, LEDN::L4);
    setLedInBuffer(buf, LEDN::L5); setLedInBuffer(buf, LEDN::L6);
    setLedInBuffer(buf, LEDN::L7); setLedInBuffer(buf, LEDN::L8);
    setLedInBuffer(buf, LEDN::R1); setLedInBuffer(buf, LEDN::R2);
    setLedInBuffer(buf, LEDN::R3); setLedInBuffer(buf, LEDN::R4);
    setLedInBuffer(buf, LEDN::R5); setLedInBuffer(buf, LEDN::R6);
    setLedInBuffer(buf, LEDN::R7); setLedInBuffer(buf, LEDN::R8);
  } else if (mode == Modes::PLAYER_ONE) {
    setLedInBuffer(buf, LEDN::C1); setLedInBuffer(buf, LEDN::C2);
    setLedInBuffer(buf, mirrorMode ? LEDN::C4 : LEDN::C3);
    setLedInBuffer(buf, LEDN::L1); setLedInBuffer(buf, LEDN::L2);
    setLedInBuffer(buf, LEDN::L3); setLedInBuffer(buf, LEDN::L4);
    setLedInBuffer(buf, LEDN::L5); setLedInBuffer(buf, LEDN::L6);
    setLedInBuffer(buf, LEDN::L7); setLedInBuffer(buf, LEDN::L8);
    setLedInBuffer(buf, LEDN::R1); setLedInBuffer(buf, LEDN::R2);
    setLedInBuffer(buf, LEDN::R3); setLedInBuffer(buf, LEDN::R4);
    setLedInBuffer(buf, LEDN::R5); setLedInBuffer(buf, LEDN::R6);
    setLedInBuffer(buf, LEDN::R7); setLedInBuffer(buf, LEDN::R8);
  } else if (mode == Modes::PINBALL_JOY) {
    setLedInBuffer(buf, LEDN::P1); setLedInBuffer(buf, LEDN::P2);
    setLedInBuffer(buf, LEDN::P3); setLedInBuffer(buf, LEDN::P4);
    setLedInBuffer(buf, LEDN::P5);
    setLedInBuffer(buf, LEDN::L1); setLedInBuffer(buf, LEDN::L7);
    setLedInBuffer(buf, LEDN::L8);
    setLedInBuffer(buf, LEDN::C1); setLedInBuffer(buf, LEDN::C2);
  } else if (mode == Modes::ASETNIOP) {
    setLedInBuffer(buf, LEDN::L1); setLedInBuffer(buf, LEDN::L2);
    setLedInBuffer(buf, LEDN::L3); setLedInBuffer(buf, LEDN::L4);
    setLedInBuffer(buf, LEDN::R1); setLedInBuffer(buf, LEDN::R2);
    setLedInBuffer(buf, LEDN::R3); setLedInBuffer(buf, LEDN::R4);
  } else if (mode == Modes::KEYBOARD_IMMEDIATE_MODE) {
    for (byte i = 0; i <= static_cast<byte>(LEDN::L8); i++) {
      setLedInBuffer(buf, static_cast<LEDN>(i));
    }
  }

  for (byte c = 0; c < LED_COL_COUNT; c++) {
    ledColRows[c] = buf[c];
  }
}

static void startLedTimer() {
  for (byte r = 0; r < LED_ROW_COUNT; r++) {
    ledRowPio[r] = g_APinDescription[ledRowPins[r]].pPort;
    ledRowBit[r] = g_APinDescription[ledRowPins[r]].ulPin;
  }
  for (byte c = 0; c < LED_COL_COUNT; c++) {
    ledColPio[c] = g_APinDescription[ledColPins[c]].pPort;
    ledColBit[c] = g_APinDescription[ledColPins[c]].ulPin;
  }

  pmc_set_writeprotect(false);
  pmc_enable_periph_clk((uint32_t)TC3_IRQn);
  TC_Configure(TC1, 0, TC_CMR_WAVE | TC_CMR_WAVSEL_UP_RC | TC_CMR_TCCLKS_TIMER_CLOCK4);
  // 84 MHz / 128 = 656,250 Hz; 469 counts -> ~1,400 Hz (>=200 Hz full-frame across 7 cols)
  TC_SetRC(TC1, 0, 469);
  TC_Start(TC1, 0);
  TC1->TC_CHANNEL[0].TC_IER = TC_IER_CPCS;
  TC1->TC_CHANNEL[0].TC_IDR = ~TC_IER_CPCS;
  NVIC_SetPriority(TC3_IRQn, 5); // lower priority than USB/SysTick
  NVIC_EnableIRQ(TC3_IRQn);
}

static void resetJoysticks() {
  JoystickLeft.setXAxis(0);
  JoystickLeft.setYAxis(0);
  JoystickLeft.setZAxis(0);
  JoystickLeft.setRxAxis(0);
  for (uint8_t b = 0; b < 20; b++) {
    JoystickLeft.releaseButton(b);
  }

  JoystickRight.setXAxis(0);
  JoystickRight.setYAxis(0);
  JoystickRight.setZAxis(0);
  JoystickRight.setRxAxis(0);
  for (uint8_t b = 0; b < 20; b++) {
    JoystickRight.releaseButton(b);
  }

  lastPinballX = 0;
  lastPinballY = 0;
  lastNudgeX = 0;
  lastNudgeY = 0;
}

static void sendMouseMove(int16_t dx, int16_t dy) {
  while (dx != 0 || dy != 0) {
    int8_t stepX = (dx > 127) ? 127 : (dx < -127 ? -127 : (int8_t)dx);
    int8_t stepY = (dy > 127) ? 127 : (dy < -127 ? -127 : (int8_t)dy);
    Mouse.move(stepX, stepY, 0);
    dx -= stepX;
    dy -= stepY;
  }
}

void setup() {
  // The accelerometer needs I2C (400 kHz Fast Mode supported natively by MPU6050)
  Wire.begin();
  Wire.setClock(400000);
  // Initialize and verify the accelerometer
  accelgyro.initialize();
  mpuConnected = accelgyro.testConnection();
  if (mpuConnected) {
    accelgyro.setDLPFMode(MPU6050_DLPF_BW_20);
  }

  // Initialize the joysticks in manual-send mode to avoid flooding USB HID
  JoystickLeft.setXAxisRange(-1, 1);
  JoystickLeft.setYAxisRange(-1, 1);
  JoystickLeft.setZAxisRange(-1, 1);
  JoystickLeft.setRxAxisRange(-1, 1);
  JoystickLeft.begin(false);

  JoystickRight.setXAxisRange(-1, 1);
  JoystickRight.setYAxisRange(-1, 1);
  JoystickRight.setZAxisRange(-1, 1);
  JoystickRight.setRxAxisRange(-1, 1);
  JoystickRight.begin(false);

  resetJoysticks();

  // Set all rows as input pullup, connected directly to the buttons
  for (byte row=0; row<KMS; row++) {
    pinMode(rows[row], INPUT_PULLUP);
  }
  // Set all columns to high impedance, connected to the buttons via diodes
  for (byte col=0; col<KMS; col++) {
    pinMode(cols[col], INPUT);
  }

  // Singled out input pins
  pinMode(3, INPUT_PULLUP);
  pinMode(4, INPUT_PULLUP);

  // Turn off all LED columns (only the 7 wired LED column pins)
  for (byte c = 0; c < LED_COL_COUNT; c++) {
    pinMode(ledColPins[c], OUTPUT);
    digitalWrite(ledColPins[c], HIGH);
  }

  // Turn off all LED rows (only the 6 wired LED row pins)
  for (byte r = 0; r < LED_ROW_COUNT; r++) {
    pinMode(ledRowPins[r], OUTPUT);
    digitalWrite(ledRowPins[r], LOW);
  }

  updateModeLeds();
  startLedTimer();

  trackball.initialize();
  trackball.start_stream();
  Keyboard.begin();
  Mouse.begin();
}

void loop() {
  unsigned long now = millis();

  /* Read all the buttons into raw buffer, then apply eager 5 ms per-key debounce */
  byte rawKeys[KMS*KMS];
  for (byte col = 0; col < KMS; col++) {
    pinMode(cols[col], OUTPUT);
    digitalWrite(cols[col], LOW);
    delayMicroseconds(10);
    for (byte row = 0; row < KMS; row++) {
      rawKeys[col*KMS + row] = !digitalRead(rows[row]);
    }
    pinMode(cols[col], INPUT);
  }

  // R4 singled to 4
  pinMode(49, OUTPUT);
  digitalWrite(49, LOW);
  delayMicroseconds(10);
  rawKeys[static_cast<byte>(KN::R4)] = !digitalRead(4);
  pinMode(49, INPUT);

  // L8 singled to 3
  pinMode(53, OUTPUT);
  digitalWrite(53, LOW);
  delayMicroseconds(10);
  rawKeys[static_cast<byte>(KN::L8)] = !digitalRead(3);
  pinMode(53, INPUT);

  bool keysChanged = false;
  for (int k = 0; k < KMS*KMS; k++) {
    if (rawKeys[k] != keys[k] && (long)(now - keyLockoutUntil[k]) >= 0) {
      keys[k] = rawKeys[k];
      keyLockoutUntil[k] = now + KEY_DEBOUNCE_MS;
    }
    if (old_keys[k] != keys[k]) {
      keysChanged = true;
    }
  }

  /* Track USB configuration so we don't transmit during enumeration */
  bool usbConfigured = USBDevice.configured();
  if (!usbConfigured) {
    usbWasConfigured = false;
    initialHidSent = false;
  } else if (!usbWasConfigured) {
    usbWasConfigured = true;
    usbConfiguredAt = millis();
    initialHidSent = false;
  }
  bool usbReady = usbConfigured && ((unsigned long)(millis() - usbConfiguredAt) >= USB_SETTLE_MS);

  old_mode = mode;
  if(KEY(P2) && KEY(P3) && KEY(C1)) mode = Modes::PLAYER_ONE;
  if(KEY(P2) && KEY(P3) && KEY(C2)) mode = Modes::PLAYER_TWO;
  if(KEY(P2) && KEY(P3) && KEY(C3)) mode = Modes::ASETNIOP;
  if(KEY(P2) && KEY(P3) && KEY(C4)) mode = Modes::KEYBOARD_IMMEDIATE_MODE;
  if(KEY(P2) && KEY(P3) && KEY(P4) && KEY(P5)) mode = Modes::PINBALL_JOY;

  bool modeChanged = (old_mode != mode);
  bool mirrorChanged = false;
  if (modeChanged) {
    mirrorMode = false;
  } else if (mode == Modes::PLAYER_ONE && !(KEY(P2) && KEY(P3))) {
    bool oldMirror = mirrorMode;
    if (KEY(C4)) mirrorMode = true;
    if (KEY(C3)) mirrorMode = false;
    mirrorChanged = (oldMirror != mirrorMode);
  }

  bool leftDirty = false;
  bool rightDirty = false;

  if (modeChanged) {
    if (usbReady) {
      Keyboard.releaseAll();
    }
    cumulativeMask = 0;
    resetJoysticks();
    leftDirty = true;
    rightDirty = true;
    if (mode == Modes::PINBALL_JOY) {
      nudgeState = NudgeState::COOLDOWN;
      nudgeStartMs = now;
      nudgeQuietSinceMs = 0;
      lastMpuSampleMs = now;
      nudgeDirX = 0;
      nudgeDirY = 0;
      mpuBaseInit = false;
    }
  } else if (mirrorChanged) {
    resetJoysticks();
    leftDirty = true;
  }

  if (modeChanged || mirrorChanged) {
    updateModeLeds();
  }

  if (mode == Modes::PINBALL_JOY) {
    if (keysChanged || modeChanged) {
      JoystickLeft.setZAxis(0);
      JoystickLeft.setRxAxis(0);
      JoystickLeft.setButton(0, KEY(P2));
      JoystickLeft.setButton(1, KEY(P3));
      JoystickLeft.setButton(2, KEY(P4));
      JoystickLeft.setButton(3, KEY(L1));
      JoystickLeft.setButton(4, KEY(L7));
      JoystickLeft.setButton(5, KEY(L8));
      JoystickLeft.setButton(6, KEY(P1));
      JoystickLeft.setButton(7, KEY(P5));
      JoystickLeft.setButton(8, KEY(C1));
      JoystickLeft.setButton(9, KEY(C2));
      leftDirty = true;
    }

    if (mpuConnected) {
      if ((unsigned long)(now - lastMpuSampleMs) >= MPU_SAMPLE_MS) {
        lastMpuSampleMs = now;
        int16_t ax, ay, az;
        accelgyro.getAcceleration(&ax, &ay, &az);
        if (!mpuBaseInit) {
          mpuBaseX = ax;
          mpuBaseZ = az;
          mpuBaseInit = true;
        }

        int16_t dx = (int16_t)(ax - mpuBaseX);
        int16_t dz = (int16_t)(az - mpuBaseZ);

        // Slowly track resting tilt/drift (~1 s EMA at 200 Hz) only when calm and idle
        if (nudgeState == NudgeState::IDLE &&
            abs(dx) < NUDGE_BASE_TRACK_LIMIT &&
            abs(dz) < NUDGE_BASE_TRACK_LIMIT) {
          mpuBaseX += (ax - mpuBaseX) * 0.005f;
          mpuBaseZ += (az - mpuBaseZ) * 0.005f;
        }

        if (nudgeState == NudgeState::IDLE) {
          bool xOver = abs(dx) > NUDGE_X_THRESHOLD;
          bool zOver = abs(dz) > NUDGE_Z_THRESHOLD;
          if (xOver || zOver) {
            if (xOver && (!zOver || abs(dx) >= abs(dz))) {
              nudgeDirX = (dx > 0) ? 1 : -1; // right / left nudge
              nudgeDirY = 0;
            } else {
              nudgeDirX = 0;
              nudgeDirY = -1; // front push
            }
            nudgeState = NudgeState::PULSING;
            nudgeStartMs = now;
            nudgeQuietSinceMs = 0;
          }
        } else if (nudgeState == NudgeState::PULSING) {
          if ((unsigned long)(now - nudgeStartMs) >= NUDGE_PULSE_MS) {
            nudgeState = NudgeState::COOLDOWN;
            nudgeDirX = 0;
            nudgeDirY = 0;
            nudgeQuietSinceMs = 0;
          }
        } else { // NudgeState::COOLDOWN
          if ((unsigned long)(now - nudgeStartMs) >= NUDGE_COOLDOWN_MS) {
            if (abs(dx) < NUDGE_SETTLE_THRESHOLD && abs(dz) < NUDGE_SETTLE_THRESHOLD) {
              if (nudgeQuietSinceMs == 0) {
                nudgeQuietSinceMs = now;
              } else if ((unsigned long)(now - nudgeQuietSinceMs) >= NUDGE_SETTLE_MS) {
                nudgeState = NudgeState::IDLE;
              }
            } else {
              nudgeQuietSinceMs = 0; // still ringing, keep waiting
            }
          }
        }
      }
    } else {
      nudgeState = NudgeState::IDLE;
      nudgeDirX = 0;
      nudgeDirY = 0;
    }

    int8_t pinballX = (int8_t)KEY(LR) - (int8_t)KEY(LL);
    int8_t pinballY = (int8_t)KEY(LD) - (int8_t)KEY(LU);
    if (pinballX != lastPinballX || pinballY != lastPinballY || modeChanged) {
      JoystickLeft.setXAxis(pinballX);
      JoystickLeft.setYAxis(pinballY);
      lastPinballX = pinballX;
      lastPinballY = pinballY;
      leftDirty = true;
    }

    int8_t nudgeX = (nudgeState == NudgeState::PULSING) ? nudgeDirX : 0;
    int8_t nudgeY = (nudgeState == NudgeState::PULSING) ? nudgeDirY : 0;
    if (nudgeX != lastNudgeX || nudgeY != lastNudgeY || modeChanged) {
      JoystickLeft.setButton(12, nudgeY < 0); // D-pad Up: front push
      JoystickLeft.setButton(13, 0);          // D-pad Down
      JoystickLeft.setButton(14, nudgeX < 0); // D-pad Left: left nudge
      JoystickLeft.setButton(15, nudgeX > 0); // D-pad Right: right nudge
      lastNudgeX = nudgeX;
      lastNudgeY = nudgeY;
      leftDirty = true;
    }
  }

  if (mode == Modes::PLAYER_ONE && (keysChanged || modeChanged || mirrorChanged)) {
    if (mirrorMode) {
      // Mirror mode: right stick & action buttons mirror onto P1 gamepad (excluding Select/Start)
      JoystickLeft.setXAxis((int8_t)(KEY(LR) || KEY(RR)) - (int8_t)(KEY(LL) || KEY(RL)));
      JoystickLeft.setYAxis((int8_t)(KEY(LD) || KEY(RD)) - (int8_t)(KEY(LU) || KEY(RU)));
      JoystickLeft.setZAxis(0);
      JoystickLeft.setRxAxis(0);
      JoystickLeft.setButton(0, KEY(L6) || KEY(R6));
      JoystickLeft.setButton(1, KEY(L2) || KEY(R2));
      JoystickLeft.setButton(2, KEY(L5) || KEY(R5));
      JoystickLeft.setButton(3, KEY(L1) || KEY(R1));
      JoystickLeft.setButton(4, KEY(L7) || KEY(R7));
      JoystickLeft.setButton(5, KEY(L8) || KEY(R8));
      JoystickLeft.setButton(6, KEY(L3) || KEY(R3));
      JoystickLeft.setButton(7, KEY(L4) || KEY(R4));
      JoystickLeft.setButton(8, KEY(C1));
      JoystickLeft.setButton(9, KEY(C2));
      for (uint8_t b = 10; b < 20; b++) {
        JoystickLeft.setButton(b, 0);
      }
    } else {
      // Normal 1P mode: right stick -> right thumbstick, right buttons -> L3/R3/D-pad
      JoystickLeft.setXAxis((int8_t)KEY(LR) - (int8_t)KEY(LL));
      JoystickLeft.setYAxis((int8_t)KEY(LD) - (int8_t)KEY(LU));
      JoystickLeft.setButton(0, KEY(L6));
      JoystickLeft.setButton(1, KEY(L2));
      JoystickLeft.setButton(2, KEY(L5));
      JoystickLeft.setButton(3, KEY(L1));
      JoystickLeft.setButton(4, KEY(L7));
      JoystickLeft.setButton(5, KEY(L8));
      JoystickLeft.setButton(6, KEY(L3));
      JoystickLeft.setButton(7, KEY(L4));
      JoystickLeft.setButton(8, KEY(C1));
      JoystickLeft.setButton(9, KEY(C2));
      JoystickLeft.setZAxis((int8_t)KEY(RR) - (int8_t)KEY(RL));
      JoystickLeft.setRxAxis((int8_t)KEY(RD) - (int8_t)KEY(RU));
      JoystickLeft.setButton(10, KEY(R5) || KEY(R1)); // L3 (old b12, b13)
      JoystickLeft.setButton(11, KEY(R6) || KEY(R2)); // R3 (old b10, b11)
      JoystickLeft.setButton(12, KEY(R3));            // D-pad Up (old b16)
      JoystickLeft.setButton(13, KEY(R8));            // D-pad Down (old b15)
      JoystickLeft.setButton(14, KEY(R7));            // D-pad Left (old b14)
      JoystickLeft.setButton(15, KEY(R4));            // D-pad Right (old b17)
      JoystickLeft.setButton(16, 0);
      JoystickLeft.setButton(17, 0);
      JoystickLeft.setButton(18, 0);
      JoystickLeft.setButton(19, 0);
    }
    leftDirty = true;
  }

  if (mode == Modes::PLAYER_TWO && (keysChanged || modeChanged)) {
    JoystickLeft.setZAxis(0);
    JoystickLeft.setRxAxis(0);
    JoystickLeft.setXAxis((int8_t)KEY(LR) - (int8_t)KEY(LL));
    JoystickLeft.setYAxis((int8_t)KEY(LD) - (int8_t)KEY(LU));
    JoystickLeft.setButton(0, KEY(L6));
    JoystickLeft.setButton(1, KEY(L2));
    JoystickLeft.setButton(2, KEY(L5));
    JoystickLeft.setButton(3, KEY(L1));
    JoystickLeft.setButton(4, KEY(L7));
    JoystickLeft.setButton(5, KEY(L8));
    JoystickLeft.setButton(6, KEY(L3));
    JoystickLeft.setButton(7, KEY(L4));
    JoystickLeft.setButton(8, KEY(C1));
    JoystickLeft.setButton(9, KEY(C2));
    leftDirty = true;

    JoystickRight.setZAxis(0);
    JoystickRight.setRxAxis(0);
    JoystickRight.setXAxis((int8_t)KEY(RR) - (int8_t)KEY(RL));
    JoystickRight.setYAxis((int8_t)KEY(RD) - (int8_t)KEY(RU));
    JoystickRight.setButton(0, KEY(R6));
    JoystickRight.setButton(1, KEY(R2));
    JoystickRight.setButton(2, KEY(R5));
    JoystickRight.setButton(3, KEY(R1));
    JoystickRight.setButton(4, KEY(R7));
    JoystickRight.setButton(5, KEY(R8));
    JoystickRight.setButton(6, KEY(R3));
    JoystickRight.setButton(7, KEY(R4));
    JoystickRight.setButton(8, KEY(C3));
    JoystickRight.setButton(9, KEY(C4));
    rightDirty = true;
  }

  if (usbReady) {
    if (!initialHidSent) {
      JoystickLeft.sendState();
      JoystickRight.sendState();
      initialHidSent = true;
    } else {
      if (leftDirty) JoystickLeft.sendState();
      if (rightDirty) JoystickRight.sendState();
    }
  }

  /**
   * data[0]): Status Byte: 0x01=left button, 0x02=right button
   * data[1]): Movement Data: + is down - is up
   * data[2]): Movement Data: - is left + is right
  */
  int16_t data[3];
  if (trackball.read_stream(data) && usbReady) {
    if (data[2] != 0 || data[1] != 0) {
      sendMouseMove(data[2], data[1]);
    }
    if ((data[0] & 0x1) && !(Mouse.isPressed(MOUSE_LEFT)))   Mouse.press(MOUSE_LEFT);
    if (!(data[0] & 0x1) && (Mouse.isPressed(MOUSE_LEFT)))   Mouse.release(MOUSE_LEFT);
    data[0] >>= 1;
    if ((data[0] & 0x1) && !(Mouse.isPressed(MOUSE_RIGHT)))  Mouse.press(MOUSE_RIGHT);
    if (!(data[0] & 0x1) && (Mouse.isPressed(MOUSE_RIGHT)))  Mouse.release(MOUSE_RIGHT);
  }

  if (usbReady && mode == Modes::ASETNIOP) {
    unsigned char pressedMask = 0x00;
    pressedMask |= (KEY(L1)) << 7;
    pressedMask |= (KEY(L2)) << 6;
    pressedMask |= (KEY(L3)) << 5;
    pressedMask |= (KEY(L4)) << 4;
    pressedMask |= (KEY(R1)) << 3;
    pressedMask |= (KEY(R2)) << 2;
    pressedMask |= (KEY(R3)) << 1;
    pressedMask |= (KEY(R4)) << 0;

    if ((long)(now - asetniopCooldownUntil) >= 0) {
      if (pressedMask == 0 && cumulativeMask != 0) {
        char c = asetniop_lut[cumulativeMask];
        if (c != 0) {
          Keyboard.write(c);
          asetniopCooldownUntil = now + ASETNIOP_COOLDOWN_MS;
        }
        cumulativeMask = 0;
      } else {
        cumulativeMask |= pressedMask;
      }
    }
  }

  if (usbReady && mode == Modes::KEYBOARD_IMMEDIATE_MODE) {
    for (int k = 0; k < KMS*KMS; k++) {
      if (old_keys[k] != keys[k]) {
        if (keys[k]) {
          Keyboard.press(immediate_keys[k]);
        } else {
          Keyboard.release(immediate_keys[k]);
        }
      }
    }
  }

  for(int k=0; k<KMS*KMS; k++) {
    old_keys[k] = keys[k]; 
  }

}
