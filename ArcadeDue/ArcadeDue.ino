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
  KEYBOARD,
  PINBALL_JOY,
  PINBALL_PC,
  KEYBOARD_IMMEDIATE_MODE,
};

#define KEY(kn) keys[static_cast<byte>(KN::kn)]

#define TRACKBALL_DATA 5
#define TRACKBALL_CLOCK 6
PS2Mouse trackball(TRACKBALL_CLOCK, TRACKBALL_DATA, STREAM);

unsigned char cumulativeMask = 0x00;

/* When it is positive, the pinball is in cool-down mode. */
int16_t nudging = 0;
int8_t lastPinballX = 0;
int8_t lastPinballY = 0;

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

static inline void led_on(LEDN LEDName) {
  //   digitalWrite(LEDrows[static_cast<byte>(LEDName)], HIGH);
  //   digitalWrite(LEDcols[static_cast<byte>(LEDName)], LOW);
};

static inline void led_off(LEDN LEDName) {
  digitalWrite(LEDrows[static_cast<byte>(LEDName)], LOW);
  digitalWrite(LEDcols[static_cast<byte>(LEDName)], HIGH);
};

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
}

void setup() {
  Serial.begin(9600);

  // The accelerometer needs I2C
  Wire.begin();
  // Initialize and verify the accelerometer
  accelgyro.initialize();
  mpuConnected = accelgyro.testConnection();
  Serial.println(mpuConnected ? "MPU6050 connection successful" : "MPU6050 connection failed");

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

  // Turn off all LEDs columns
  for (byte col=22; col<40; col++) {
    pinMode(col, OUTPUT);
    digitalWrite(col, HIGH);
  }

  // Turn off all LEDs rows
  for (byte row=14; row<20; row++) {
    pinMode(row, OUTPUT);
    digitalWrite(row, LOW);
  }

  // TODO: LED control
  {
    digitalWrite(26+4, LOW);
    digitalWrite(26+6, LOW);
    digitalWrite(26+8, LOW);
    digitalWrite(26+10, LOW);
  }

  trackball.initialize();
  Keyboard.begin();
  Mouse.begin();
}

int cn=0;
int cw=0;

void loop() {

  /* Read all the buttons */
  for (byte col=0; col<KMS; col++) {
    pinMode(cols[col], OUTPUT);
    digitalWrite(cols[col], LOW);
    delayMicroseconds(10);
    for (byte row=0; row<KMS; row++) {
      keys[col*KMS+row]=!digitalRead(rows[row]);
    }
    pinMode(cols[col], INPUT);
  }

// R4 singled to 4
  pinMode(49, OUTPUT);
  digitalWrite(49, LOW);
  delayMicroseconds(10);
  KEY(R4) = !digitalRead(4);
  pinMode(49, INPUT);

// L8 singled to 3
  pinMode(53, OUTPUT);
  digitalWrite(53, LOW);
  delayMicroseconds(10);
  KEY(L8) = !digitalRead(3);
  pinMode(53, INPUT);

#if 0
  for (byte col=0; col<KMS; col++) {
    for (byte row=0; row<KMS; row++) {
      Serial.print(keys[col*KMS+row]);
    }
    Serial.print(" ");
  }
  Serial.println(" ");
#endif

  bool keysChanged = false;
  for (int k = 0; k < KMS*KMS; k++) {
    if (old_keys[k] != keys[k]) {
      keysChanged = true;
      break;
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
    resetJoysticks();
    leftDirty = true;
    rightDirty = true;
  } else if (mirrorChanged) {
    resetJoysticks();
    leftDirty = true;
  }

  if (mode == Modes::PINBALL_JOY) {
    int8_t pinballX = lastPinballX;
    int8_t pinballY = lastPinballY;

    /* Allow joystick controls while not nudging. */
    if (nudging < 0) {
      pinballX = (int8_t)KEY(LR) - (int8_t)KEY(LL);
      pinballY = (int8_t)KEY(LD) - (int8_t)KEY(LU);
    }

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

    /* ax oscillate around 1100.
     * A powerfull enough side-nudge sends it below 100 or over 2100.
     * az oscillate around 3900.
     * A powerfull enogh push sends it above 4600.
     */
    if (mpuConnected) {
      int16_t ax, ay, az;
      accelgyro.getAcceleration(&ax, &ay, &az);

      if (nudging < 0) {
        nudging = 0;
        if (abs(ax - 1100) > 1000) {
          nudging = 100;
          pinballX = ((ax - 1100) > 0) ? 1 : -1; // right / left nudge
        } else if (abs(az - 3900) > 800) {
          nudging = 100;
          pinballY = -1; // front push
        }
      } else {
        nudging--;
      }
    } else {
      nudging = -1;
    }

    if (pinballX != lastPinballX || pinballY != lastPinballY || modeChanged) {
      JoystickLeft.setXAxis(pinballX);
      JoystickLeft.setYAxis(pinballY);
      lastPinballX = pinballX;
      lastPinballY = pinballY;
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
   * data[0]): Status Byte: 0x01=left button, 0x10=right button
   * data[1]): Movement Data: + is down - is up
   * data[2]): Movement Data: - is left + is right
  */
  int16_t data[3];

  // TODO: LED control
  {
    led_on(LEDN::MS);
    digitalWrite(15+cw, LOW);
    cw = (cw+1) % 4;
    digitalWrite(15+cw, HIGH);
  }
  // The following function is the bottleneck of the firmware
  trackball.write(0xeb); // Send Read Data
  // TODO: LED control
  {
    led_off(LEDN::MS);
    digitalWrite(15+cw, LOW);
    cw = (cw+1) % 4;
    digitalWrite(15+cw, HIGH);
  }
  trackball.report(data);

  if (usbReady && !trackball.timed_out()) {
    if (data[2] != 0 || data[1] != 0) {
      Mouse.move(data[2], data[1], 0);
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

    if (pressedMask == 0 && cumulativeMask != 0) {
      Keyboard.write(asetniop_lut[cumulativeMask]);
      delay(50);
      cumulativeMask = 0;
    } else {
      cumulativeMask |= pressedMask;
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
