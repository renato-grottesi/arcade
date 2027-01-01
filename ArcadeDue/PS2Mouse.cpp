
#if defined(ARDUINO) && ARDUINO >= 100
#include "Arduino.h"
#else
#include "WConstants.h"
#endif

#include "HardwareSerial.h"
#include "PS2Mouse.h"

// Standard ARMv7-M (Cortex-M3) DWT cycle counter registers (not exposed in older CMSIS)
#define ARM_DWT_CTRL   (*(volatile uint32_t *)0xE0001000UL)
#define ARM_DWT_CYCCNT (*(volatile uint32_t *)0xE0001004UL)

PS2Mouse* PS2Mouse::_isrInstance = NULL;

void PS2Mouse::_isrThunk() {
  if (_isrInstance) {
    _isrInstance->handle_clock_falling();
  }
}

PS2Mouse::PS2Mouse(int clock_pin, int data_pin, int mode) {
  _clock_pin = clock_pin;
  _data_pin = data_pin;
  _mode = mode;
  _initialized = false;
  _disabled = true;
  _enabled = false;
  _timed_out = false;
  _timeout_us = 25000;
  _clk_pio = NULL;
  _clk_bit = 0;
  _data_pio = NULL;
  _data_bit = 0;
  _isr_bit_count = 0;
  _isr_cur_byte = 0;
  _isr_parity = 0;
  _isr_byte_idx = 0;
  _isr_last_cyccnt = 0;
  _isr_pkt_corrupt = false;
  _accum_dx = 0;
  _accum_dy = 0;
  _latest_status = 0;
  _has_data = false;
}

void PS2Mouse::start_stream() {
  _clk_pio = g_APinDescription[_clock_pin].pPort;
  _clk_bit = g_APinDescription[_clock_pin].ulPin;
  _data_pio = g_APinDescription[_data_pin].pPort;
  _data_bit = g_APinDescription[_data_pin].ulPin;

  // Enable Cortex-M3 hardware cycle counter (84 MHz, immune to SysTick ISR races)
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  ARM_DWT_CTRL |= 1UL;

  _isr_bit_count = 0;
  _isr_byte_idx = 0;
  _isr_last_cyccnt = ARM_DWT_CYCCNT;
  _isr_pkt_corrupt = false;
  _accum_dx = 0;
  _accum_dy = 0;
  _latest_status = 0;
  _has_data = false;
  _isrInstance = this;

  // Release clock & data lines and enable SAM3X8E silicon glitch filter on both
  pull_high(_data_pin);
  pull_high(_clock_pin);
  _clk_pio->PIO_SCIFSR = _clk_bit;
  _clk_pio->PIO_IFER = _clk_bit;
  _data_pio->PIO_SCIFSR = _data_bit;
  _data_pio->PIO_IFER = _data_bit;

  attachInterrupt(digitalPinToInterrupt(_clock_pin), _isrThunk, FALLING);
}

void PS2Mouse::handle_clock_falling() {
  // Reject sub-microsecond capacitive crosstalk spikes if clock already bounced HIGH
  if (_clk_pio->PIO_PDSR & _clk_bit) return;

  // 84 MHz cycle counter: 84 cycles == 1 us
  const uint32_t CYCLES_PER_US = SystemCoreClock / 1000000UL;
  uint32_t now = ARM_DWT_CYCCNT;
  uint32_t dt_us = (uint32_t)(now - _isr_last_cyccnt) / CYCLES_PER_US;

  // Real PS/2 clock period is 60..100 us; anything < 30 us is electrical noise
  if (dt_us < 30) return;
  _isr_last_cyccnt = now;

  // Clean packet boundary resync after > 3.5 ms idle gap
  if (dt_us > 3500) {
    _isr_bit_count = 0;
    _isr_byte_idx = 0;
    _isr_pkt_corrupt = false;
  } else if (_isr_pkt_corrupt) {
    // Discard remaining edges of a corrupted packet until the next inter-packet gap
    return;
  } else if (_isr_bit_count > 0 && dt_us > 500) {
    // Missing bit inside a byte (> 500 us mid-byte gap)
    _isr_pkt_corrupt = true;
    _isr_bit_count = 0;
    _isr_byte_idx = 0;
    return;
  }

  uint8_t bit = (_data_pio->PIO_PDSR & _data_bit) ? 1 : 0;

  if (_isr_bit_count == 0) {
    if (bit != 0) { // Start bit must be 0
      _isr_pkt_corrupt = true;
      return;
    }
    _isr_cur_byte = 0;
    _isr_parity = 0;
    _isr_bit_count = 1;
  } else if (_isr_bit_count <= 8) {
    if (bit) {
      _isr_cur_byte |= (1 << (_isr_bit_count - 1));
      _isr_parity ^= 1;
    }
    _isr_bit_count++;
  } else if (_isr_bit_count == 9) {
    if ((_isr_parity ^ bit) != 1) { // Odd parity check
      _isr_pkt_corrupt = true;
      _isr_bit_count = 0;
      _isr_byte_idx = 0;
      return;
    }
    _isr_bit_count = 10;
  } else {
    _isr_bit_count = 0;
    if (bit != 1) { // Stop bit must be 1
      _isr_pkt_corrupt = true;
      _isr_byte_idx = 0;
      return;
    }
    if (_isr_byte_idx == 0 && (_isr_cur_byte & 0xC8) != 0x08) {
      // Status byte must have bit 3 == 1 and overflow bits 6..7 == 0
      _isr_pkt_corrupt = true;
      return;
    }
    _isr_pkt[_isr_byte_idx++] = _isr_cur_byte;
    if (_isr_byte_idx == 3) {
      _isr_byte_idx = 0;
      uint8_t st = _isr_pkt[0];
      int16_t dx = (st & 0x10) ? (int16_t)(_isr_pkt[1] | 0xFF00) : (int16_t)_isr_pkt[1];
      int16_t dy = (st & 0x20) ? (int16_t)(_isr_pkt[2] | 0xFF00) : (int16_t)_isr_pkt[2];
      _latest_status = st;
      _accum_dx += dx;
      _accum_dy += dy;
      _has_data = true;
    }
  }
}

bool PS2Mouse::read_stream(int16_t data[]) {
  if (!_has_data) return false;
  noInterrupts();
  data[0] = _latest_status;
  data[1] = _accum_dx;
  data[2] = _accum_dy;
  _accum_dx = 0;
  _accum_dy = 0;
  _has_data = false;
  interrupts();
  return true;
}

bool PS2Mouse::timed_out() const {
  return _timed_out;
}

bool PS2Mouse::wait_clock(int level) {
  uint32_t start = micros();
  while (digitalRead(_clock_pin) != level) {
    if ((uint32_t)(micros() - start) >= _timeout_us) {
      _timed_out = true;
      pull_high(_clock_pin);
      pull_high(_data_pin);
      return false;
    }
  }
  return true;
}

int PS2Mouse::clock_pin() {
  return _clock_pin;
}

int PS2Mouse::data_pin() {
  return _data_pin;
}

void PS2Mouse::initialize() {
  uint32_t prev_timeout = _timeout_us;
  _timeout_us = 500000; // PS/2 reset self-test (BAT) can take up to 500 ms
  _timed_out = false;
  pull_high(_clock_pin);
  pull_high(_data_pin);
  delay(20);
  write(0xff); // Send Reset to the mouse
  read_byte();  // Read ack byte
  delay(20); // Not sure why this needs the delay
  read_byte();  // blank
  read_byte();  // blank
  delay(20); // Not sure why this needs the delay
  if (_mode == REMOTE) {
    set_remote_mode();
  } else {
    enable_data_reporting(); // Tell the mouse to start sending data again
  }
  delayMicroseconds(100);
  _initialized = 1;
  _timeout_us = prev_timeout;
}

void PS2Mouse::set_mode(int data) {
  if (_mode == STREAM) {
    disable_data_reporting(); // Tell the mouse to stop sending data.
  }
  write(data);  // Send Set Mode
  read_byte();  // Read Ack byte
  if (_mode == STREAM) {
    enable_data_reporting(); // Tell the mouse to start sending data again
  }
  if (_initialized) {
    delayMicroseconds(100);
  }
}

void PS2Mouse::set_remote_mode() {
  set_mode(0xf0);
  _mode = REMOTE;
}

void PS2Mouse::set_stream_mode() {
  set_mode(0xea);
  _mode = STREAM;
}

void PS2Mouse::set_sample_rate(int rate) {
  if (_mode == STREAM) {
    disable_data_reporting(); // Tell the mouse to stop sending data.
  }
  write(0xf3); // Tell the mouse we are going to set the sample rate.
  read_byte(); // Read Ack Byte
  write(rate); // Send Set Sample Rate
  read_byte(); // Read ack byte
  if (_mode == STREAM) {
    enable_data_reporting(); // Tell the mouse to start sending data again
  }
  delayMicroseconds(100);
}

void PS2Mouse::set_scaling_2_1() {
  set_mode(0xe7); // Set the scaling to 2:1
}

void PS2Mouse::set_scaling_1_1() {
  set_mode(0xe6); // set the scaling to 1:1
}

// This only effects data reporting in Stream mode.
void PS2Mouse::enable_data_reporting() {
  if (!_enabled) {
    write(0xf4); // Send enable data reporting
    read_byte(); // Read Ack Byte
    _enabled = true;
    _disabled = false;
  }
}

// Disabling data reporting in Stream Mode will make it behave like Remote Mode
void PS2Mouse::disable_data_reporting() {
  if (!_disabled) {
    write(0xf5); // Send disable data reporting
    read_byte(); // Read Ack Byte
    _disabled = true;
    _enabled = false;
  }
}

void PS2Mouse::set_resolution(int resolution) {
  if (_mode == STREAM) {
    enable_data_reporting();
  }
  write(0xe8); // Send Set Resolution
  read_byte(); // Read ack Byte
  write(resolution); // Send resolution setting
  read_byte(); // Read ack Byte
  if (_mode == STREAM) {
    disable_data_reporting();
  }
  delayMicroseconds(100);
}

void PS2Mouse::write(int data) {
  char i;
  char parity = 1;
  _timed_out = false;
  pull_high(_data_pin);
  pull_high(_clock_pin);
  delayMicroseconds(300);
  pull_low(_clock_pin);
  delayMicroseconds(300);
  pull_low(_data_pin);
  delayMicroseconds(10);
  pull_high(_clock_pin); // Start Bit
  if (!wait_clock(LOW)) return; // wait for mouse to take control of clock
  // clock is low, and we are clear to send data
  for (i=0; i < 8; i++) {
    if (data & 0x01) {
      pull_high(_data_pin);
    } else {
      pull_low(_data_pin);
    }
    // wait for clock cycle
    if (!wait_clock(HIGH)) return;
    if (!wait_clock(LOW)) return;
    parity = parity ^ (data & 0x01);
    data = data >> 1;
  }
  // parity
  if (parity) {
    pull_high(_data_pin);
  } else {
    pull_low(_data_pin);
  }
  if (!wait_clock(HIGH)) return;
  if (!wait_clock(LOW)) return;
  pull_high(_data_pin);
  delayMicroseconds(50);
  if (!wait_clock(LOW)) return;
  uint32_t start = micros();
  while ((!digitalRead(_clock_pin)) || (!digitalRead(_data_pin))) {
    if ((uint32_t)(micros() - start) >= _timeout_us) {
      _timed_out = true;
      pull_high(_clock_pin);
      pull_high(_data_pin);
      return;
    }
  } // wait for mouse to switch modes
  pull_low(_clock_pin); // put a hold on the incoming data.
}

int16_t * PS2Mouse::report(int16_t data[]) {
  if (_timed_out) {
    data[0] = 0;
    data[1] = 0;
    data[2] = 0;
    return data;
  }
  // Next slow function called manually since it is extremely slow
//  write(0xeb); // Send Read Data
  read_byte(); // Read Ack Byte
  data[0] = read(); // Status bit
  data[1] = read_movement_x(data[0]); // X Movement Packet
  data[2] = read_movement_y(data[0]); // Y Movement Packet
  if (_timed_out) {
    data[0] = 0;
    data[1] = 0;
    data[2] = 0;
  }
  return data;
}

int PS2Mouse::read() {
  return read_byte();
}

int8_t PS2Mouse::read_byte() {
  if (_timed_out) return 0;
  int8_t data = 0;
  pull_high(_clock_pin);
  pull_high(_data_pin);
  delayMicroseconds(50);
  if (!wait_clock(LOW)) return 0;
  delayMicroseconds(5);  // not sure why.
  if (!wait_clock(HIGH)) return 0; // eat start bit
  for (int i = 0; i < 8; i++) {
    bitWrite(data, i, read_bit());
    if (_timed_out) return 0;
  }
  read_bit(); // Parity Bit
  read_bit(); // Stop bit should be 1
  if (_timed_out) return 0;
  pull_low(_clock_pin);
  return data;
}

int PS2Mouse::read_bit() {
  if (_timed_out) return 0;
  if (!wait_clock(LOW)) return 0;
  int bit = digitalRead(_data_pin);
  if (!wait_clock(HIGH)) return 0;
  return bit;
}

int16_t PS2Mouse::read_movement_x(int status) {
  int16_t x = read();
  if (bitRead(status, 4)) {
    for(int i = 8; i < 16; ++i) {
      x |= (1<<i);
    }
  }
  return x;
}

int16_t PS2Mouse::read_movement_y(int status) {
  int16_t y = read();
  if (bitRead(status, 5)) {
    for(int i = 8; i < 16; ++i) {
      y |= (1<<i);
    }
  }
  return y;
}

void PS2Mouse::pull_low(int pin) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
}

void PS2Mouse::pull_high(int pin) {
  pinMode(pin, INPUT);
  digitalWrite(pin, HIGH);
}
