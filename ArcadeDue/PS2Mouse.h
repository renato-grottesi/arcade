#ifndef PS2Mouse_h

#define PS2Mouse_h
#include <Arduino.h>
#define REMOTE 1
#define STREAM 2

class PS2Mouse
{
  private:
    int _clock_pin;
    int _data_pin;
    int _mode;
    int _initialized;
    int _enabled;
    int _disabled;
    bool _timed_out;
    uint32_t _timeout_us;
    Pio* _clk_pio;
    uint32_t _clk_bit;
    Pio* _data_pio;
    uint32_t _data_bit;
    volatile uint8_t _isr_bit_count;
    volatile uint8_t _isr_cur_byte;
    volatile uint8_t _isr_parity;
    volatile uint8_t _isr_pkt[3];
    volatile uint8_t _isr_byte_idx;
    volatile uint32_t _isr_last_cyccnt;
    volatile bool _isr_pkt_corrupt;
    volatile int16_t _accum_dx;
    volatile int16_t _accum_dy;
    volatile uint8_t _latest_status;
    volatile bool _has_data;
    static PS2Mouse* _isrInstance;
    static void _isrThunk();
    void handle_clock_falling();
    bool wait_clock(int level);
    int8_t read_byte();
    int read_bit();
    int16_t read_movement_x(int);
    int16_t read_movement_y(int);
    void pull_high(int);
    void pull_low(int);
    void set_mode(int);
  public:
    PS2Mouse(int, int, int mode = REMOTE);
    void initialize();
    int clock_pin();
    int data_pin();
    int read();
    int16_t* report(int16_t data[]);
    void write(int);
    void enable_data_reporting();
    void disable_data_reporting();
    void set_remote_mode();
    void set_stream_mode();
    void set_resolution(int);
    void set_scaling_2_1();
    void set_scaling_1_1();
    void set_sample_rate(int);
    void start_stream();
    bool read_stream(int16_t data[]);
    bool timed_out() const;
};

#endif
