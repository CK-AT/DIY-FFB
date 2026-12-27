#include <Arduino.h>
#include <FastNonAccelStepper.h>
#include <LogOutput.h>
#include <Servo.h>

#include "ModbusClientRTU.h"

#define MAXIMUM_SPEED 2000000

class A6Servo : public Servo {
    public:
        using HomingDirection = Servo::HomingDirection;
        A6Servo(uint8_t pin_step, uint8_t pin_dir, bool dir_inverted, HardwareSerial& serial, unsigned long baud, uint32_t config, int8_t pin_rx,
                int8_t pin_tx, int8_t pin_tx_ena = -1, bool serial_inverted = false);
        bool setup(uint32_t steps_per_mm, uint32_t mm_per_rev, bool autohome = true) override;
        bool setup(uint32_t steps_per_mm, uint32_t mm_per_rev, bool autohome, HomingDirection homing_dir);
        bool home(void);
        bool enable(void);
        bool disable(void);
        void write_trq_limit(float limit_percent);
        bool move_to(float position, bool blocking = false);
        void move_to_slow(float position);
        void set_reversed(bool reversed) {
            _reverse_motion = reversed;
        }
        void set_homing_direction(HomingDirection homing_dir) override {
            _homing_direction = homing_dir;
        }
        // Called from the physics task (config update): only records the value. The
        // Modbus write blocks for milliseconds, so it happens in setup() or in the
        // servo task (periodic_task_func), never in the physics loop.
        bool get_step_drift(int32_t &drift, int32_t &drift_ref, int32_t &max_abs_drift, uint32_t &checks) override {
            drift = _drift;
            drift_ref = _drift_ref;
            max_abs_drift = _drift_max_abs;
            checks = _drift_checks;
            return true;
        }
        // Period = one ADC sample at 1041 SPS (8 MHz clock): the steps of a sample
        // take exactly until the next sample is due.
        void set_continuous_steps(bool on) override {
            if (_stepper_engine) _stepper_engine->set_continuous_mode(on ? 960 : 0);
            if (on != _continuous_steps) {
                _continuous_steps = on;
                _servo_cfg_pending = true;
            }
        }
        void set_cmd_filter(uint16_t tenth_ms) override {
            if (tenth_ms != _cmd_filter_wanted) {
                _cmd_filter_wanted = tenth_ms;
                _servo_cfg_pending = true;
            }
        }
        float get_min_pos(void) {
            return 0.0;
        }
        float get_max_pos(void) {
            return float(abs(_pos_max - _pos_min)) / float(_steps_per_mm);
        }
        void periodic_task_func(void);
        void lock_onto_curr_pos(void);

    private:
        template <typename T>
        Modbus::Error write_hold_register(uint16_t addr, T value) {
            ModbusMessage request;
            if (sizeof(T) < 2) {
                request = ModbusMessage(1, WRITE_HOLD_REGISTER, addr, int16_t(value));
            } else if (sizeof(T) == 2) {
                request = ModbusMessage(1, WRITE_HOLD_REGISTER, addr, value);
            } else {
                uint16_t data[2] = {uint16_t((value >> 16) & 0xFFFF), uint16_t(value & 0xFFFF)};
                request = ModbusMessage(1, WRITE_MULT_REGISTERS, addr, 2, 4, data);
            }
            ModbusMessage response;
            uint8_t retries = 3;
            while (retries) {
                response = _modbus->syncRequest(request, 0U);
                if (response.getError() == Modbus::Error::SUCCESS) return Modbus::Error::SUCCESS;
                retries--;
            }
            LogOutput::printf("A6Servo: write_hold_register(0x%04X) failed after 3 retries!", addr);
            return response.getError();
        }
        template <typename T>
        Modbus::Error read_hold_register(uint16_t addr, T& value) {
            ModbusMessage request;
            if (sizeof(T) <= 2) {
                request = ModbusMessage(1, READ_HOLD_REGISTER, addr, 1);
            } else {
                request = ModbusMessage(1, READ_HOLD_REGISTER, addr, 2);
            }
            ModbusMessage response;
            uint8_t retries = 3;
            while (retries) {
                response = _modbus->syncRequest(request, 0U);
                if (response.getError() == Modbus::Error::SUCCESS) {
                    response.get(3, value);
                    return Modbus::Error::SUCCESS;
                }
                retries--;
            }
            LogOutput::printf("A6Servo: read_hold_register(0x%04X) failed after 3 retries!", addr);
            return response.getError();
        }
        void on_response(ModbusMessage msg, uint32_t token);
        bool move_to(int32_t position, bool blocking = false);
        void move_to_slow(int32_t position);
        void write_min_pos(int32_t counts);
        void write_max_pos(int32_t counts);
        void write_homing_trq_limit(float limit_percent);
        bool check_required_registers(void);
        int32_t read_min_pos(void);
        int32_t read_max_pos(void);
        float get_speed(void);
        void set_speed(float rpm);
        int32_t read_position(void);
        void do_homing(void);
        int32_t get_target_pos();
        int32_t logical_to_counts(float logical_mm) const;
        FastNonAccelStepper* _stepper_engine;
        ModbusClientRTU* _modbus;
        uint32_t _steps_per_mm;
        uint32_t _mm_per_rev;
        int32_t _pos_min = 0;
        int32_t _pos_max = 0;
        float _trq_locked_in = 300.0;
        float _spd_locked_in = 6000.0;
        float _trq_open_loop = 10.0;
        float _spd_open_loop = 200.0;
        // AxisConfig.servo_cmd_filter_01ms (C01.22, 0.1 ms), servo_continuous_steps
        volatile bool _continuous_steps = false;
        volatile uint16_t _cmd_filter_wanted = 0;
        uint16_t _cmd_filter_applied = 0xFFFF;  // unknown until written
        volatile bool _servo_cfg_pending = false;
        void apply_servo_cfg(void);
        // Step drift diagnostic (servo task): our step counter minus the drive's
        // input pulse count U40.12 is constant unless pulses are lost or counted
        // extra. U40.14 (absolute position reference) is compared as well, for
        // reference: it is presumably after the C01.22 filter.
        bool _drift_base_valid = false;
        int32_t _drift_base = 0;
        int32_t _drift_base_ref = 0;
        volatile int32_t _drift = 0;
        volatile int32_t _drift_ref = 0;
        volatile int32_t _drift_max_abs = 0;
        volatile uint32_t _drift_checks = 0;
        int32_t _drift_prev = 0;
        int32_t _drift_logged = 0;
        int64_t _drift_log_time_us = 0;
        void check_step_drift(void);
        uint32_t _stall_logged = 0;
        bool _reverse_motion = false;
        HomingDirection _homing_direction = HomingDirection::Negative;
        uint16_t _last_fault_code = 0;
        static void task_func(void* pv_parameters) {
            A6Servo* servo = (A6Servo*)pv_parameters;
            delay(1000);
            for (;;) {
                servo->periodic_task_func();
                delay(100);
            }
        }
};
