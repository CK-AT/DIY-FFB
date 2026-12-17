#pragma once
#include "Arduino.h"
// #include <ADS1256.h>

/********************************************************************/
/*                      Select the PCB      */
/********************************************************************/
// Only PCB 13 (CK-AT HW V1.0) is supported; the PCB 1-12 pin blocks were
// removed 2026-12 together with their build envs. Set via platformio.ini.
#if !defined(PCB_VERSION) || PCB_VERSION != 13
    #error "Unsupported PCB_VERSION: only PCB 13 is supported"
#endif

/********************************************************************/
/*                      Other defines       */
/********************************************************************/

// target cycle time for pedal update task, to get constant cycle times, required for FIR filtering
#define DAP_MICROSECONDS_PER_SECOND 1000000

static const uint32_t STEPS_PER_MOTOR_REVOLUTION = 6400;

// 15kHz
// #define ADC_SAMPLE_RATE ADS1256_DRATE_15000SPS
// #define PUT_TARGET_CYCLE_TIME_IN_US DAP_MICROSECONDS_PER_SECOND / 15000

// 7.5kHz
// #define ADC_SAMPLE_RATE ADS1256_DRATE_7500SPS
// #define PUT_TARGET_CYCLE_TIME_IN_US DAP_MICROSECONDS_PER_SECOND / 7500

// 3.75kHz
// #define ADC_SAMPLE_RATE ADS1256_DRATE_3750SPS
// #define PUT_TARGET_CYCLE_TIME_IN_US DAP_MICROSECONDS_PER_SECOND / 3750

// 2.0kHz
// #define ADC_SAMPLE_RATE ADS1256_DRATE_2000SPS
// #define PUT_TARGET_CYCLE_TIME_IN_US DAP_MICROSECONDS_PER_SECOND / 2000

// 1.0kHz
#define ADC_SAMPLE_RATE ADS1256_DRATE_1000SPS
#define PUT_TARGET_CYCLE_TIME_IN_US DAP_MICROSECONDS_PER_SECOND / 1000

/********************************************************************/
/*                      Loadcell defines                            */
/********************************************************************/
#define LOADCELL_WEIGHT_RATING_KG 200.0
#define LOADCELL_EXCITATION_V 2.5
#define LOADCELL_SENSITIVITY_MV_V 2.0

/********************************************************************/
/*                      Motor defines                            */
/********************************************************************/
// #define MOTOR_INVERT_MOTOR_DIR false

/********************************************************************/
/*                      PIN defines                                 */
/********************************************************************/
// For CK-AT HW V1.0 (ESP32 S3, A6 series servo drive)
// flash instructions, see https://hutscape.com/tutorials/hello-arduino-esp32s3
// 1. USB CDC On Boot Enabled
#if PCB_VERSION == 13
    // ADC defines
    #define PIN_DRDY 4  // 19// 19 --> DRDY
    #define PIN_SCK 1   // 16 // 16 -->SCLK
    #define PIN_MISO 2  // 18 --> DOUT
    #define PIN_MOSI 3  // 17 --> DIN
    #define PIN_CS 5    // 21 // 21 --> CS

    // stepper pins
    #define dirPinStepper 6   // 22
    #define stepPinStepper 7  // 23

    // A6 series servo drive is used
    #define A6SERVO

    // analog output pin
    // #define D_O 25
    // MCP4725 SDA SCL
    //  #define MCP_SDA 5
    //  #define MCP_SCL 4

    // endstop pins
    // #define minPin 12
    // #define maxPin 13

    // Pedal assignment pin
    #define PEDAL_ASSIGNMENT
    #define CFG1 48
    #define CFG2 47
    #define CFG3 21
    #define CFG4 15

    // #define EMERGENCY_BUTTON
    // #define ShutdownPin 6
    // level shifter is present on this PCB design
    #define SENSORLESS_HOMING true
    #define ISV57_TXPIN 16  // 27 //17
    #define ISV57_RXPIN 18  // 26 // 16
    #define ISV57_DEPIN 17  // 26 // 16

    // #define Using_analog_output_ESP32_S3
    //  #define ESPNOW_Enable
    //  #define ESPNow_S3
    // #define BLUETOOTH_GAMEPAD
    // #define USB_JOYSTICK

    // CAN bus
    #define HAS_CAN
    #define CAN_TX 34
    #define CAN_RX 33

    // Grip SPI (74HC165 shift registers, second SPI bus)
    #define HAS_GRIP_SPI
    #define GRIP_CS   8
    #define GRIP_SCK  9
    #define GRIP_MISO 10
    #define GRIP_BYTES 3  // 3x 74HC165 = 24 bits

    // RGB LED
    #define RGB_LED 38
    #define NUM_LEDS 1

    #define SERIAL_COOMUNICATION_TASK_DELAY_IN_MS 1
// #define ESPNow_Pairing_function
// #define Pairing_GPIO 0
//  #define PRINT_TASK_FREE_STACKSIZE_IN_WORDS
#endif
