// BoardPins.h
//
// GPIO assignments for both Capstone boards:
//   Transmitter: ELEGOO ESP-32 38-pin kit board (hand-wired)
//   Receiver   : Waveshare ESP32-S3-Relay-6CH (pins from Waveshare wiki)
//
// These are the single source of truth for pin numbers. If the hardware
// changes, change it here and both sketches follow.
//
// Transmitter: ELEGOO ESP-32 kit (ESP32-WROOM-32, PCB antenna). Target: ESP32
// Dev Module, PSRAM disabled.
// Receiver: ESP32-S3. Target: ESP32S3 Dev Module, USB CDC On Boot enabled,
// flash 16 MB, PSRAM disabled.
#ifndef CAPSTONE_BOARD_PINS_H
#define CAPSTONE_BOARD_PINS_H

#include <stdint.h>

// ===========================================================================
// Transmitter (remote)
// ===========================================================================
namespace tx_pins {

// Hardware: ELEGOO ESP-32 38-pin dev kit (ESP32-WROOM-32, CP2102 USB-C).
// Wiring is hand-built, so pins are chosen here. All inputs use the internal
// pull-up (INPUT_PULLUP), so each switch connects its GPIO to GND.
// Avoided: GPIO6-11 (flash), 0/2/5/12/15 (strapping), 1/3 (USB serial),
// 34-39 (input-only, no internal pull-up), 16/17 (display UART2).
//
// 8-way DIGITAL joystick: four direction switches + two top buttons.
// Idle HIGH, pressed LOW.
constexpr uint8_t kStickUp    = 32;  // JOY_UP
constexpr uint8_t kStickDown  = 33;  // JOY_DOWN
constexpr uint8_t kStickLeft  = 25;  // JOY_LEFT
constexpr uint8_t kStickRight = 26;  // JOY_RIGHT
constexpr uint8_t kTopSoap    = 27;  // JOY_BTN1 -> Soap trigger
constexpr uint8_t kTopArm     = 13;  // JOY_BTN2 -> Arm/enable button

// Indicator outputs. Active HIGH (~3.3 V). Each external LED needs its own
// series resistor (about 330 ohm). Init LOW.
constexpr uint8_t kLed1 = 18;  // EoT 1
constexpr uint8_t kLed2 = 19;  // EoT 2
constexpr uint8_t kLed3 = 21;  // EoT 3
constexpr uint8_t kLed4 = 22;  // EoT 4

// Touchscreen display link (UART2, 3.3 V logic, shared GND). Cross TX/RX.
constexpr uint8_t kDisplayRx = 16;  // kit RX2 <- display TX
constexpr uint8_t kDisplayTx = 17;  // kit TX2 -> display RX
}  // namespace tx_pins

// ===========================================================================
// Receiver (vehicle)
// ===========================================================================
namespace rx_pins {

// Receiver hardware: Waveshare ESP32-S3-Relay-6CH (ESP32-S3-WROOM-1U-N16,
// 16 MB flash, no PSRAM, external antenna). Relay and header GPIOs per the
// Waveshare wiki / header diagram. The relays replaced the custom PCB's
// MOSFET stage.
//
// RELAY OUTPUTS: each GPIO drives one relay through the board's optocoupler
// stage. Active HIGH = relay energized. Init LOW before OUTPUT. The relays are
// rated 10 A 250 VAC / 30 VDC (resistive). Use them only for solenoid valves
// and the coils of the external motor contactors, NOT for the winch motor.
// The winch motor current (tens to hundreds of amps) must go through external
// contactors rated for it. Put a flyback diode across every coil.
// Labels per the vehicle plumbing. Mains water is the main supply valve;
// soap and sprayer are downstream of it.
constexpr uint8_t kSolMainWater = 1;   // CH1, solenoid 1
constexpr uint8_t kSolSoap      = 2;   // CH2, solenoid 2
constexpr uint8_t kSolSprayer   = 41;  // CH3, solenoid 3
constexpr uint8_t kSolAux       = 42;  // CH4, solenoid 4

// Winch/drive motor direction contactors. CH5 and CH6 each switch the 12 V
// coil of one external contactor. These are independent ON/OFF enables, NOT
// dir+PWM.
// SAFETY: the two contactors are mutually exclusive: energizing both at once
// shorts/commands opposing directions. Firmware MUST interlock them.
// Active HIGH. Init LOW. Which physical direction each selects is a config
// point until confirmed on the vehicle.
// GPIO45/46 are ESP32-S3 strapping pins; verify on the bench that CH5/CH6
// stay de-energized through reset and boot.
constexpr uint8_t kMotorC = 45;  // CH5 -> contactor C (direction 1)
constexpr uint8_t kMotorD = 46;  // CH6 -> contactor D (direction 2)

// End-of-Travel microswitches. Four independent NORMALLY CLOSED switches wired
// to the 40-pin Pico header. Each switch connects its GPIO to a header GND pin;
// use the ESP32 internal pull-up (INPUT_PULLUP), so:
//   closed (LOW)  = OK to move
//   open   (HIGH) = at end of travel OR wire/switch fault -> STOP
// No external pull-up or 3.3 V reference is required. The header GPIOs have
// no isolation or ESD protection: add a ~1k series resistor and a small
// capacitor (or TVS) per input at the header for the long vehicle wiring.
constexpr uint8_t kEot1 = 4;  // header GPIO4
constexpr uint8_t kEot2 = 5;  // header GPIO5
constexpr uint8_t kEot3 = 6;  // header GPIO6
constexpr uint8_t kEot4 = 7;  // header GPIO7
// Which travel direction each EoT switch limits. The motor has two directions:
// FORWARD (contactor C) and REVERSE (contactor D). A tripped switch blocks
// ONLY its tagged direction, so the operator can always drive AWAY from a
// limit. CONFIG POINT — confirm on the bench by holding each switch open and
// checking which direction gets inhibited, then correct this table.
//
// Default split: EoT1/EoT2 limit FORWARD, EoT3/EoT4 limit REVERSE.
enum EotLimitDir : uint8_t {
  kLimitsForward = 0,  // tripping this switch blocks FORWARD (contactor C)
  kLimitsReverse = 1,  // tripping this switch blocks REVERSE (contactor D)
};
constexpr EotLimitDir kEotLimits[4] = {
  kLimitsForward,  // kEot1 (GPIO4)
  kLimitsForward,  // kEot2 (GPIO5)
  kLimitsReverse,  // kEot3 (GPIO6)
  kLimitsReverse,  // kEot4 (GPIO7)
};

}  // namespace rx_pins

#endif  // CAPSTONE_BOARD_PINS_H
