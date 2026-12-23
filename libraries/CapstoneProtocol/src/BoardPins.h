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
// Waveshare wiki / header diagram.
//
// RELAY OUTPUTS: each GPIO drives one relay through the board's optocoupler
// stage. Active HIGH = relay energized. Init LOW before OUTPUT. De-energized
// (all LOW) = every valve closed and both motor relays released.
//
// CHANNEL PLAN (matches docs/review/waveshare_wiring_review.md):
//   CH1  K1 coil  : winch FORWARD relay
//   CH2  K2 coil  : winch REVERSE relay
//   CH3  Main water, switches J1 (main bank + the selected side bank)
//   CH4  Side select: LOW = left/front bank, HIGH = right/back bank. It
//        alternates every few seconds while water flows (kSideOscillate) and
//        is only ever changed while CH3 is off (see Receiver.ino
//        driveSolenoids()).
//   CH5  Soap: its own injector and output to the nozzles (water + soap)
//   CH6  Sprayer: plain-water path to the nozzles. NEVER on with CH5.
//
// MOTOR: K1 and K2 are the two halves of a reversing pair. They are mutually
// exclusive. Energizing both puts +12 V on both motor leads, and dropping
// either one then drives the other way, so the firmware MUST never command
// both (Receiver.ino serviceMotor()). Which physical direction each selects is
// a config point until confirmed on the vehicle.
constexpr uint8_t kMotorC = 1;   // CH1 -> K1 (direction 1, "forward")
constexpr uint8_t kMotorD = 2;   // CH2 -> K2 (direction 2, "reverse")

// VALVES. Labels per the vehicle plumbing. Main water is the main supply;
// soap and sprayer are downstream of it.
constexpr uint8_t kSolMainWater = 41;  // CH3, main + selected side bank
constexpr uint8_t kSolSide      = 42;  // CH4, side selector (HIGH = right/back)
constexpr uint8_t kSolSoap      = 45;  // CH5, soap path (never with CH6)
constexpr uint8_t kSolSprayer   = 46;  // CH6, sprayer bank
// GPIO45/46 are ESP32-S3 strapping pins; verify on the bench that CH5/CH6
// stay de-energized through reset and boot. The motor relays are on GPIO1/2,
// which are not strapping pins.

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
// FORWARD (K1, CH1) and REVERSE (K2, CH2). A tripped switch blocks
// ONLY its tagged direction, so the operator can always drive AWAY from a
// limit. CONFIG POINT — confirm on the bench by holding each switch open and
// checking which direction gets inhibited, then correct this table.
//
// Default split: EoT1/EoT2 limit FORWARD, EoT3/EoT4 limit REVERSE.
enum EotLimitDir : uint8_t {
  kLimitsForward = 0,  // tripping this switch blocks FORWARD (K1)
  kLimitsReverse = 1,  // tripping this switch blocks REVERSE (K2)
};
constexpr EotLimitDir kEotLimits[4] = {
  kLimitsForward,  // kEot1 (GPIO4)
  kLimitsForward,  // kEot2 (GPIO5)
  kLimitsReverse,  // kEot3 (GPIO6)
  kLimitsReverse,  // kEot4 (GPIO7)
};

}  // namespace rx_pins

#endif  // CAPSTONE_BOARD_PINS_H
