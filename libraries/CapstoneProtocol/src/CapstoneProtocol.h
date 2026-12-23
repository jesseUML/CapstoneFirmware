// CapstoneProtocol.h
//
// Shared wire protocol for the car wash transmitter (remote), receiver
// (vehicle) and touchscreen boards.
//
// Design rules:
//   - Explicit byte serialization only. We never memcpy a raw struct onto the
//     wire: struct padding/alignment/endianness differ across toolchains and
//     would silently corrupt data. pack()/unpack() define the exact bytes.
//   - Fixed-size payloads, well under the 250-byte ESP-NOW limit.
//   - Every packet is validated (magic, version, type, length, CRC) before any
//     field is trusted.
//   - No dynamic allocation, no blocking calls. Safe to call from an ESP-NOW
//     receive callback context.
//
// Four message types are defined. Two travel over ESP-NOW:
//   CommandPacket  : transmitter -> receiver  (digital stick dirs + buttons)
//   FeedbackPacket : receiver   -> transmitter (EoT + output state)
// Two travel over the touchscreen UART (same framing, byte stream):
//   DisplayInputPacket  : touchscreen -> transmitter (held inputs, heartbeat)
//   DisplayStatusPacket : transmitter -> touchscreen (EoT, outputs, armed)
//
// Input model: an 8-way DIGITAL stick (4 switches: U/D/L/R; diagonals are two
// adjacent switches) plus two top buttons (Soap trigger, Arm/enable). There
// are no analog axes. The raw switch state is sent on the wire; the receiver
// applies the motion rule (any UP = forward, any DOWN = reverse).

#ifndef CAPSTONE_PROTOCOL_H
#define CAPSTONE_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>

namespace capstone {

// ---------------------------------------------------------------------------
// Protocol constants
// ---------------------------------------------------------------------------

// 'C','W' = Car Wash. Rejects stray/foreign ESP-NOW traffic quickly.
static const uint16_t kMagic = 0x4357;

// Bump whenever the wire layout changes in an incompatible way.
// v2: switched from analog axes to digital stick direction bits + revised
//     button/status model.
// v3: Main Water and Sprayer button bits, touchscreen UART messages.
static const uint8_t kProtocolVersion = 3;

enum MessageType : uint8_t {
  kMsgCommand  = 0x01,  // transmitter -> receiver
  kMsgFeedback = 0x02,  // receiver   -> transmitter
  kMsgDisplayInput  = 0x10,  // touchscreen -> transmitter (UART)
  kMsgDisplayStatus = 0x11,  // transmitter -> touchscreen (UART)
};

// Raw digital-stick direction bits for CommandPacket.dirs (set = switch
// pressed). The 8 directions are combinations: N=UP, NE=UP+RIGHT, E=RIGHT,
// SE=DOWN+RIGHT, S=DOWN, SW=DOWN+LEFT, W=LEFT, NW=UP+LEFT.
// Motion rule (applied on the receiver): any UP => forward, any DOWN =>
// reverse, both or neither => stop. LEFT/RIGHT are unused for now.
enum DirBit : uint8_t {
  kDirUp    = 0,  // stick UP    switch
  kDirDown  = 1,  // stick DOWN  switch
  kDirLeft  = 2,  // stick LEFT  switch (currently unused)
  kDirRight = 3,  // stick RIGHT switch (currently unused)
};

// Button bit positions for CommandPacket.buttons and
// DisplayInputPacket.buttons (set = pressed / requested).
enum ButtonBit : uint8_t {
  kBtnSoap = 0,  // top trigger or touchscreen -> Soap solenoid on the receiver
  kBtnArm  = 1,  // top button or touchscreen -> arm toggle (on the transmitter).
                 // Not a solenoid and not forwarded to the receiver.
  kBtnMainWater = 2,  // touchscreen only -> Main Water solenoid
  kBtnSprayer   = 3,  // touchscreen only -> Sprayer solenoid
};

// Transmitter status flags for CommandPacket.status.
enum TxStatusBit : uint8_t {
  kTxArmed = 0,  // operator has armed the remote; required before any motion
};

// Status bits for DisplayStatusPacket.status (transmitter -> touchscreen).
enum DisplayStatusBit : uint8_t {
  kDispArmed  = 0,  // remote is armed
  kDispLinkOk = 1,  // fresh feedback from the receiver
};

// End-of-Travel state bits for FeedbackPacket.eot_state.
// Four independent normally-closed microswitches. A set bit means "tripped":
// at end of travel OR a broken wire / failed switch / unplugged connector
// (all read as open).
enum EotBit : uint8_t {
  kEot1 = 0,  // receiver header GPIO4
  kEot2 = 1,  // receiver header GPIO5
  kEot3 = 2,  // receiver header GPIO6
  kEot4 = 3,  // receiver header GPIO7
};

// Receiver output status bits for FeedbackPacket.output_state.
enum OutputBit : uint8_t {
  kOutMainWater = 0,  // relay CH3 energized: main water + the selected side bank
  kOutSoap      = 1,  // relay CH5 energized: soap path (water + soap, never with the sprayer)
  kOutSprayer   = 2,  // relay CH6 energized: sprayer bank
  kOutSideRight = 3,  // relay CH4 energized: right/back bank selected (0 = left/front).
                      // The receiver alternates this itself while water flows.
  kOutMotorActive = 4, // motor currently being driven
  kOutMotorInhibited = 5, // requested motion blocked (EoT limit or stale heartbeat)
};

// ---------------------------------------------------------------------------
// Logical packet structures (host-side representation, NOT the wire layout)
// ---------------------------------------------------------------------------

// Transmitter -> receiver.
struct CommandPacket {
  uint16_t seq;      // sequence number, wraps at 65535 -> 0
  uint8_t  dirs;     // DirBit mask (raw stick switch state)
  uint8_t  buttons;  // ButtonBit mask (top buttons)
  uint8_t  status;   // TxStatusBit mask
};

// Receiver -> transmitter.
struct FeedbackPacket {
  uint16_t seq;          // echoes the last command seq the receiver acted on
  uint8_t  eot_state;    // EotBit mask (bit set = tripped / at end of travel)
  uint8_t  output_state; // OutputBit mask
};

// Touchscreen -> transmitter (UART). Carries the CURRENT held state, sent
// repeatedly (about every 50 ms). The transmitter treats a silent display as
// all-zero, so a held input stops if the display stops talking.
// dirs uses DirBit; buttons uses ButtonBit (Soap, Arm, MainWater, Sprayer).
struct DisplayInputPacket {
  uint16_t seq;
  uint8_t  dirs;
  uint8_t  buttons;
};

// Transmitter -> touchscreen (UART). Mirrors what the display should show.
struct DisplayStatusPacket {
  uint8_t eot_state;     // EotBit mask
  uint8_t output_state;  // OutputBit mask
  uint8_t status;        // DisplayStatusBit mask
};

// ---------------------------------------------------------------------------
// Wire sizes
// ---------------------------------------------------------------------------
//
// Frame = header + body + CRC16.
// Header: magic(2) version(1) type(1) length(1)  = 5 bytes
// CRC   : crc16(2)                                = 2 bytes
// Body  : type-specific
//
//   Command body : seq(2) dirs(1) buttons(1) status(1) = 5 bytes
//   Feedback body: seq(2) eot_state(1) output_state(1) = 4 bytes
//   DisplayInput body : seq(2) dirs(1) buttons(1)      = 4 bytes
//   DisplayStatus body: eot(1) output(1) status(1)     = 3 bytes

static const size_t kHeaderSize = 5;
static const size_t kCrcSize    = 2;

static const size_t kCommandBodySize  = 5;
static const size_t kFeedbackBodySize = 4;
static const size_t kDisplayInputBodySize  = 4;
static const size_t kDisplayStatusBodySize = 3;

static const size_t kCommandFrameSize  = kHeaderSize + kCommandBodySize  + kCrcSize; // 12
static const size_t kFeedbackFrameSize = kHeaderSize + kFeedbackBodySize + kCrcSize; // 11
static const size_t kDisplayInputFrameSize =
    kHeaderSize + kDisplayInputBodySize + kCrcSize;   // 11
static const size_t kDisplayStatusFrameSize =
    kHeaderSize + kDisplayStatusBodySize + kCrcSize;  // 10

// Largest frame any side needs to buffer.
static const size_t kMaxFrameSize = kCommandFrameSize; // 12

// ---------------------------------------------------------------------------
// Packing / unpacking
// ---------------------------------------------------------------------------
//
// All multi-byte fields are little-endian on the wire.
// pack* returns the number of bytes written (0 on failure).
// unpack* returns true only if the buffer is a valid, CRC-checked frame of the
// expected type.

size_t packCommand(const CommandPacket& in, uint8_t* out, size_t out_cap);
bool   unpackCommand(const uint8_t* in, size_t in_len, CommandPacket& out);

size_t packFeedback(const FeedbackPacket& in, uint8_t* out, size_t out_cap);
bool   unpackFeedback(const uint8_t* in, size_t in_len, FeedbackPacket& out);

size_t packDisplayInput(const DisplayInputPacket& in, uint8_t* out, size_t out_cap);
bool   unpackDisplayInput(const uint8_t* in, size_t in_len, DisplayInputPacket& out);

size_t packDisplayStatus(const DisplayStatusPacket& in, uint8_t* out, size_t out_cap);
bool   unpackDisplayStatus(const uint8_t* in, size_t in_len, DisplayStatusPacket& out);

// Byte-stream frame extractor for the UART link. Feed it one received byte at
// a time. It resynchronizes on the magic bytes after noise or a partial frame
// and returns true only when a complete, CRC-valid frame is available. The
// frame is then readable via frame()/length() until the next push() call.
// No dynamic allocation; never blocks.
class FrameStream {
 public:
  bool push(uint8_t byte);
  const uint8_t* frame() const { return buf_; }
  size_t length() const { return frameLen_; }

 private:
  uint8_t buf_[kMaxFrameSize];
  size_t  n_ = 0;
  size_t  frameLen_ = 0;  // nonzero while a returned frame is still buffered
  void drop(size_t count);
};

// Returns the message type byte of a frame without fully validating it, or 0
// if the buffer is too short / magic mismatch. Lets a receiver route a frame
// before unpacking.
uint8_t peekType(const uint8_t* in, size_t in_len);

// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF). Shared by both sides.
uint16_t crc16(const uint8_t* data, size_t len);

// Sequence-number helper: true if `candidate` is newer than `last`, accounting
// for uint16_t wraparound. Used to drop duplicate/out-of-order packets.
bool seqIsNewer(uint16_t candidate, uint16_t last);

}  // namespace capstone

#endif  // CAPSTONE_PROTOCOL_H
