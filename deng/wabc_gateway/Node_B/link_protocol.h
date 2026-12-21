#pragma once
#include <Arduino.h>
#include <mbedtls/md.h>
#include "link_key.h"

// W <-> A/B link, protocol version 3.
// The gateway forwards commands and telemetry; axis control and limits live in the nodes.
enum LinkType : uint8_t {
  HELLO = 1,
  LEASE = 2,
  SET_MODE = 3,
  SET_VELOCITY = 4,
  SET_POSITION = 5,
  STOP = 6,
  CLEAR_FAULT = 7,
  SAVE_BOARD = 8,
  SET_PID = 9,
  PROBE = 10,
  REBOOT_DRIVER = 11,
  MOVE_RELATIVE = 12,
  ACK = 100,
  TELEMETRY = 101,
  PROBE_REPLY = 102
};

enum LinkResult : uint8_t {
  LINK_OK = 0,
  LINK_BUSY = 1,
  BAD_STATE = 2,
  UART_FAIL = 3,
  NOT_READY = 4,
  OUT_OF_RANGE = 5,
  EXPIRED = 6,
  BAD_COMMAND = 7,
  DRIVE_LIMIT = 8
};

// arg values for SET_MODE.
enum LinkMode : uint8_t { MODE_VELOCITY = 1, MODE_POSITION = 2 };

// arg values for SET_PID.
enum LinkPidKey : uint8_t { PID_POS = 1, PID_VELOCITY = 2, PID_VELOCITY_I = 3 };

constexpr uint32_t LINK_MAGIC = 0x314D3533;
constexpr uint8_t LINK_VERSION = 3;
constexpr uint8_t F_VALID = 1;
constexpr uint8_t F_ARMED = 2;
constexpr uint8_t F_VEL = 4;
constexpr uint8_t F_POS = 8;
constexpr uint8_t F_CALIBRATED = 16;
constexpr uint8_t F_ENCODER_READY = 32;

constexpr uint8_t RADIO_CHANNEL = 6;
#include "link_config.h"  // local, git-ignored device addresses (see link_config.example.h)

#pragma pack(push, 1)
struct LinkPacket {
  uint32_t magic;
  uint8_t version, type, result, flags;
  uint32_t session, seq;
  uint8_t axis;       // A: 0. B: 0..3 = B0..B3.
  uint8_t arg;        // mode, PID key, or board hint for SAVE_BOARD.
  uint16_t reserved;
  float value;        // target, gain, or diagnostic code for invalid telemetry.
  int32_t state, axisError, motorError, encoderError, controllerError;
  float position, velocity, currentLimit;
  int32_t controlMode, inputMode;
  float iq, iqSetpoint, velocityLimit;
  float posGain, velGain, velIntegratorGain;
  uint32_t positionEpoch;  // changes on node boot or when driver feedback was lost/rebooted
  uint8_t tag[16];
};
#pragma pack(pop)

static_assert(sizeof(LinkPacket) == 108, "Unexpected LinkPacket layout");
static_assert(offsetof(LinkPacket, tag) == 92, "Unexpected signed region");

inline bool linkTag(const LinkPacket &p, uint8_t out[16]) {
  unsigned char digest[32];
  const auto *md = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  if (!md || mbedtls_md_hmac(md, LINK_KEY, sizeof(LINK_KEY),
      reinterpret_cast<const unsigned char *>(&p), offsetof(LinkPacket, tag), digest) != 0) {
    return false;
  }
  memcpy(out, digest, 16);
  return true;
}

inline bool linkSeal(LinkPacket &p) {
  p.magic = LINK_MAGIC;
  p.version = LINK_VERSION;
  return linkTag(p, p.tag);
}

inline bool linkValid(const LinkPacket &p) {
  if (p.magic != LINK_MAGIC || p.version != LINK_VERSION) return false;
  uint8_t tag[16], diff = 0;
  if (!linkTag(p, tag)) return false;
  for (unsigned i = 0; i < sizeof(tag); ++i) diff |= tag[i] ^ p.tag[i];
  return diff == 0;
}

inline bool linkFiniteTelemetry(const LinkPacket &p) {
  return isfinite(p.position) && isfinite(p.velocity) && isfinite(p.currentLimit) &&
         isfinite(p.iq) && isfinite(p.iqSetpoint) && isfinite(p.velocityLimit) &&
         isfinite(p.posGain) && isfinite(p.velGain) && isfinite(p.velIntegratorGain) &&
         isfinite(p.value);
}
