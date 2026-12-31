#include "Rc116Rx.h"
#include "WBus.h"
#include <string.h>

namespace rx116 {
static uint16_t be16(const uint8_t* p) { return uint16_t(p[0]) << 8 | p[1]; }

void CanRx::expire(uint32_t now) {
  for (auto& s : actros) s.expire(now);
  for (auto& s : controller) s.expire(now);
  status.expire(now); heartbeat.expire(now);
  decivolts.expire(now); pumpTenthsHz.expire(now); pumpRaw16.expire(now);
  flame.expire(now); phase.expire(now);
  if (pending && now - asked >= ReplyMs) { pending = 0; iso.reset(); }
}

Event CanRx::feed(Profile profile, uint32_t id, bool extended, bool rtr,
                  const uint8_t* p, size_t n, uint32_t now) {
  expire(now);
  if (rtr) return Event::Ignored;
  if (profile == Profile::Actros8 || profile == Profile::Actros16) {
    if (!extended || !p || !n || n > 8) return Event::Ignored;
    for (unsigned i = 0; i < 2; ++i) {
      if (id == ActrosIds[i]) {
        actros[i].set(uint16_t(n), now);  // only an ID sighting, no payload interpretation
        return Event::Marker;
      }
    }
    return Event::Ignored;
  }
  if (extended || id > 0x7ff) return Event::Ignored;
  if (profile == Profile::S3B2L && (id == 0x7a0 || id == 0x73c))
    return uds(id, p, n, now);
  if (!p || n != 8) return Event::Ignored;
  if (profile != Profile::Air23 && profile != Profile::D2Pro && profile != Profile::S3B2L)
    return Event::Ignored;
  if (id >= 0x054 && id <= 0x057) {
    controller[id - 0x054].set(p[0], now);
    return Event::Marker;
  }
  if (profile != Profile::D2Pro) {
    if (id == 0x2c4) { status.set(p[0], now); return Event::Marker; }
    if (id == 0x625) { heartbeat.set(p[0], now); return Event::Marker; }
  }
  return Event::Ignored;
}

// S3 B2L only. Observe an external tester, never issue a request or flow control.
// https://github.com/TrooperDuper/espar-airtronic-esphome/blob/main/docs/uds-diagnostics.md
Event CanRx::uds(uint32_t id, const uint8_t* p, size_t n, uint32_t now) {
  if (!p || n != 8) { pending = 0; iso.reset(); return Event::Rejected; }
  if (id == 0x7a0) {
    if (p[0] == 0x30 || p[0] == 0x31) return Event::Ignored; // external CTS / WAIT
    pending = 0;
    assembling = false;
    iso.select(0x73c, false);
    if (p[0] != 3 || p[1] != 0x22 || p[2] != 0xfd) return Event::Ignored;
    switch (p[3]) {
      case 0x04: decivolts.known = false; break;
      case 0x0d: pumpTenthsHz.known = pumpRaw16.known = false; break;
      case 0x0f: flame.known = false; break;
      case 0x10: phase.known = false; break;
      default: return Event::Ignored;
    }
    pending = p[3];
    asked = now;
    return Event::Query;
  }
  if (!pending) return Event::Ignored;
  // Both allowed multi-frame replies have exactly one consecutive frame.
  // Never start over in the middle of a response on the same request.
  const bool first = (p[0] >> 4) == 1;
  const bool expectedLength = (pending == 0x0f && p[1] == 13) || (pending == 0x10 && p[1] == 11);
  const bool validFirst = p[0] == 0x10 && expectedLength && p[2] == 0x62 &&
                          p[3] == 0xfd && p[4] == pending;
  if ((assembling && p[0] != 0x21) || (first && !validFirst)) {
    pending = 0;
    iso.reset();
    return Event::Rejected;
  }
  const auto result = iso.feed(id, false, false, p, n, now);
  if (result == canresearch::Result::Waiting) { assembling = true; return Event::Partial; }
  const uint8_t did = pending;
  pending = 0;
  if (result != canresearch::Result::Complete) return Event::Rejected;
  const auto* msg = iso.data();
  const size_t len = iso.size();
  if (len < 3 || msg[0] != 0x62 || msg[1] != 0xfd || msg[2] != did)
    return Event::Rejected;
  const auto* data = msg + 3;
  if (did == 0x04 && len == 5) decivolts.set(be16(data), now);
  else if (did == 0x0d && len == 4) pumpTenthsHz.set(data[0], now);
  else if (did == 0x0d && len == 5) {
    // The cited B2L measurement is U8. A two-byte variant has no verified unit.
    pumpRaw16.set(be16(data), now);
    return Event::Raw;
  }
  else if (did == 0x0f && len == 13 && data[0] <= 1) flame.set(data[0], now);
  else if (did == 0x10 && len == 11) phase.set(data[1], now);
  else return Event::Rejected;
  return Event::Value;
}

const char* phaseName(uint8_t v) {
  switch (v) {
    case 0x00: return "off";
    case 0xd2: return "fan";
    case 0x04: case 0x0f: case 0x10: return "startup";
    case 0x07: return "pre-glow";
    case 0x08: return "ignition";
    case 0x09: return "ramp-up";
    case 0x14: return "burn phase";
    case 0x28: return "pause";
    case 0x1e: return "cooldown";
    default: return "unknown";
  }
}

// WTT Evo 5, first register group only. Positions include the 0x30 at offset 0.
// https://www.mikrocontroller.net/topic/67006?page=2#6923590
Event parseEvo(const uint8_t* p, size_t n, EvoValues& out) {
  out = {};
  static const uint8_t tags[] = {0x30,0x5f,0x60,0x61,0x0a,0x2a,0x3d,0x2b,0x23,0x0e,0x28};
  static const uint8_t pos[] = {0,1,4,7,10,12,14,17,19,21,24};
  if (!wbus::valid(p, n)) return Event::Rejected;
  const auto* payload = p + 3;
  if (p[0] == 0xf4 && n == 15 && p[2] == 0x50 && !memcmp(payload, tags, sizeof tags))
    return Event::Query;
  if (p[0] != 0x4f || n != 30 || p[2] != 0xd0) return Event::Rejected;
  for (size_t i = 0; i < sizeof tags; ++i)
    if (payload[pos[i]] != tags[i]) return Event::Rejected;
  if (payload[20] > 200) return Event::Rejected;
  out.circulationRaw = payload[20];
  out.millivolts = be16(payload + 22);
  out.state = payload[25];
  return Event::Value;
}

Event EvoStream::feed(uint8_t b, uint32_t now, EvoValues& out) {
  out = {};
  if (now - last > 100) used = 0;
  last = now;
  if (!used && b != 0x4f && b != 0xf4) return Event::Ignored;
  bytes[used++] = b;
  const bool reply = bytes[0] == 0x4f;
  const size_t total = reply ? 30 : 15;
  if ((used == 2 && b != total - 2) || (used == 3 && b != (reply ? 0xd0 : 0x50))
      || (used == 4 && b != 0x30)) {
    used = 0;
    if (b == 0x4f || b == 0xf4) bytes[used++] = b;
    return Event::Ignored;
  }
  if (used < total) return Event::Partial;
  used = 0;
  return parseEvo(bytes, total, out);
}
}
