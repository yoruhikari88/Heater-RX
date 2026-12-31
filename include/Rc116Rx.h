#pragma once
#include "CanResearch.h"

namespace rx116 {
enum class Profile : uint8_t { Actros8, Actros16, Air23, D2Pro, S3B2L, Evo5, Count };
constexpr uint32_t ActrosIds[] = {0x10209C40u, 0x18400107u};
constexpr uint32_t FreshMs = 10000;
constexpr uint32_t ReplyMs = 1000;

struct Sample {
  bool known = false;
  uint16_t value = 0;
  uint32_t time = 0;
  void set(uint16_t v, uint32_t now) { known = true; value = v; time = now; }
  void expire(uint32_t now) { if (known && now - time >= FreshMs) known = false; }
};

enum class Event : uint8_t { Ignored, Marker, Query, Partial, Value, Raw, Rejected };
struct CanRx {
  Sample actros[2], controller[4], status, heartbeat;
  Sample decivolts, pumpTenthsHz, pumpRaw16, flame, phase;
  void expire(uint32_t now);
  Event feed(Profile profile, uint32_t id, bool extended, bool rtr,
             const uint8_t* bytes, size_t dlc, uint32_t now);
private:
  canresearch::IsoRx iso;
  uint8_t pending = 0;
  bool assembling = false;
  uint32_t asked = 0;
  Event uds(uint32_t id, const uint8_t* p, size_t n, uint32_t now);
};
const char* phaseName(uint8_t code);

struct EvoValues {
  uint16_t millivolts = 0;
  uint8_t circulationRaw = 0, state = 0;
};
Event parseEvo(const uint8_t* p, size_t n, EvoValues& out);
class EvoStream {
  uint8_t bytes[30]{};
  size_t used = 0;
  uint32_t last = 0;
public:
  Event feed(uint8_t b, uint32_t now, EvoValues& out);
};
}
