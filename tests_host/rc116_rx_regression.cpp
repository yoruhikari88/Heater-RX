#include "Rc116Rx.h"
#include "WBus.h"
#include "McpListen.h"
#include <cstdio>
#include <cstring>
#include <initializer_list>
using namespace rx116;
static unsigned total, passed;
static void check(bool valid, const char* text) {
  ++total;
  if (valid) ++passed;
  std::printf("%s %s\n", valid ? "PASS" : "FAIL", text);
}

static void canProfiles() {
  CanRx c;
  uint8_t bytes[8] = {9, 0x20};
  auto receive = [&](Profile mode, uint32_t id, bool ext, bool rtr, size_t n) {
    return c.feed(mode, id, ext, rtr, bytes, n, 1);
  };
  mcp::Timing t;
  check(mcp::timing(8000000,125000,t) && mcp::timing(16000000,125000,t), "MCP2515 8/16 MHz, 125 kbit/s");
  auto a = Profile::Actros8;
  check(receive(a,0x10209c40,false,false,8)==Event::Ignored &&
        receive(a,0x10209c40,true,true,8)==Event::Ignored &&
        receive(a,0x10209c40,true,false,9)==Event::Ignored &&
        receive(a,0x1020dc40,true,false,8)==Event::Ignored, "Actros ignores STD/RTR/bad DLC/legacy DC40");
  check(receive(a,0x10209c40,true,false,8)==Event::Marker && c.actros[0].known && !c.actros[1].known,
        "only first EXT marker");
  check(receive(a,0x18400107,true,false,8)==Event::Marker && c.actros[1].known && !c.flame.known,
        "both EXT markers, no flame claim");
  c.expire(1+FreshMs);
  check(!c.actros[0].known && !c.actros[1].known, "Actros markers expire");
  check(receive(Profile::Actros16,0x18400107,true,false,8)==Event::Marker, "second MCP clock profile");
  c = CanRx{};
  for (uint32_t id = 0x54; id <= 0x57; ++id) receive(Profile::D2Pro,id,false,false,8);
  check(c.controller[0].known && c.controller[1].known && c.controller[2].known &&
        c.controller[3].known && !c.flame.known, "D2 controller traffic only");
  check(receive(Profile::D2Pro,0x2c4,false,false,8)==Event::Ignored &&
        receive(Profile::D2Pro,0x54,true,false,8)==Event::Ignored &&
        receive(Profile::D2Pro,0x57,false,true,8)==Event::Ignored, "D2 ID and frame filters");
  check(receive(Profile::Air23,0x2c4,false,false,8)==Event::Marker &&
        receive(Profile::Air23,0x625,false,false,8)==Event::Marker && !c.flame.known,
        "cyclic status / heartbeat cannot set flame");
}

static void uds() {
  CanRx c;
  uint32_t now = 100;
  auto request = [&](uint8_t did) {
    const uint8_t p[] = {3,0x22,0xfd,did,0xaa,0xaa,0xaa,0xaa};
    return c.feed(Profile::S3B2L,0x7a0,false,false,p,8,now++);
  };
  auto reply = [&](const uint8_t* p) {
    return c.feed(Profile::S3B2L,0x73c,false,false,p,8,now++);
  };
  const uint8_t volt[] = {5,0x62,0xfd,4,0,0x85,0xfe,0xab};
  const uint8_t pump[] = {4,0x62,0xfd,0xd,40,0xff,0xff,0xff};
  const uint8_t alt[] = {5,0x62,0xfd,0xd,1,2,0,0};
  check(reply(volt)==Event::Ignored && !c.decivolts.known, "unpaired response ignored");
  check(request(4)==Event::Query && reply(volt)==Event::Value && c.decivolts.value==133,
        "FD04 BE16 13.3 V, ignore residual bytes");
  check(reply(volt)==Event::Ignored, "one reply per observed request");
  request(4);
  check(reply(pump)==Event::Rejected && !c.decivolts.known && !c.pumpTenthsHz.known, "wrong DID rejected");
  request(0xd);
  check(reply(pump)==Event::Value && c.pumpTenthsHz.value==40, "FD0D U8 4.0 Hz");
  request(0xd);
  check(reply(alt)==Event::Raw && c.pumpRaw16.value==258 && !c.pumpTenthsHz.known, "FD0D BE16 raw only");
  const uint8_t fc[] = {0x30,0,20,0xaa,0xaa,0xaa,0xaa,0xaa};
  uint8_t ff[] = {0x10,13,0x62,0xfd,0x0f,1,2,0x75};
  uint8_t cf[] = {0x21,0x30,0x75,0x30,0x7f,0xfc,0x7f,0xfc};
  request(15);
  check(reply(ff)==Event::Partial && !c.flame.known, "first frame alone insufficient");
  c.feed(Profile::S3B2L,0x7a0,false,false,fc,8,now++);
  check(reply(cf)==Event::Value && c.flame.known && c.flame.value==1, "FD0F complete 10-byte data, flame detected");
  request(15); ff[5]=0; reply(ff);
  check(reply(cf)==Event::Value && c.flame.known && !c.flame.value, "FD0F explicit zero distinct from unknown");
  request(15); ff[5]=2; reply(ff);
  check(reply(cf)==Event::Rejected && !c.flame.known, "invalid flame flag");
  request(15); ff[5]=1; reply(ff); cf[0]=0x22;
  check(reply(cf)==Event::Rejected && !c.flame.known, "ISO-TP sequence error");
  request(15); reply(ff); cf[0]=0x21; now+=ReplyMs;
  check(reply(cf)==Event::Ignored && !c.flame.known, "late consecutive frame");
  request(15); reply(ff);
  check(reply(ff)==Event::Rejected && reply(cf)==Event::Ignored && !c.flame.known, "duplicate first frame");
  request(15); ff[1]=12;
  check(reply(ff)==Event::Rejected && reply(cf)==Event::Ignored && !c.flame.known, "wrong ISO-TP length");
  request(15); ff[1]=13; reply(ff); request(4);
  check(reply(cf)==Event::Rejected && !c.flame.known, "new request cancels partial reply");
  request(15);
  check(c.feed(Profile::S3B2L,0x73d,false,false,ff,8,now)==Event::Ignored &&
        reply(cf)==Event::Rejected && !c.flame.known, "different response address cannot supply first frame");
  const uint8_t phase[] = {0x10,11,0x62,0xfd,0x10,1,0x14,0};
  request(16); reply(phase);
  check(reply(cf)==Event::Value && c.phase.known && c.phase.value==0x14 && !c.flame.known,
        "FD10 byte 1 independent of flame");
  check(!std::strcmp(phaseName(0x28),"pause") && !std::strcmp(phaseName(0xff),"unknown"), "phase mapping");
  const uint8_t ack[] = {3,0x62,0xfd,15,1,1,1,1};
  const uint8_t nrc[] = {3,0x7f,0x22,0x31,1,1,1,1};
  request(15);
  check(reply(ack)==Event::Rejected && !c.flame.known, "ACK has no flame value");
  request(15);
  check(reply(nrc)==Event::Rejected && !c.flame.known, "negative reply rejected");
  request(4);
  check(c.feed(Profile::S3B2L,0x73c,true,false,volt,8,now)==Event::Ignored &&
        c.feed(Profile::S3B2L,0x73c,false,true,volt,8,now)==Event::Ignored &&
        c.feed(Profile::S3B2L,0x73c,false,false,volt,7,now)==Event::Rejected && !c.decivolts.known,
        "UDS format, RTR and DLC checks");
  check(c.feed(Profile::Air23,0x73c,false,false,volt,8,now)==Event::Ignored &&
        c.feed(Profile::D2Pro,0x73c,false,false,volt,8,now)==Event::Ignored, "S3 decoding restricted to B2L profile");
  now=0xfffffffeu;
  request(15); reply(ff); reply(cf);
  check(c.flame.known && c.flame.value==1, "millis rollover");
  c.expire(now+FreshMs);
  check(!c.flame.known && !c.phase.known && !c.pumpRaw16.known, "stale values invalidated");
}

static void evo() {
  uint8_t r[] = {0x4F,0x1C,0xD0,0x30,0x5F,0x00,0x63,0x60,0x00,0x62,0x61,0x00,0x01,0x0A,0x0D,
                 0x2A,0x00,0x3D,0x03,0x20,0x2B,0x00,0x23,0x36,0x0E,0x34,0x9E,0x28,0x99,0xF5};
  const uint8_t q[] = {0xF4,0x0D,0x50,0x30,0x5F,0x60,0x61,0x0A,0x2A,0x3D,0x2B,0x23,0x0E,0x28,0xF4};
  EvoValues v;
  check(parseEvo(q,sizeof q,v)==Event::Query && !v.millivolts, "WTT request is not a measurement");
  check(parseEvo(r,sizeof r,v)==Event::Value && v.millivolts==13470 && v.circulationRaw==54 && v.state==0x99,
        "Evo 5 sample 13470 mV, circulation 54/200, state 0x99");
  check(parseEvo(r,29,v)==Event::Rejected && !v.millivolts, "truncated Evo");
  r[29]^=1;
  check(parseEvo(r,30,v)==Event::Rejected, "bad XOR");
  r[29]^=1;
  bool reject = true;
  for (int i : {0,1,2,3,4,7,10,13,15,17,20,22,24,27}) {
    r[i]^=1; r[29]^=1;
    reject = reject && parseEvo(r,30,v)==Event::Rejected;
    r[i]^=1; r[29]^=1;
  }
  check(reject, "address, length, command, group and all tags checked despite valid XOR");
  EvoStream s;
  unsigned t=0, values=0, queries=0;
  for (auto b : q) { t+=5; queries+=s.feed(b,t,v)==Event::Query; }
  for (auto b : r) { t+=5; values+=s.feed(b,t,v)==Event::Value; }
  check(queries==1 && values==1 && v.state==0x99, "stream with request and reply");
  for (unsigned i=0;i<30;++i) { t+=i==12 ? 101 : 5; values+=s.feed(r[i],t,v)==Event::Value; }
  check(values==1, "gap resets partial frame");
  r[23]=201; r[29]=wbus::checksum(r,29);
  check(parseEvo(r,30,v)==Event::Rejected, "out-of-range circulation value");
}
int main() {
  canProfiles(); uds(); evo();
  std::printf("%u/%u PASS\n", passed,total);
  return passed==total ? 0 : 1;
}
