#ifdef HEATER_RC116_RX
#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_ST7789.h>
#include <driver/twai.h>
#include "BoardPins.h"
#include "ButtonInput.h"
#include "ConsoleLine.h"
#include "FirmwareVersion.h"
#include "McpListen.h"
#include "Rc116Rx.h"
#include <cstdarg>
#include <cstring>

namespace {
using namespace board;
using namespace rx116;
static_assert(WBusRx == 35 && WBusTx == 27 && McpCs == 14, "RC116 RX35 pinout");
constexpr unsigned count = unsigned(Profile::Count);
const char* const names[count] = {
  "Actros MP2/MP3  CAN2 125  8 MHz", "Actros MP2/MP3  CAN2 125 16 MHz",
  "Airtronic 2/3   CAN1 500", "D2 24V EasyStart Pro  CAN1 500",
  "S3 B2L  UDS     CAN1 500", "Evo 5   W-Bus   RX35 2400 8E1"
};
const char* const commands[count] = {"ACT8","ACT16","AIR","D2","S3","EVO"};
unsigned selected = 0;
Profile active = Profile::Count;
CanRx canRx;
EvoStream stream;
EvoValues evo;
Sample evoState;
uint32_t seen, hits, errors, lastDraw;
bool loss, redraw = true;
const char* fault = nullptr;

class McpSpi : public mcp::IO {
 public:
  void select(bool on) override {
    if (on) SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
    digitalWrite(McpCs, on ? LOW : HIGH);
    if (!on) SPI.endTransaction();
  }
  uint8_t transfer(uint8_t b) override { return SPI.transfer(b); }
  void wait(unsigned ms) override { delay(ms); }
} spi;
mcp::Listen mcpRx(spi);
bool actros() { return active==Profile::Actros8 || active==Profile::Actros16; }

void closeRx() {
  if (actros()) {
    if (!mcpRx.end()) fault = "MCP2515: error exit";
  } else if (active == Profile::Evo5) {
    Serial2.end();
    pinMode(WBusTx,INPUT);
  } else if (active != Profile::Count) {
    if (twai_stop()!=ESP_OK || twai_driver_uninstall()!=ESP_OK) fault = "TWAI: error exit";
    pinMode(Can1Tx,INPUT);
  }
  active = Profile::Count;
  redraw = true;
}

bool listenTwai() {
  twai_general_config_t general = TWAI_GENERAL_CONFIG_DEFAULT(
      gpio_num_t(Can1Tx), gpio_num_t(Can1Rx), TWAI_MODE_LISTEN_ONLY);
  general.tx_queue_len = 0;
  general.rx_queue_len = 128;
  const twai_timing_config_t timing = TWAI_TIMING_CONFIG_500KBITS();
  const twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  const auto installed = twai_driver_install(&general,&timing,&filter);
  pinMode(Can1Tx,INPUT);
  if (installed != ESP_OK) return false;
  if (twai_start()==ESP_OK) return true;
  twai_driver_uninstall();
  return false;
}

void openRx(unsigned index) {
  fault = nullptr;
  closeRx();
  if (fault) return;
  selected = index;
  canRx = CanRx{};
  stream = EvoStream{};
  evoState = Sample{};
  seen = hits = errors = 0;
  loss = false;
  const auto mode = Profile(index);
  if (mode == Profile::Actros8 || mode == Profile::Actros16) {
    const uint32_t crystal = mode == Profile::Actros8 ? 8000000 : 16000000;
    if (!mcpRx.begin(crystal,125000,mcp::Mode::Passive)) fault = "MCP2515: no RX";
  } else if (mode == Profile::Evo5) {
    Serial2.setRxBufferSize(512);
    Serial2.begin(2400,SERIAL_8E1,WBusRx,-1);
    if (!Serial2) fault = "UART2: error";
  } else if (!listenTwai()) fault = "TWAI: error";
  if (!fault) active = mode;
  Serial.printf("[RX ONLY] %s\n", fault ? fault : names[selected]);
}

void recordFrame(uint32_t id, bool ext, bool remote, const uint8_t* p, size_t n) {
  ++seen;
  const auto e = canRx.feed(active,id,ext,remote,p,n,millis());
  if (e==Event::Ignored) return;
  if (e==Event::Rejected) ++errors;
  if (e==Event::Marker || e==Event::Value) ++hits;
  if (Serial.availableForWrite() < 100) return;
  char line[100];
  int used = snprintf(line,sizeof line,"%lu %s %08lX",millis(),ext ? "EXT" : "STD",(unsigned long)id);
  for (size_t i=0; i<n && i<8; ++i) used+=snprintf(line+used,sizeof line-used," %02X",p[i]);
  Serial.println(line);
  if (e==Event::Raw) {
    const unsigned raw=canRx.pumpRaw16.value;
    Serial.printf("FD0D RAW BE16=0x%04X /10=%u.%u Hz? UNVERIFIED\n",raw,raw/10,raw%10);
  }
  if (e!=Event::Value) return;
  if (canRx.decivolts.known) Serial.printf("FD04=%u.%uV ",canRx.decivolts.value/10,canRx.decivolts.value%10);
  if (canRx.pumpTenthsHz.known) Serial.printf("FD0D=%u.%uHz ",canRx.pumpTenthsHz.value/10,canRx.pumpTenthsHz.value%10);
  if (canRx.flame.known) Serial.printf("FD0F=%u ",canRx.flame.value);
  if (canRx.phase.known) Serial.printf("FD10=%02X ",canRx.phase.value);
  Serial.println();
}

void pollRx() {
  if (active == Profile::Count) return;
  if (active == Profile::Evo5) {
    for (unsigned i=0; i<128 && Serial2.available(); ++i) {
      const auto now = millis();
      EvoValues v;
      const auto e = stream.feed(Serial2.read(), now, v);
      ++seen;
      if (e==Event::Rejected) { ++errors; evoState.known=false; }
      if (e==Event::Query) Serial.println("Evo5 50 30 query");
      if (e==Event::Value) {
        ++hits; evo = v; evoState.set(v.state,now);
        Serial.printf("Evo5 D0 30 %u mV circulation=%u/200 state=%02X\n",
                      v.millivolts,v.circulationRaw,v.state);
      }
    }
    return;
  }
  if (actros()) {
    for (unsigned i=0; i<32; ++i) {
      mcp::Frame f;
      const auto result = mcpRx.receiveChecked(f);
      if (result==mcp::RxResult::Empty) break;
      if (result==mcp::RxResult::ControllerFault) {
        fault = "MCP2515: failure RX"; closeRx(); return;
      }
      if (result==mcp::RxResult::Invalid) { ++errors; continue; }
      recordFrame(f.id,f.extended,f.rtr,f.data,f.dlc);
    }
    if (mcpRx.overflow()) loss = true;
    return;
  }
  twai_status_info_t info{};
  if (twai_get_status_info(&info)!=ESP_OK || info.state!=TWAI_STATE_RUNNING) {
    fault = "TWAI: failure RX"; closeRx(); return;
  }
  if (info.rx_missed_count || info.rx_overrun_count) {
    // A missing frame can join unrelated ISO-TP fragments. Restart the capture.
    fault = "Lost CAN1. Retry RX"; closeRx(); return;
  }
  twai_message_t msg;
  for (unsigned i=0; i<128 && twai_receive(&msg,0)==ESP_OK; ++i)
    recordFrame(msg.identifier,msg.extd,msg.rtr,msg.data,msg.data_length_code);
}

Adafruit_ST7789 tft(TftCs,TftDc,TftRst);
GFXcanvas16 strip(320,30);
constexpr uint16_t bg=0x0883, text=0xef7f, blue=0x65df, green=0x5794, amber=0xfd69;
struct Row { char label[96]{}; uint16_t color=0, fill=0; } cache[8];

// Draw changes by row to keep shared SPI transfers short.
void row(unsigned y, uint16_t color, const char* fmt, ...) {
  char buf[96];
  va_list args;
  va_start(args,fmt);
  vsnprintf(buf,sizeof buf,fmt,args);
  va_end(args);
  const uint16_t fill = !y ? 0x11a7 : y==7 ? 0x10e4 :
    (active==Profile::Count && y==selected+1) ? 0x19cb : bg;
  auto& r = cache[y];
  if (color==r.color && fill==r.fill && !strcmp(buf,r.label)) return;
  strcpy(r.label,buf); r.fill=fill; r.color=color;
  if (!strip.getBuffer()) return;
  strip.fillScreen(fill);
  strip.setTextWrap(false);
  strip.setTextColor(color);
  strip.setTextSize(strlen(buf)>25 ? 1 : 2);
  strip.setCursor(8,strlen(buf)>25 ? 11 : 7);
  strip.print(buf);
  tft.drawRGBBitmap(0,30*y,strip.getBuffer(),320,30);
}

void decimalRow(unsigned y, const char* title, const Sample& s, const char* unit) {
  if (s.known) row(y,text,"%s  %u.%u %s",title,s.value/10,s.value%10,unit);
  else row(y,text,"%s  --",title);
}
void draw(uint32_t now) {
  if (!redraw && now-lastDraw<300) return;
  lastDraw=now; redraw=false;
  if (active == Profile::Count) {
    row(0,green, HEATER_RC_LABEL "   /   RX only");
    for (unsigned i=0;i<count;++i)
      row(i+1,i==selected ? blue : text,"%s%s",i==selected ? "> " : "  ",names[i]);
    if (fault) row(7,amber,"%s",fault);
    else row(7,blue,"UP DN Select       OK  Listen");
    return;
  }
  canRx.expire(now); evoState.expire(now);
  row(0,green,"%s",names[selected]);
  row(1,blue,"RX %lu   HIT %lu   ERR %lu",(unsigned long)seen,(unsigned long)hits,(unsigned long)errors);
  if (actros()) {
    for (unsigned i=0; i<2; ++i)
      row(i+2,text,"EXT  %08lX    %s",(unsigned long)ActrosIds[i],canRx.actros[i].known ? "seen" : "--");
    const bool pair=canRx.actros[0].known && canRx.actros[1].known;
    row(4,blue,pair ? "Both ID in 10 s" : "Waiting for ID pair");
    row(5,text,pair ? "Candidate AT 2000 ST" : "Candidate  --");
    row(6,amber,loss ? "MCP2515 frame loss" : "Model not confirmed");
  } else if (active==Profile::S3B2L) {
    decimalRow(2,"FD04  Supply",canRx.decivolts,"V");
    if (canRx.pumpRaw16.known) row(3,amber,"FD0D  RAW BE16 0x%04X",canRx.pumpRaw16.value);
    else decimalRow(3,"FD0D  Pump",canRx.pumpTenthsHz,"Hz");
    row(4,text,"FD0F  Flame    %s",!canRx.flame.known ? "--" : canRx.flame.value ? "yes" : "no");
    if (canRx.phase.known) row(5,text,"FD10  Phase  %02X  %s",canRx.phase.value,phaseName(canRx.phase.value));
    else row(5,text,"FD10  Phase     --");
    row(6,blue,"UDS  7A0 -> 73C  /  ISO-TP");
  } else if (active==Profile::Evo5) {
    if (evoState.known) {
      row(2,text,"Supply     %u.%03u V",evo.millivolts/1000,evo.millivolts%1000);
      row(3,text,"Circ. pump  %u/200  %u.%u%%",evo.circulationRaw,
          evo.circulationRaw/2,(evo.circulationRaw%2)*5);
      row(4,text,"State    0x%02X",evo.state);
    } else {
      row(2,text,"Supply      --");
      row(3,text,"Circ. pump  --");
      row(4,text,"State    --");
    }
    row(5,text,"Flame        --");
    row(6,blue,"WTT  50 30 -> D0 30  /  4F 1C");
  } else {
    for (unsigned i=0; i<4; ++i) {
      const auto& s = canRx.controller[i];
      if (s.known) row(2+i,text,"Remote  0%02X   byte 0 = %02X",0x54+i,s.value);
      else row(2+i,text,"Remote  0%02X   --",0x54+i);
    }
    if (active==Profile::D2Pro) row(6,amber,"Remote ID only. Flame --");
    else row(6,blue,"2C4 %s    625 %s    Flame --",canRx.status.known ? "+" : "-",
             canRx.heartbeat.known ? "+" : "-");
  }
  row(7,green,"RX ONLY  /  10 s     BACK Exit");
}

ui::ButtonInput keys[4];
constexpr int pins[] = {BtnUp,BtnDown,BtnOk,BtnBack};
diag::ConsoleLine<24> line;
void controls(uint32_t now) {
  bool pressed[4];
  for (unsigned i=0;i<4;++i) pressed[i]=keys[i].update(digitalRead(pins[i])==LOW,now,false);
  if (pressed[3]) { fault=nullptr; closeRx(); return; }
  if (active==Profile::Count) {
    if (pressed[0] || pressed[1]) {
      selected=(selected+(pressed[0] ? count-1 : 1))%count;
      fault=nullptr; redraw=true;
    } else if (pressed[2]) openRx(selected);
  }
  for (unsigned i=0; i<32 && Serial.available(); ++i) {
    if (line.feed(Serial.read())!=diag::LineResult::Ready) continue;
    const char* cmd=line.data();
    if (!strcmp(cmd,"BACK")) { fault=nullptr; closeRx(); continue; }
    unsigned index=0;
    while (index<count && strcmp(cmd,commands[index])) ++index;
    if (index<count) openRx(index);
    else Serial.println("RX ONLY: ACT8 ACT16 AIR D2 S3 EVO BACK");
  }
}
}

void setup() {
  pinMode(WBusTx,INPUT);
  pinMode(Can1Tx,INPUT);
  for (int cs : {TftCs,McpCs,SdCs}) { pinMode(cs,OUTPUT); digitalWrite(cs,HIGH); }
  for (unsigned i=0;i<4;++i) {
    pinMode(pins[i],INPUT_PULLUP);
    keys[i].reset(digitalRead(pins[i])==LOW,millis());
  }
  Serial.begin(115200);
  Serial.println(HEATER_RC_LABEL " RX ONLY: ACT8 ACT16 AIR D2 S3 EVO BACK");
  SPI.begin(TftSclk,SpiMiso,TftMosi,TftCs);
  tft.init(240,320);
  tft.setSPISpeed(10000000);
  tft.setRotation(3);
  draw(millis());
}

void loop() {
  controls(millis());
  pollRx();
  draw(millis());
  delay(1);
}
#endif
