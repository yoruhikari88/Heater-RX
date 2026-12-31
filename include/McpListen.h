#pragma once
#include <stdint.h>
#include <stddef.h>
namespace mcp {
struct Timing {uint8_t cnf1=0,cnf2=0,cnf3=0;uint32_t rate=0;};
bool timing(uint32_t oscillator,uint32_t rate,Timing& out,unsigned samplePermille=0);
struct Frame {uint32_t id=0;bool extended=false,rtr=false;uint8_t dlc=0,data[8]{};};
bool decode(const uint8_t (&regs)[13],Frame& out);
enum class Mode:uint8_t {Passive=0x60};
enum class RxResult:uint8_t {Empty,Ok,Invalid,ControllerFault};
class IO {public:virtual ~IO(){};virtual void select(bool)=0;virtual uint8_t transfer(uint8_t)=0;virtual void wait(unsigned)=0;};
class Listen {
 IO& io;bool ready=false,opened=false,closedOk=true;Mode operating=Mode::Passive;
 void reset();uint8_t read(uint8_t);void write(uint8_t,uint8_t);void modify(uint8_t,uint8_t,uint8_t);bool mode(uint8_t);
 public:explicit Listen(IO& transport):io(transport){};
 Listen(const Listen&)=delete;Listen& operator=(const Listen&)=delete;
 ~Listen(){if(opened)end();}
 bool begin(uint32_t oscillator,uint32_t rate,Mode requested=Mode::Passive,unsigned samplePermille=0);bool end();
 RxResult receiveChecked(Frame& out);
 bool receive(Frame& out);bool overflow();bool healthy();bool rxPending();
};
}
