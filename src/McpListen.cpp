#include "McpListen.h"
namespace mcp {
bool timing(uint32_t f,uint32_t r,Timing& out,unsigned samplePermille){
 out={};if((f!=8000000&&f!=16000000)||!r||(samplePermille&&(samplePermille<500||samplePermille>875)))return false;
 // 33333 and 83333 are integer labels for exact nominal fractional rates.
 const uint32_t numerator=r==33333?100000u:r==83333?250000u:r;
 const unsigned denominator=(r==33333||r==83333)?3u:1u;
 const int target=samplePermille?int(samplePermille):r==33333?533:r==83333?500:r==62500?563:r==100000?583:800;
 int best=10000;
 for(unsigned brp=0;brp<64;++brp)for(unsigned p=1;p<=8;++p)for(unsigned s1=1;s1<=8;++s1)for(unsigned s2=2;s2<=8;++s2){
  unsigned tq=1+p+s1+s2;if(tq<8||tq>25||p+s1<s2||uint64_t(numerator)*2*(brp+1)*tq!=uint64_t(f)*denominator)continue;
  int sample=int((1+p+s1)*1000/tq);if(sample<500||sample>875)continue;
  int cost=sample>target?sample-target:target-sample;cost=cost*32-int(tq);
  if(cost>=best)continue;
  best=cost;out.cnf1=uint8_t(brp);out.cnf2=uint8_t(0x80|((s1-1)<<3)|(p-1));out.cnf3=uint8_t(s2-1);out.rate=r;
 }
 return out.rate!=0;
}
bool decode(const uint8_t (&b)[13],Frame& o){o={};o.extended=(b[1]&8)!=0;o.id=(uint32_t(b[0])<<3)|(b[1]>>5);if(o.extended)o.id=(o.id<<18)|(uint32_t(b[1]&3)<<16)|(uint32_t(b[2])<<8)|b[3];o.rtr=o.extended?(b[4]&0x40)!=0:(b[1]&0x10)!=0;o.dlc=b[4]&15;if(o.dlc>8){o={};return false;}if(!o.rtr)for(unsigned i=0;i<o.dlc;++i)o.data[i]=b[5+i];return true;}
void Listen::reset(){io.select(true);io.transfer(0xc0);io.select(false);io.wait(5);}
uint8_t Listen::read(uint8_t a){io.select(true);io.transfer(3);io.transfer(a);auto v=io.transfer(0);io.select(false);return v;}
void Listen::write(uint8_t a,uint8_t v){io.select(true);io.transfer(2);io.transfer(a);io.transfer(v);io.select(false);}
void Listen::modify(uint8_t a,uint8_t mask,uint8_t value){io.select(true);io.transfer(5);io.transfer(a);io.transfer(mask);io.transfer(value);io.select(false);}
bool Listen::mode(uint8_t m){modify(0x0f,0xe0,m);for(unsigned i=0;i<20;++i){if((read(0x0e)&0xe0)==m&&(read(0x0f)&0xe0)==m)return true;io.wait(1);}return false;}
bool Listen::begin(uint32_t f,uint32_t rate,Mode requested,unsigned samplePermille){
 if(opened&&!end())return false;
 ready=false;closedOk=true;Timing t;
 if(requested!=Mode::Passive)return false;
 if(!timing(f,rate,t,samplePermille))return false;
 reset();if(!mode(0x80))return false;
 opened=true;operating=requested;
 write(0x2a,t.cnf1);write(0x29,t.cnf2);write(0x28,t.cnf3);
 for(uint8_t a=0x20;a<=0x27;++a)write(a,0); // acceptance masks: all IDs
 write(0x60,4);write(0x70,0);write(0x2b,0);write(0x2c,0); // rollover, no interrupts needed
 if(read(0x2a)!=t.cnf1||read(0x29)!=t.cnf2||(read(0x28)&7)!=t.cnf3){end();return false;}
 // Hardware one-shot avoids uncontrolled retransmission on an isolated bench.
 modify(0x0f,0x18,requested==Mode::Passive?0:8);
 if((read(0x0f)&0x18)!=(requested==Mode::Passive?0:8)){end();return false;}
 ready=mode(uint8_t(requested));if(!ready)end();return ready;
}
bool Listen::end(){
 ready=false;if(!opened)return closedOk;
 bool ok=mode(0x80);
 if(!ok){reset(); 
  (void)mode(0x80);
 }
 opened=false;closedOk=ok;return ok;
}
bool Listen::healthy(){
 if(!ready||(read(0x0e)&0xe0)!=uint8_t(operating)||(read(0x0f)&0xe0)!=uint8_t(operating))return false;
 return true;
}
RxResult Listen::receiveChecked(Frame& out){out={};if(!healthy())return RxResult::ControllerFault;uint8_t flags=read(0x2c);uint8_t which=(flags&1)?1:(flags&2)?2:0;if(!which)return RxResult::Empty;
 uint8_t b[13];io.select(true);io.transfer(3);io.transfer(which==1?0x61:0x71);for(auto& x:b)x=io.transfer(0);io.select(false);modify(0x2c,which,0);return decode(b,out)?RxResult::Ok:RxResult::Invalid;
}
bool Listen::receive(Frame& out){return receiveChecked(out)==RxResult::Ok;}
bool Listen::rxPending(){return ready&&(read(0x2c)&3)!=0;}
bool Listen::overflow(){return ready&&(read(0x2d)&0xc0)!=0;}
}
