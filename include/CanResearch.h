#pragma once
#include <stdint.h>
#include <stddef.h>
namespace canresearch {
enum class Result:uint8_t {Ignored,Waiting,Complete,FlowControl,Invalid,Sequence,Timeout,TooLong};
// Passive classic CAN normal addressing, one explicitly selected ID.
class IsoRx {
 uint32_t id_=0,last_=0; bool ext_=false,selected_=false,active_=false;
 size_t expected_=0,used_=0;uint8_t seq_=1;uint8_t bytes_[512]{};
 public:
 void select(uint32_t id,bool ext);
 void reset();
 Result feed(uint32_t id,bool ext,bool remote,const uint8_t* p,size_t n,uint32_t now);
 Result expire(uint32_t now);
 const uint8_t* data() const {return bytes_;}
 size_t size() const {return used_;}
};
const char* resultName(Result r);
}
