#pragma once
#include <stddef.h>
namespace diag {
// Fixed storage, no heap. An invalid byte invalidates the entire line; never
// execute a valid-looking prefix of a corrupt or overlong command.
enum class LineResult { Pending, Ready, TooLong, Invalid };
template<size_t Capacity> class ConsoleLine {
 static_assert(Capacity>=2,"command buffer must hold data and NUL");
 char data_[Capacity]{};
 size_t used_=0;
 bool overflow_=false,invalid_=false;
 public:
 char* data(){return data_;}
 LineResult feed(int c){
  if(c<0)return LineResult::Pending; // no data, not a received byte
  if(c=='\r'||c=='\n'){
   const auto r=overflow_?LineResult::TooLong:invalid_?LineResult::Invalid:used_?LineResult::Ready:LineResult::Pending;
   if(r==LineResult::Ready)data_[used_]=0;else data_[0]=0;
   used_=0;overflow_=invalid_=false;return r;
  }
  if((c<32&&c!='\t')||c>126){invalid_=true;return LineResult::Pending;}
  if(!overflow_&&!invalid_){if(used_<Capacity-1)data_[used_++]=char(c);else overflow_=true;}
  return LineResult::Pending;
 }
};
}
