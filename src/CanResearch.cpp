#include "CanResearch.h"
#include <string.h>
namespace canresearch {
void IsoRx::reset(){active_=false;expected_=used_=0;seq_=1;last_=0;}
void IsoRx::select(uint32_t id,bool ext){reset();id_=id;ext_=ext;selected_=id<=(ext?0x1FFFFFFFu:0x7FFu);}
Result IsoRx::expire(uint32_t now){if(active_&&uint32_t(now-last_)>=1000){reset();return Result::Timeout;}return Result::Ignored;}
Result IsoRx::feed(uint32_t id,bool ext,bool remote,const uint8_t* p,size_t n,uint32_t now){
 bool timed=expire(now)==Result::Timeout;
 if(!selected_||id!=id_||ext!=ext_||remote)return timed?Result::Timeout:Result::Ignored;
 if(!p||n==0||n>8){reset();return Result::Invalid;}
 uint8_t type=p[0]>>4;
 if(type==0){reset();size_t len=p[0]&15;if(!len||len>7||len>n-1)return Result::Invalid;memcpy(bytes_,p+1,len);used_=len;return Result::Complete;}
 if(type==1){reset();if(n!=8)return Result::Invalid;size_t len=(size_t(p[0]&15)<<8)|p[1];if(len<=7)return Result::Invalid;if(len>sizeof bytes_)return Result::TooLong;expected_=len;used_=6;memcpy(bytes_,p+2,6);active_=true;last_=now;return Result::Waiting;}
 if(type==2){if(!active_)return timed?Result::Timeout:Result::Sequence;if((p[0]&15)!=seq_){reset();return Result::Sequence;}size_t left=expected_-used_;size_t take=left<7?left:7;if(n<take+1){reset();return Result::Invalid;}memcpy(bytes_+used_,p+1,take);used_+=take;seq_=(seq_+1)&15;last_=now;if(used_==expected_){active_=false;return Result::Complete;}return Result::Waiting;}
 if(type==3){if(n<3||(p[0]&15)>2)return Result::Invalid;return Result::FlowControl;}
 reset();return Result::Invalid;
}
const char* resultName(Result r){switch(r){case Result::Ignored:return "ignored";case Result::Waiting:return "waiting";case Result::Complete:return "complete";case Result::FlowControl:return "flow-control observed (no TX)";case Result::Invalid:return "invalid";case Result::Sequence:return "sequence error";case Result::Timeout:return "timeout";case Result::TooLong:return "length exceeds 512";}return "unknown";}
}
