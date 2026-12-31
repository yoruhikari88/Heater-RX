#pragma once
#include <stdint.h>
namespace ui {
class ButtonInput {
 bool raw_=false, stable_=false, blocked_=false;
 uint32_t changed_=0, last_=0;
 bool repeated_=false;
public:
 void reset(bool pressed,uint32_t now){raw_=stable_=blocked_=pressed;changed_=last_=now;repeated_=false;}
 bool held() const {return raw_||stable_;}
 bool update(bool pressed,uint32_t now,bool repeat){
  if(pressed!=raw_){raw_=pressed;changed_=now;}
  if(raw_!=stable_ && uint32_t(now-changed_)>=30){
   stable_=raw_;last_=now;repeated_=false;
   if(!stable_){blocked_=false;return false;}
   return !blocked_;
  }
  if(repeat && raw_ && stable_ && !blocked_ && uint32_t(now-last_)>=(repeated_?140u:450u)){
   last_=now;repeated_=true;return true;
  }
  return false;
 }
};
}
