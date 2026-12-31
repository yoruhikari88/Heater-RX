#include "WBus.h"
#include <string.h>
namespace wbus {
uint8_t checksum(const uint8_t* p,size_t n){uint8_t x=0; for(size_t i=0;i<n;++i)x^=p[i]; return x;}
bool valid(const uint8_t* p,size_t n){return p && n>=4 && n<=MaxFrame && p[1]>=2 && n==size_t(p[1])+2 && checksum(p,n)==0;}
}
