#pragma once
#include <stddef.h>
#include <stdint.h>
namespace wbus {
constexpr size_t MaxFrame=257;
uint8_t checksum(const uint8_t* data,size_t n);
bool valid(const uint8_t* data,size_t n);
}
