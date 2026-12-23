#pragma once
#include <cstdint>
struct MockGpio { uint32_t status = 0; };
inline MockGpio GPIO;
