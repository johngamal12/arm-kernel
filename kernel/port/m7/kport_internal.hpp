// Shared by port.cpp and the demo task sets. Not part of the kernel library.
#pragma once
#include <stdint.h>
#include "kernel/kernel.hpp"

extern "C" volatile uint32_t g_port_flags;     // the selector word of this run

namespace kport {
extern rtk::Kernel& kernel;            // lives at KPORT_KERNEL_ADDR, constructed by kport_boot()

// Task sets (demos.cpp). Return true when the kernel accepted the whole set (Baker admission, KRN-3).
bool demo_setup(unsigned demo, rtk::Kernel& k);
}  // namespace kport
