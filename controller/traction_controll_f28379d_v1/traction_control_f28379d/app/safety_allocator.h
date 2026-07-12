#ifndef SAFETY_ALLOCATOR_H
#define SAFETY_ALLOCATOR_H

#include "controller_types.h"

void SafetyAllocator_step(
    const ControllerInputs *inputs,
    ControllerOutputs *outputs);

#endif
