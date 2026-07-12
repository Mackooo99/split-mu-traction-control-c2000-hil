#ifndef HARDWARE_IO_H
#define HARDWARE_IO_H

#include "app/controller_types.h"

void HardwareIO_init(void);
void HardwareIO_start(void);
void HardwareIO_readInputs(ControllerInputs *inputs);
void HardwareIO_writeOutputs(const ControllerOutputs *outputs);
void HardwareIO_clearControlInterrupt(void);
void HardwareIO_resetFaults(void);

#endif
