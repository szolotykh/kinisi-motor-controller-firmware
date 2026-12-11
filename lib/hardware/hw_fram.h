#pragma once
#include <stdbool.h>
#include <stdint.h>

// FM24CL64B on the board-private I2C bus. Commands and Mini temperature
// reads are serialized by the command-manager task.
bool hw_fram_read(uint16_t address, void *data, uint16_t length);
bool hw_fram_write(uint16_t address, const void *data, uint16_t length);
