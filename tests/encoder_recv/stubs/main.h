/* Host-test shim: crc8.h includes "main.h" for uint8_t/uint16_t.
 * On target the real main.h provides these via HAL headers. */
#ifndef TEST_STUB_MAIN_H
#define TEST_STUB_MAIN_H

#include <stdint.h>
#include <stddef.h>

#endif
