#ifndef XM430_BUS_H
#define XM430_BUS_H
/* Private API shared by the control-table wrappers and the bus implementation. */
#include "my_dynamixel.h"

DXL_Result dxl_read(volatile ServoXM4340 *s, int count, uint16_t address, uint8_t width,
                    bool group, uint32_t deadline);
DXL_Result dxl_write(volatile ServoXM4340 *s, uint16_t address, uint8_t width,
                     uint32_t value, uint32_t deadline);
DXL_Result dxl_sync_write(volatile ServoXM4340 *s, int count, uint16_t address,
                          uint8_t width, const uint32_t *values, uint32_t deadline);
DXL_Result dxl_write_goals(volatile ServoXM4340 *s, int count, const float *values,
                           bool current, uint32_t deadline);
bool dxl_scale(float value, float resolution, int32_t min, int32_t max, int32_t *raw);
uint32_t dxl_value(const volatile uint8_t *bytes, uint8_t width);

#endif
