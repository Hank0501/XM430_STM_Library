#include "dxl_protocol2.h"
#include <string.h>

#define CHECK(expr) do { if (!(expr)) return __LINE__; } while (0)

int main(void)
{
    uint8_t packet[64];
    uint16_t n, used;
    const uint8_t params[] = {126, 0, 10, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
    CHECK(dxl_encode(packet, sizeof packet, &n, 254, 0x82, params, sizeof params) == DXL_OK);
    CHECK(n == 23 && dxl_u16(packet + 21) == 0x27b8);

    /* -1 current and -3 velocity cause a stuffed FD at the field boundary. */
    const uint8_t data[] = {0, 255, 255, 253, 255, 255, 255, 0, 8, 0, 0};
    const uint8_t wire[] = {255,255,253,0,1,15,0,85,0,255,255,253,253,
                            255,255,255,0,8,0,0,0x49,0xf0};
    CHECK(dxl_encode(packet, 21, &n, 1, DXL_STATUS, data, sizeof data) == DXL_ERR_BUFFER_FULL);
    CHECK(!n);
    CHECK(dxl_encode(packet, 22, &n, 1, DXL_STATUS, data, sizeof data) == DXL_OK);
    CHECK(n == sizeof wire && !memcmp(packet, wire, n));
    DXL_Status status;
    for (unsigned i = 0; i < n; ++i)
        CHECK(dxl_status(packet, i, &status, &used) == DXL_MORE);
    CHECK(dxl_status(packet, n, &status, &used) == DXL_OK);
    CHECK(used == n && status.size == 10 && !memcmp(status.data, data + 1, 10));
    packet[12] ^= 1;
    CHECK(dxl_status(packet, n, &status, &used) == DXL_ERR_CRC);
    packet[5] = packet[6] = 255;
    CHECK(dxl_status(packet, n, &status, &used) == DXL_ERR_LENGTH);
    packet[3] = 1;
    CHECK(dxl_status(packet, n, &status, &used) == DXL_ERR_HEADER);
    const uint8_t repeated[] = {0,255,255,253,253,255,255,253,255,255,253};
    CHECK(dxl_encode(packet, 24, &n, 1, DXL_STATUS, repeated, 11) == DXL_OK);
    CHECK(n == 24 && dxl_status(packet, n, &status, &used) == DXL_OK);
    CHECK(!memcmp(status.data, repeated + 1, 10));
    uint8_t excess[12] = {0};
    CHECK(dxl_encode(packet, sizeof packet, &n, 2, DXL_STATUS, excess, 12) == DXL_OK);
    CHECK(dxl_status(packet, n, &status, &used) == DXL_ERR_LENGTH);
    return 0;
}
