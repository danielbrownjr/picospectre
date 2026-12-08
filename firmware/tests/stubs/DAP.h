#ifndef PS_HOST_DAP_H
#define PS_HOST_DAP_H
#include <stdint.h>
#define ID_DAP_Invalid 0xffu
#define ID_DAP_ResetTarget 0x0au
#define DAP_ERROR 0xffu
#define ID_DAP_Connect                  0x02U
#define ID_DAP_Disconnect               0x03U
#define ID_DAP_Transfer                 0x05U
#define ID_DAP_TransferBlock            0x06U
#define ID_DAP_WriteABORT               0x08U
#define ID_DAP_SWJ_Clock                0x11U
#define ID_DAP_SWJ_Sequence             0x12U
#define ID_DAP_SWD_Configure            0x13U
#define ID_DAP_SWD_Sequence             0x1DU
#define DAP_OK                          0U
#define DAP_PORT_DISABLED               0U      // Port Disabled (I/O pins in High-Z)
#define DAP_PORT_SWD                    1U      // SWD Port (SWCLK, SWDIO) + nRESET
#define DAP_TRANSFER_A3                 (1U<<3)
#define DAP_TRANSFER_RnW                (1U<<1)
#define DAP_TRANSFER_OK                 (1U<<0)
#define DAP_TRANSFER_WAIT               (1U<<1)
#define DAP_TRANSFER_FAULT              (1U<<2)
#define DAP_TRANSFER_ERROR              (1U<<3)
void DAP_Setup(void);
uint32_t DAP_ExecuteCommand(const uint8_t *, uint8_t *);
#endif
