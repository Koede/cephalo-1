/* FDCAN driver (G4 only): classic or FD with bit-rate switch, FIFO transmit, accept-all receive into FIFO 0, polled (no interrupts).  UNTESTED ON SILICON.
   The init order is ST's HAL_FDCAN_Init [web hal_g4_fdcan.c]: leave sleep, INIT, CCE, clock divider (FDCAN1 only, shared), CCCR options, NBTP, DBTP, TXBC, then INIT off.
   Message RAM: fixed layout per instance, constants from the same HAL file (regs/fdcan.h). */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#define HW_CAN_NOMINAL_HZ 1000000u        /* interface file: 1 Mbit/s nominal */
#define HW_CAN_DATA_HZ 4000000u           /* interface file: 4 Mbit/s data [assumed in that file]; 85 MHz kernel clock gives 4.048 Mbit/s (+1.19 %), 5 Mbit/s would be exact */
#define HW_CAN_SP_NOMINAL 800u            /* sample point, permille [assumed] */
#define HW_CAN_SP_DATA 750u
typedef struct { uint32_t id; uint8_t len; bool fd; bool brs; uint8_t data[64]; } hw_can_msg;
uint8_t hw_can_dlc(uint8_t len);          /* length to DLC code (rounds up to the next legal FD length) */
uint8_t hw_can_len(uint8_t dlc);
bool hw_fdcan_open(uint8_t inst, uint32_t nominal_hz, uint32_t data_hz);   /* inst 0 = FDCAN1 .. */
bool hw_fdcan_send(uint8_t inst, const hw_can_msg *m);                     /* false if the transmit FIFO is full */
bool hw_fdcan_recv(uint8_t inst, hw_can_msg *m);
bool hw_fdcan_bus_off(uint8_t inst);
