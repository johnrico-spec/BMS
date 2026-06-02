#ifndef I2C_COMMUNICATION_H_
#define I2C_COMMUNICATION_H_

#include <stdbool.h>
#include <stdint.h>
#include "ti_msp_dl_config.h"

#define I2C_TX_MAX_PACKET_SIZE (16)
#define I2C_TX_PACKET_SIZE     (16)
#define I2C_RX_MAX_PACKET_SIZE (16)
#define I2C_RX_PACKET_SIZE     (16)

#define BQ34Z100_I2C_ADDRESS  (0x55)
#define BQ76942_I2C_ADDRESS   (0x08)

/* CRC mode flag — 1 = CRC on (boot default), 0 = plain I2C */
extern uint8_t use_crc;

typedef enum {
    I2C_STATUS_IDLE = 0,
    I2C_STATUS_TX_STARTED,
    I2C_STATUS_TX_INPROGRESS,
    I2C_STATUS_TX_COMPLETE,
    I2C_STATUS_RX_STARTED,
    I2C_STATUS_RX_INPROGRESS,
    I2C_STATUS_RX_COMPLETE,
    I2C_STATUS_ERROR,
} I2cControllerStatus_t;

extern I2cControllerStatus_t gI2cControllerStatus;

extern void I2C_WriteReg(uint8_t device_addr, uint8_t reg_addr, uint8_t *reg_data, uint8_t count);
extern void I2C_ReadReg(uint8_t device_addr, uint8_t reg_addr, uint8_t *reg_data, uint8_t count);
extern void I2C_init(void);

#endif /* I2C_COMMUNICATION_H_ */