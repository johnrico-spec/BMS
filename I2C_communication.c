#include "I2C_communication.h"

/* Data sent to the Target */
uint8_t gTxPacket[I2C_TX_MAX_PACKET_SIZE] = {0x3E, 0x01, 0x00, 0x40, 0x04,
    0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F};
uint32_t gTxLen, gTxCount;

uint8_t gRxPacket[I2C_RX_MAX_PACKET_SIZE];
uint32_t gRxLen, gRxCount;
I2cControllerStatus_t gI2cControllerStatus;

/* global CRC control: starts ON because BQ76942 boots with CRC enabled */
uint8_t use_crc = 1;

/* CRC8 implemented in BMS_protocol.c */
extern unsigned char CRC8(unsigned char *ptr, unsigned char len);

void CopyArray(uint8_t *source, uint8_t *dest, uint8_t count)
{
    uint8_t copyIndex = 0;
    for (copyIndex = 0; copyIndex < count; copyIndex++) {
        dest[copyIndex] = source[copyIndex];
    }
}

/* ---- Write to BQ76942 (supports CRC) ---- */
void I2C_WriteReg(uint8_t device_addr, uint8_t reg_addr, uint8_t *reg_data, uint8_t count)
{
    if (!use_crc) {
        // Plain I2C — no CRC
        unsigned char I2Ctxbuff[16] = {0x00};
        I2Ctxbuff[0] = reg_addr;
        for (uint8_t i = 0; i < count; i++) {
            I2Ctxbuff[i + 1] = reg_data[i];
        }
        DL_I2C_fillControllerTXFIFO(I2C_0_INST, &I2Ctxbuff[0], count + 1);
        while (!(DL_I2C_getControllerStatus(I2C_0_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
        DL_I2C_startControllerTransfer(I2C_0_INST, device_addr, DL_I2C_CONTROLLER_DIRECTION_TX, count + 1);
        while (DL_I2C_getControllerStatus(I2C_0_INST) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS);
        while (!(DL_I2C_getControllerStatus(I2C_0_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
        DL_I2C_flushControllerTXFIFO(I2C_0_INST);
        return;
    }

    // CRC-enabled write
    // Format: [reg_addr][data0][CRC0][data1][CRC1]...
    // CRC0 = CRC8([device_addr<<1, reg_addr, data0])
    // CRCn = CRC8([datan])
    uint8_t txbuf[1 + (2 * 8)];
    uint8_t pos = 0;
    txbuf[pos++] = reg_addr;

    for (uint8_t i = 0; i < count; i++) {
        uint8_t data_byte = reg_data[i];
        txbuf[pos++] = data_byte;

        uint8_t crc_value;
        if (i == 0) {
            uint8_t tmp[3];
            tmp[0] = (uint8_t)(device_addr << 1);
            tmp[1] = reg_addr;
            tmp[2] = data_byte;
            crc_value = CRC8(tmp, 3);
        } else {
            crc_value = CRC8(&data_byte, 1);
        }
        txbuf[pos++] = crc_value;
    }

    DL_I2C_fillControllerTXFIFO(I2C_0_INST, &txbuf[0], pos);
    while (!(DL_I2C_getControllerStatus(I2C_0_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
    DL_I2C_startControllerTransfer(I2C_0_INST, device_addr, DL_I2C_CONTROLLER_DIRECTION_TX, pos);
    while (DL_I2C_getControllerStatus(I2C_0_INST) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS);
    while (!(DL_I2C_getControllerStatus(I2C_0_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
    DL_I2C_flushControllerTXFIFO(I2C_0_INST);
}

/* ---- Read from any device (plain I2C, no CRC) ---- */
void I2C_ReadReg(uint8_t device_addr, uint8_t reg_addr, uint8_t *reg_data, uint8_t count)
{
    // Send register address
    DL_I2C_fillControllerTXFIFO(I2C_0_INST, &reg_addr, 1);
    while (!(DL_I2C_getControllerStatus(I2C_0_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
    DL_I2C_startControllerTransfer(I2C_0_INST, device_addr, DL_I2C_CONTROLLER_DIRECTION_TX, 1);
    while (DL_I2C_getControllerStatus(I2C_0_INST) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS);
    while (!(DL_I2C_getControllerStatus(I2C_0_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
    DL_I2C_flushControllerTXFIFO(I2C_0_INST);

    // Read data
    DL_I2C_startControllerTransfer(I2C_0_INST, device_addr, DL_I2C_CONTROLLER_DIRECTION_RX, count);
    for (uint8_t i = 0; i < count; i++) {
        while (DL_I2C_isControllerRXFIFOEmpty(I2C_0_INST));
        reg_data[i] = DL_I2C_receiveControllerData(I2C_0_INST);
    }
}

void I2C_0_INST_IRQHandler(void)
{
    switch (DL_I2C_getPendingInterrupt(I2C_0_INST)) {
        case DL_I2C_IIDX_CONTROLLER_RX_DONE:
            gI2cControllerStatus = I2C_STATUS_RX_COMPLETE;
            break;
        case DL_I2C_IIDX_CONTROLLER_TX_DONE:
            DL_I2C_disableInterrupt(I2C_0_INST, DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
            gI2cControllerStatus = I2C_STATUS_TX_COMPLETE;
            break;
        case DL_I2C_IIDX_CONTROLLER_RXFIFO_TRIGGER:
            gI2cControllerStatus = I2C_STATUS_RX_INPROGRESS;
            while (DL_I2C_isControllerRXFIFOEmpty(I2C_0_INST) != true) {
                if (gRxCount < gRxLen)
                    gRxPacket[gRxCount++] = DL_I2C_receiveControllerData(I2C_0_INST);
                else
                    DL_I2C_receiveControllerData(I2C_0_INST);
            }
            break;
        case DL_I2C_IIDX_CONTROLLER_TXFIFO_TRIGGER:
            gI2cControllerStatus = I2C_STATUS_TX_INPROGRESS;
            if (gTxCount < gTxLen)
                gTxCount += DL_I2C_fillControllerTXFIFO(I2C_0_INST, &gTxPacket[gTxCount], gTxLen - gTxCount);
            break;
        case DL_I2C_IIDX_CONTROLLER_ARBITRATION_LOST:
        case DL_I2C_IIDX_CONTROLLER_NACK:
            if ((gI2cControllerStatus == I2C_STATUS_RX_STARTED) ||
                (gI2cControllerStatus == I2C_STATUS_TX_STARTED))
                gI2cControllerStatus = I2C_STATUS_ERROR;
        default:
            break;
    }
}

void I2C_init(void)
{
    DL_I2C_enableController(I2C_0_INST);
}