#include "drv_i2c.h"

static uint32_t wait_limit(const DrvI2cBus *bus)
{
    return (bus->wait_limit != 0u) ? bus->wait_limit :
                                     DRV_I2C_DEFAULT_WAIT_LIMIT;
}

int Drv_I2c_WaitIdle(const DrvI2cBus *bus)
{
    uint32_t timeout;
    uint32_t status;

    if ((bus == NULL) || (bus->inst == NULL)) {
        return -1;
    }

    timeout = wait_limit(bus);
    do {
        status = DL_I2C_getControllerStatus(bus->inst);
        if ((status & DL_I2C_CONTROLLER_STATUS_ERROR) != 0u) {
            DL_I2C_resetControllerTransfer(bus->inst);
            return -1;
        }
        if (timeout-- == 0u) {
            DL_I2C_resetControllerTransfer(bus->inst);
            return -1;
        }
    } while (((status & DL_I2C_CONTROLLER_STATUS_IDLE) == 0u) ||
             ((status & (DL_I2C_CONTROLLER_STATUS_BUSY |
                         DL_I2C_CONTROLLER_STATUS_BUSY_BUS)) != 0u));
    return 0;
}

static int write_bytes(const DrvI2cBus *bus, uint8_t address,
                       const uint8_t *data, uint16_t length)
{
    if ((bus == NULL) || (bus->inst == NULL) || (data == NULL) ||
        (length == 0u) || (length > DRV_I2C_DEFAULT_TX_FIFO_BYTES)) {
        return -1;
    }

    DL_I2C_resetControllerTransfer(bus->inst);
    if (DL_I2C_fillControllerTXFIFO(bus->inst, data, length) != length) {
        return -1;
    }
    if (Drv_I2c_WaitIdle(bus) != 0) {
        return -1;
    }
    DL_I2C_startControllerTransfer(bus->inst, address,
                                   DL_I2C_CONTROLLER_DIRECTION_TX, length);
    delay_cycles(32u);
    return Drv_I2c_WaitIdle(bus);
}

int Drv_I2c_WriteReg8(const DrvI2cBus *bus, uint8_t address, uint8_t reg,
                      const uint8_t *data, uint16_t length)
{
    uint8_t tx[DRV_I2C_DEFAULT_TX_FIFO_BYTES];
    uint16_t index;

    if ((data == NULL) || (length == 0u) ||
        (length >= DRV_I2C_DEFAULT_TX_FIFO_BYTES)) {
        return -1;
    }
    tx[0] = reg;
    for (index = 0u; index < length; ++index) {
        tx[index + 1u] = data[index];
    }
    return write_bytes(bus, address, tx, length + 1u);
}

static void start_register_read(I2C_Regs *inst, uint8_t address,
                                uint16_t length)
{
    DL_Common_updateReg(&inst->MASTER.MSA,
        (((uint32_t)address << I2C_MSA_SADDR_OFS) |
         (uint32_t)DL_I2C_CONTROLLER_DIRECTION_RX),
        (I2C_MSA_SADDR_MASK | I2C_MSA_DIR_MASK));
    DL_Common_updateReg(&inst->MASTER.MCTR,
        (((uint32_t)length << I2C_MCTR_MBLEN_OFS) |
         I2C_MCTR_BURSTRUN_ENABLE | I2C_MCTR_START_ENABLE |
         I2C_MCTR_RD_ON_TXEMPTY_ENABLE | I2C_MCTR_STOP_ENABLE),
        (I2C_MCTR_MBLEN_MASK | I2C_MCTR_BURSTRUN_MASK |
         I2C_MCTR_START_MASK | I2C_MCTR_RD_ON_TXEMPTY_MASK |
         I2C_MCTR_STOP_MASK));
}

int Drv_I2c_ReadReg8(const DrvI2cBus *bus, uint8_t address, uint8_t reg,
                     uint8_t *data, uint16_t length)
{
    uint32_t timeout;
    uint16_t received = 0u;

    if ((bus == NULL) || (bus->inst == NULL) || (data == NULL) ||
        (length == 0u) || (length > 0x0FFFu)) {
        return -1;
    }

    DL_I2C_resetControllerTransfer(bus->inst);
    if (DL_I2C_fillControllerTXFIFO(bus->inst, &reg, 1u) != 1u) {
        return -1;
    }
    if (Drv_I2c_WaitIdle(bus) != 0) {
        return -1;
    }
    start_register_read(bus->inst, address, length);
    delay_cycles(32u);

    timeout = wait_limit(bus) * ((uint32_t)length + 1u);
    while (received < length) {
        uint32_t status = DL_I2C_getControllerStatus(bus->inst);
        if ((status & DL_I2C_CONTROLLER_STATUS_ERROR) != 0u) {
            DL_I2C_resetControllerTransfer(bus->inst);
            return -1;
        }
        if (!DL_I2C_isControllerRXFIFOEmpty(bus->inst)) {
            data[received++] = DL_I2C_receiveControllerData(bus->inst);
            timeout = wait_limit(bus) * ((uint32_t)(length - received) + 1u);
        } else if (timeout-- == 0u) {
            DL_I2C_resetControllerTransfer(bus->inst);
            return -1;
        }
    }
    return Drv_I2c_WaitIdle(bus);
}
