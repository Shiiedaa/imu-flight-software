// ======================================================================
// \title  ImuSimulator.cpp
// \author kali
// \brief  cpp file for ImuSimulator component implementation class
// ======================================================================

#include "ImuFlight/Components/ImuSimulator/ImuSimulator.hpp"

namespace ImuFlight {

// ----------------------------------------------------------------------
// Component construction and destruction
// ----------------------------------------------------------------------

ImuSimulator::ImuSimulator(const char* const compName) : ImuSimulatorComponentBase(compName) {
    this->m_registers[WHO_AM_I_REG] = DEFAULT_CHIP_ID;  // Set the default chip ID in the WHO_AM_I register
}

ImuSimulator::~ImuSimulator() {}

// ----------------------------------------------------------------------
// Handler implementations for typed input ports
// ----------------------------------------------------------------------

Drv::I2cStatus ImuSimulator::read_handler(FwIndexType portNum, U32 addr, Fw::Buffer& serBuffer) {
    // return error if the address is not the expected device address
    if (addr != DEVICE_ADDRESS) {
        return Drv::I2cStatus::I2C_ADDRESS_ERR;
    }

    U8* const data = serBuffer.getData();
    for (FwSizeType i = 0; i < serBuffer.getSize(); i++) {
        data[i] = this->m_registers[this->m_registerPointer];
        this->m_registerPointer = static_cast<U8>((this->m_registerPointer + 1) %
                                                  REGISTER_COUNT);  // Increment register pointer and wrap around
    }
    return Drv::I2cStatus::I2C_OK;
}

Drv::I2cStatus ImuSimulator::write_handler(FwIndexType portNum, U32 addr, Fw::Buffer& serBuffer) {
    // return error if the address is not the expected device address
    if (addr != DEVICE_ADDRESS) {
        return Drv::I2cStatus::I2C_ADDRESS_ERR;
    }
    // make sure buffer isn't empty
    if (serBuffer.getSize() == 0) {
        return Drv::I2cStatus::I2C_WRITE_ERR;
    }

    const U8* const data = serBuffer.getData();
    this->m_registerPointer = static_cast<U8>(
        data[0] %
        REGISTER_COUNT);  // Set the register pointer to the first byte of the buffer, wrapping around if necessary
    for (FwSizeType i = 1; i < serBuffer.getSize(); i++) {
        this->m_registers[this->m_registerPointer] = data[i];
        this->m_registerPointer = static_cast<U8>((this->m_registerPointer + 1) %
                                                  REGISTER_COUNT);  // Increment register pointer and wrap around
    }
    return Drv::I2cStatus::I2C_OK;
}

Drv::I2cStatus ImuSimulator::writeRead_handler(FwIndexType portNum,
                                               U32 addr,
                                               Fw::Buffer& writeBuffer,
                                               Fw::Buffer& readBuffer) {
    if (addr != DEVICE_ADDRESS) {
        return Drv::I2cStatus::I2C_ADDRESS_ERR;
    }

    Drv::I2cStatus const status = this->write_handler(portNum, addr, writeBuffer);
    if (status != Drv::I2cStatus::I2C_OK) {
        return status;
    }

    return this->read_handler(portNum, addr, readBuffer);
}

// ----------------------------------------------------------------------
// Handler implementations for commands
// ----------------------------------------------------------------------

void ImuSimulator::SET_CHIP_ID_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 chip_id) {
    this->m_registers[WHO_AM_I_REG] = chip_id;  // chip_id stored in WHO_AM_I_REG box
    this->log_ACTIVITY_HI_ChipIdSet(chip_id);   // emit ChipIdSet event
    this->cmdResponse_out(opCode, cmdSeq,
                          Fw::CmdResponse::OK);  // Tell the fprime command system that we have completed the processing
                                                 // of the supplied command with OK status
}

}  // namespace ImuFlight
