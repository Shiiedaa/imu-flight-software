// ======================================================================
// \title  ImuSimulator.cpp
// \author kali
// \brief  cpp file for ImuSimulator component implementation class
// ======================================================================

#include "ImuFlight/Components/ImuSimulator/ImuSimulator.hpp"
#include <algorithm>

namespace ImuFlight {

// ----------------------------------------------------------------------
// Component construction and destruction
// ----------------------------------------------------------------------

ImuSimulator::ImuSimulator(const char* const compName) : ImuSimulatorComponentBase(compName) {
    this->m_registers[WHO_AM_I_REG] = DEFAULT_CHIP_ID;  // Set the default chip ID in the WHO_AM_I register

    this->m_registers[POWER_REG] = SLEEP_BIT;  // we want the chip to start asleep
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

    // check to make sure m_registerPointer is pointing inside the measurement register range
    if ((this->m_registerPointer >= ACCEL_START_REG) && (this->m_registerPointer <= MEASUREMENT_END_REG)) {
        this->updateMeasurements();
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

// saves the new x,y,z rotation values into m_rotation, emits an event log and tells F prime's command dispatcher that
// the command succeeded
void ImuSimulator::SET_ROTATION_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 x, F32 y, F32 z) {
    this->m_rotation[0] = x;
    this->m_rotation[1] = y;
    this->m_rotation[2] = z;
    this->log_ACTIVITY_HI_RotationSet(x, y, z);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void ImuSimulator::SET_ACCELERATION_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 x, F32 y, F32 z) {
    this->m_acceleration[0] = x;
    this->m_acceleration[1] = y;
    this->m_acceleration[2] = z;
    this->log_ACTIVITY_HI_AccelerationSet(x, y, z);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

// check to make sure its awake, then loop through each axis (x,y,z) and convert each physical reading to raw counts
// and write each 16-bit result into its pair of 8-bit register box
void ImuSimulator::updateMeasurements() {
    if ((this->m_registers[POWER_REG] & SLEEP_BIT) != 0) {
        return;
    }
    for (U32 axis = 0; axis < AXIS_COUNT; axis++) {
        const U8 offset = static_cast<U8>(axis * 2);
        this->storeWord(ACCEL_START_REG + offset, this->toCounts(this->m_acceleration[axis], COUNTS_PER_G));
        this->storeWord(GYRO_START_REG + offset, this->toCounts(this->m_rotation[axis], COUNTS_PER_DEG_S));
    }
}

// convert floating point sensor reading (°/s or g) into raw counts and add simulated noise
I16 ImuSimulator::toCounts(F32 value, F32 countsPerUnit) {
    const F32 counts = value * countsPerUnit + static_cast<F32>(this->nextNoise());
    return static_cast<I16>(std::min(std::max(-32768.0F, counts), 32767.0F));  // clamped to I16 range
}

// generates repeatable pseudo-random integer to simulate tiny sensor noise using linear congruential generator (LCG)
I32 ImuSimulator::nextNoise() {
    this->m_noiseState = this->m_noiseState * 1664525U + 1013904223U;
    const U32 range = static_cast<U32>(2 * NOISE_COUNTS + 1);
    return static_cast<I32>((this->m_noiseState >> 16) % range) - NOISE_COUNTS;
}

void ImuSimulator::storeWord(U8 reg, I16 value) {
    const U16 bits = static_cast<U16>(value);
    this->m_registers[reg] = static_cast<U8>(bits >> 8);        // high order bits
    this->m_registers[reg + 1] = static_cast<U8>(bits & 0xFF);  // low order bits
}

}  // namespace ImuFlight
