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

    // return error if we want the read to fail on purpose (for testing purposes)
    if (this->shouldFailRead()) {
        return Drv::I2cStatus::I2C_READ_ERR;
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

// reject the new failure rate if above 100% or set it if its accepted
void ImuSimulator::SET_FAILURE_RATE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 percent) {
    if (percent > MAX_PERCENT) {
        this->log_WARNING_LO_FailureRateRejected(percent);
        this->cmdResponse_out(opCode, cmdSeq,
                              Fw::CmdResponse::VALIDATION_ERROR);  // command says no and nothing changes
        return;
    }

    this->m_failurePercent = percent;
    this->m_failureState = FAILURE_SEED;
    this->log_ACTIVITY_HI_FailureRateSet(percent);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

// turn on artificial frozen sensor
void ImuSimulator::FREEZE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->m_frozen = true;
    this->log_ACTIVITY_HI_SensorFrozen();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

// restore everything
void ImuSimulator::RESTORE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->m_frozen = false;
    this->m_failurePercent = 0;
    this->m_registers[WHO_AM_I_REG] = DEFAULT_CHIP_ID;  // m_registers[ which box ] = what goes in it
    this->log_ACTIVITY_HI_SensorRestored();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

//--------------------------------------------------------------------------------------------------------------------------------

U32 ImuSimulator::nextRandom(U32& state) {
    state = state * 1664525U + 1013904223U;
    return state >> 16;
}

// check to make sure its awake, then loop through each axis (x,y,z) and convert each physical reading to raw counts
// and write each 16-bit result into its pair of 8-bit register box
void ImuSimulator::updateMeasurements() {
    if (this->m_frozen || ((this->m_registers[POWER_REG] & SLEEP_BIT) !=
                           0)) {  // a frozen sensor and a sleeping sensor should stop updating
        return;
    }

    // Divide base accel counts/g by 2^range (1, 2, 4, 8) for the selected full-scale range.
    const F32 countsPerG = COUNTS_PER_G / static_cast<F32>(1U << this->readRange(ACCEL_CONFIG_REG));

    // Divide base gyro counts/(deg/s) by 2^range (1, 2, 4, 8) for the selected full-scale range.
    const F32 countsPerDegS = COUNTS_PER_DEG_S / static_cast<F32>(1U << this->readRange(GYRO_CONFIG_REG));

    for (U32 axis = 0; axis < AXIS_COUNT; axis++) {
        const U8 offset = static_cast<U8>(axis * 2);
        this->storeWord(ACCEL_START_REG + offset, this->toCounts(this->m_acceleration[axis], countsPerG));
        this->storeWord(GYRO_START_REG + offset, this->toCounts(this->m_rotation[axis], countsPerDegS));
    }
}

// convert floating point sensor reading (°/s or g) into raw counts and add simulated noise
I16 ImuSimulator::toCounts(F32 value, F32 countsPerUnit) {
    const F32 counts = value * countsPerUnit + static_cast<F32>(this->nextNoise());
    return static_cast<I16>(std::min(std::max(-32768.0F, counts), 32767.0F));  // clamped to I16 range
}

// generates repeatable pseudo-random integer to simulate tiny sensor noise
I32 ImuSimulator::nextNoise() {
    const U32 range = static_cast<U32>(2 * NOISE_COUNTS + 1);
    return static_cast<I32>(this->nextRandom(this->m_noiseState) % range) - NOISE_COUNTS;
}

void ImuSimulator::storeWord(U8 reg, I16 value) {
    const U16 bits = static_cast<U16>(value);
    this->m_registers[reg] = static_cast<U8>(bits >> 8);        // high order bits
    this->m_registers[reg + 1] = static_cast<U8>(bits & 0xFF);  // low order bits
}

bool ImuSimulator::shouldFailRead() {
    U32 number = (nextRandom(this->m_failureState) % 100);

    if (number >= this->m_failurePercent) {
        return false;
    }

    return true;
}

U32 ImuSimulator::readRange(U8 reg) {
    return (this->m_registers[reg] >> RANGE_SHIFT) & RANGE_MASK;
}

}  // namespace ImuFlight
