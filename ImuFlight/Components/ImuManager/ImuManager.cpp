// ======================================================================
// \title  ImuManager.cpp
// \author kali
// \brief  cpp file for ImuManager component implementation class
// ======================================================================

#include "ImuFlight/Components/ImuManager/ImuManager.hpp"
#include <cstring>

namespace ImuFlight {

// ----------------------------------------------------------------------
// Component construction and destruction
// ----------------------------------------------------------------------

ImuManager::ImuManager(const char* const compName) : ImuManagerComponentBase(compName) {}

ImuManager::~ImuManager() {}

// ----------------------------------------------------------------------
// Handler implementations for typed input ports
// ----------------------------------------------------------------------

void ImuManager::run_handler(FwIndexType portNum, U32 context) {
    switch (this->m_state) {
        case ImuState::SETUP:
            setUpSensor();
            break;

        case ImuState::RUNNING:
            readSensor();
            break;

        case ImuState::FAULT:
            retrySetup();
            break;

        default:
            break;
    }
    this->tlmWrite_CurrentState(this->m_state);  // update telemetry to show new state
}

// ----------------------------------------------------------------------
// Handler implementations for commands
// ----------------------------------------------------------------------

void ImuManager::START_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    if (this->m_state == ImuState::OFF) {
        this->changeState(ImuState::SETUP);
    }
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void ImuManager::STOP_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    if (this->m_state != ImuState::OFF) {
        this->writeRegister(POWER_REG, SLEEP_VALUE);  // put the IMU to sleep
        this->changeState(ImuState::OFF);
    }
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

// change state and emit an event log | ALWAYS change state through this function so ground never misses a change
void ImuManager::changeState(ImuState::T newState) {
    this->m_state = newState;
    this->log_ACTIVITY_HI_StateChanged(newState);

    if (newState == ImuState::FAULT) {
        this->m_ticksInFault = 0;
        this->m_recovering = true;

    } else if (newState == ImuState::OFF) {
        this->m_recovering = false;
    }
}

// did this in the simulator too but now from the other side
Drv::I2cStatus ImuManager::writeRegister(U8 reg, U8 value) {
    U8 message[] = {reg, value};
    Fw::Buffer writeBuffer(message, sizeof(message));
    return this->i2cWrite_out(0, DEVICE_ADDRESS, writeBuffer);
}

// did this in the simulator too but now from the other side
Drv::I2cStatus ImuManager::readRegisters(U8 startReg, U8* bytes, U32 count) {
    Fw::Buffer writeBuffer(&startReg, 1);
    Fw::Buffer readBuffer(bytes, count);
    return this->i2cWriteRead_out(0, DEVICE_ADDRESS, writeBuffer, readBuffer);
}

// SETUP STATE
void ImuManager::setUpSensor() {
    U8 chipId = 0;

    // go to FAULT state if the chipId is wrong
    Drv::I2cStatus status = this->readRegisters(WHO_AM_I_REG, &chipId, 1);
    if ((status == Drv::I2cStatus::I2C_OK) && (chipId != EXPECTED_CHIP_ID)) {
        this->log_WARNING_HI_WrongChipId(chipId);
        this->changeState(ImuState::FAULT);
        return;
    }
    // overwrite status with the wake write status, if it failed we go back to FAULT if not we go to RUNNING state
    if (status == Drv::I2cStatus::I2C_OK) {
        status = this->writeRegister(POWER_REG, WAKE_VALUE);
    }
    if (status != Drv::I2cStatus::I2C_OK) {
        this->log_WARNING_HI_SetupFailed(status);
        this->changeState(ImuState::FAULT);
        return;
    }
    this->clearFailures();
    this->changeState(ImuState::RUNNING);
}

// RUNNING STATE
void ImuManager::readSensor() {
    U8 bytes[MEASUREMENT_SIZE] = {};
    // If status is OK, convert raw bytes and write acceleration and rotation telemetry (no-op on error)
    const Drv::I2cStatus status = this->readRegisters(MEASUREMENT_START_REG, bytes, MEASUREMENT_SIZE);
    this->recordRead(status);
    if (status != Drv::I2cStatus::I2C_OK) {
        return;
    }
    if (this->isFrozen(bytes)) {
        this->enterFault(FaultReason::FROZEN);
        return;
    }
    if (this->m_recovering) {
        this->m_recovering = false;
        this->log_ACTIVITY_HI_SensorRecovered();
    }
    this->tlmWrite_Acceleration(toVector(&bytes[0], COUNTS_PER_G));
    this->tlmWrite_Rotation(toVector(&bytes[GYRO_OFFSET], COUNTS_PER_DEG_S));
}

// convert 6 raw bytes in memory into 3 axis vector3 of floats
Vector3 ImuManager::toVector(const U8* bytes, F32 countsPerUnit) {
    F32 values[3] = {};
    for (U32 axis = 0; axis < 3; axis++) {
        const I16 counts = static_cast<I16>((bytes[2 * axis] << 8) | bytes[2 * axis + 1]);
        values[axis] = static_cast<F32>(counts) / countsPerUnit;
    }
    return Vector3(values[0], values[1], values[2]);
}

// call this to emit a warning and enter FAULT state (needs a reason)
void ImuManager::enterFault(FaultReason::T reason) {
    this->log_WARNING_HI_SensorFault(reason);
    this->changeState(ImuState::FAULT);
}

void ImuManager::clearFailures() {
    this->m_failedInARow = 0;
    this->m_recentFailures.reset();
}

//
void ImuManager::recordRead(Drv::I2cStatus status) {
    const bool failed = (status != Drv::I2cStatus::I2C_OK);

    this->m_recentFailures <<= 1;
    this->m_recentFailures[0] = failed;

    if (!failed) {
        this->m_failedInARow = 0;
        return;
    }

    this->m_failedInARow++;
    this->log_WARNING_LO_ReadFailed(status);  // send a warning after every failed read

    if (this->m_failedInARow >= MAX_FAILED_IN_A_ROW) {
        this->enterFault(FaultReason::FAILED_IN_A_ROW);

    } else if (this->m_recentFailures.count() > MAX_FAILED_IN_WINDOW) {
        this->enterFault(FaultReason::TOO_MANY_FAILED);
    }
}

void ImuManager::retrySetup() {
    this->m_ticksInFault++;

    if (this->m_ticksInFault >= RETRY_TICKS) {
        this->changeState(ImuState::SETUP);
        this->setUpSensor();
    }
}

bool ImuManager::isFrozen(const U8* samples) {
    // if the last sample and the current sample are the same, increment identicalSamples
    if (std::memcmp(samples, this->m_lastSample, sizeof(this->m_lastSample)) == 0) {
        this->m_identicalSamples++;
    } else {
        std::memcpy(this->m_lastSample, samples,
                    sizeof(this->m_lastSample));  // otherwise make this the first identical sample
        this->m_identicalSamples = 1;
    }

    return this->m_identicalSamples >= MAX_IDENTICAL_SAMPLES;
}

}  // namespace ImuFlight
