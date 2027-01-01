// ======================================================================
// \title  ImuManager.cpp
// \author kali
// \brief  cpp file for ImuManager component implementation class
// ======================================================================

#include "ImuFlight/Components/ImuManager/ImuManager.hpp"
#include <cmath>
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

        case ImuState::CALIBRATING:
            calibrate();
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

Drv::I2cStatus ImuManager::applyRanges() {
    Fw::ParamValid valid;
    const GyroRange gyroRange = this->paramGet_GYRO_RANGE(valid);
    const AccelRange accelRange = this->paramGet_ACCEL_RANGE(valid);

    Drv::I2cStatus status = this->writeRegister(GYRO_CONFIG_REG, static_cast<U8>(gyroRange.e << RANGE_SHIFT));
    if (status == Drv::I2cStatus::I2C_OK) {
        status = this->writeRegister(ACCEL_CONFIG_REG, static_cast<U8>(accelRange.e << RANGE_SHIFT));
    }
    if (status == Drv::I2cStatus::I2C_OK) {
        this->m_countsPerDegS = COUNTS_PER_DEG_S / static_cast<F32>(1U << gyroRange.e);
        this->m_countsPerG = COUNTS_PER_G / static_cast<F32>(1U << accelRange.e);
        this->log_ACTIVITY_HI_RangesApplied(gyroRange, accelRange);
    }

    return status;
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

    if (status == Drv::I2cStatus::I2C_OK) {
        status = this->applyRanges();
    }

    if (status != Drv::I2cStatus::I2C_OK) {
        this->log_WARNING_HI_SetupFailed(status);
        this->changeState(ImuState::FAULT);
        return;
    }

    this->clearFailures();
    if (this->m_calibrated) {
        this->changeState(ImuState::RUNNING);
    } else {
        this->startCalibration();
        this->changeState(ImuState::CALIBRATING);
    }
}

bool ImuManager::readSample(U8* bytes) {
    const Drv::I2cStatus status = this->readRegisters(MEASUREMENT_START_REG, bytes, MEASUREMENT_SIZE);
    this->recordRead(status);

    if (status != Drv::I2cStatus::I2C_OK) {
        return false;
    }

    if (this->isFrozen(bytes)) {
        this->enterFault(FaultReason::FROZEN);
        return false;
    }
    return true;
}

// RUNNING STATE
void ImuManager::readSensor() {
    U8 bytes[MEASUREMENT_SIZE] = {};
    if (!this->readSample(bytes)) {
        return;
    }

    if (this->m_recovering) {
        this->m_recovering = false;
        this->log_ACTIVITY_HI_SensorRecovered();
    }

    const Vector3 rawRotation = toVector(&bytes[GYRO_OFFSET], this->m_countsPerDegS);
    const Vector3 rotation = subtract(rawRotation, this->m_gyroOffset);
    const Vector3 acceleration = toVector(&bytes[ACCEL_OFFSET], this->m_countsPerG);

    this->tlmWrite_Acceleration(acceleration);
    this->tlmWrite_Rotation(rotation);
    if (this->isConnected_sampleOut_OutputPort(0)) {
        this->sampleOut_out(0, rotation, acceleration);
    }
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

// add the average 2 vectors
Vector3 ImuManager::add(const Vector3& a, const Vector3& b) {
    return Vector3(a.get_x() + b.get_x(), a.get_y() + b.get_y(), a.get_z() + b.get_z());
}

// ssubtract subtracts 2 vectors
Vector3 ImuManager::subtract(const Vector3& a, const Vector3& b) {
    return Vector3(a.get_x() - b.get_x(), a.get_y() - b.get_y(), a.get_z() - b.get_z());
}

bool ImuManager::isLarge(const Vector3& change) {
    return (std::fabs(change.get_x()) > MAX_CALIBRATION_CHANGE) ||
           (std::fabs(change.get_y()) > MAX_CALIBRATION_CHANGE) || (std::fabs(change.get_z()) > MAX_CALIBRATION_CHANGE);
}

void ImuManager::startCalibration() {
    this->m_calibrationCount = 0;
    this->m_rotationSum = Vector3(0.0F, 0.0F, 0.0F);
}

void ImuManager::calibrate() {
    U8 bytes[MEASUREMENT_SIZE] = {};
    if (!this->readSample(bytes)) {
        return;
    }
    const Vector3 rotation = toVector(&bytes[GYRO_OFFSET], m_countsPerDegS);

    // if this is the first sample, save it in m_firstRotation
    if (this->m_calibrationCount == 0) {
        this->m_firstRotation = rotation;
    }

    // if the difference between rotation and firstRotation is large, restart calibration
    if (isLarge(subtract(rotation, this->m_firstRotation))) {
        this->log_WARNING_LO_CalibrationRestarted();
        this->startCalibration();
        return;
    }

    this->m_rotationSum = add(this->m_rotationSum, rotation);
    this->m_calibrationCount++;

    if (this->m_calibrationCount >= CALIBRATION_SAMPLES) {
        const F32 count = static_cast<F32>(CALIBRATION_SAMPLES);
        this->m_gyroOffset = Vector3(this->m_rotationSum.get_x() / count, this->m_rotationSum.get_y() / count,
                                     this->m_rotationSum.get_z() / count);
        this->m_calibrated = true;
        this->log_ACTIVITY_HI_CalibrationDone(this->m_gyroOffset.get_x(), this->m_gyroOffset.get_y(),
                                              this->m_gyroOffset.get_z());
        this->changeState(ImuState::RUNNING);
    }
}

}  // namespace ImuFlight
