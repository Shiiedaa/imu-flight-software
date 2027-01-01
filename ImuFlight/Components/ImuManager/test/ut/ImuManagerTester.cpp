// ======================================================================
// \title  ImuManagerTester.cpp
// \author kali
// \brief  cpp file for ImuManager component test harness implementation class
// ======================================================================

#include "ImuManagerTester.hpp"

namespace ImuFlight {

// ----------------------------------------------------------------------
// Construction and destruction
// ----------------------------------------------------------------------

ImuManagerTester::ImuManagerTester()
    : ImuManagerGTestBase("ImuManagerTester", ImuManagerTester::MAX_HISTORY_SIZE), component("ImuManager") {
    this->initComponents();
    this->connectPorts();
    this->m_registers[0x75] = 0x68;
    this->m_registers[0x6B] = 0x40;
}

ImuManagerTester::~ImuManagerTester() {
    this->component.deinit();
}
// ----------------------------------------------------------------------
// Tests
// ----------------------------------------------------------------------

// ----------------------------------------------------------------------
// Lightweight fake I2C chip
// ----------------------------------------------------------------------
Drv::I2cStatus ImuManagerTester::from_i2cWrite_handler(FwIndexType portNum, U32 addr, Fw::Buffer& serBuffer) {
    const U8* const data = serBuffer.getData();
    this->m_registers[data[0]] = data[1];
    return Drv::I2cStatus::I2C_OK;
}

Drv::I2cStatus ImuManagerTester::from_i2cWriteRead_handler(FwIndexType portNum,
                                                           U32 addr,
                                                           Fw::Buffer& writeBuffer,
                                                           Fw::Buffer& readBuffer) {
    if (this->m_failReads) {
        return Drv::I2cStatus::I2C_READ_ERR;
    }
    if (!this->m_frozen) {
        this->m_registers[0x42]++;
    }
    const U8 startReg = writeBuffer.getData()[0];
    for (FwSizeType i = 0; i < readBuffer.getSize(); i++) {
        readBuffer.getData()[i] = this->m_registers[startReg + i];
    }
    return Drv::I2cStatus::I2C_OK;
}

// ----------------------------------------------------------------------

void ImuManagerTester::tick() {
    this->invoke_to_run(0, 0);  // push run port into the ImuManager's message queue
    this->component.doDispatch();
}

void ImuManagerTester::ticks(U32 count) {
    for (U32 i = 0; i < count; i++) {
        this->tick();
    }
}

// tick several times
void ImuManagerTester::start() {
    this->sendCmd_START(0, 0);
    this->component.doDispatch();
    this->tick();
}

// set a reading to failed (true or false), this once and set it back to false (meaning didnt fail)
void ImuManagerTester::readOnce(bool failed) {
    this->m_failReads = failed;
    this->tick();
    this->m_failReads = false;
}

// make 5 bad reads on purpose to break the sensor
void ImuManagerTester::breakSensor() {
    this->startRunning();
    this->m_failReads = true;
    this->ticks(5);
    ASSERT_EVENTS_StateChanged(0, ImuState::FAULT);
    this->clearHistory();
}

void ImuManagerTester::startRunning() {
    this->start();
    this->ticks(50);
    ASSERT_EVENTS_StateChanged(2, ImuState::RUNNING);
    this->clearHistory();
}

void ImuManagerTester::setRotationX(I16 counts) {
    this->m_registers[0x43] = static_cast<U8>(static_cast<U16>(counts) >> 8);
    this->m_registers[0x44] = static_cast<U8>(counts & 0xFF);
}

// ----------------------------TESTS------------------------------------------

void ImuManagerTester::testStartAndMeasure() {
    // tick once and confirm we are in OFF state
    this->tick();
    ASSERT_TLM_CurrentState(0, ImuState::OFF);
    ASSERT_TLM_Rotation_SIZE(0);  // confirm 0 measurements are read or published before startup

    // start and check that two stateChanged fired twice (SETUP AND CALIBRATING).
    // check ASS_EQ to prove that setupSensor() wrote 0 to POWER_REG
    this->start();
    ASSERT_EVENTS_StateChanged_SIZE(2);
    ASSERT_EVENTS_StateChanged(0, ImuState::SETUP);
    ASSERT_EVENTS_StateChanged(1, ImuState::CALIBRATING);
    ASSERT_EQ(this->m_registers[0x6B], 0x00);

    this->ticks(50);
    ASSERT_EVENTS_StateChanged(2, ImuState::RUNNING);
    ASSERT_TLM_Rotation_SIZE(0);

    // tick once while RUNNING, confirm that rotation and acceleration telemetry was written once with vector3
    this->m_registers[0x3F] = 0x40;
    this->setRotationX(1310);
    this->tick();
    ASSERT_TLM_Rotation_SIZE(1);
    ASSERT_TLM_Rotation(0, Vector3(10.0F, 0.0F, 0.0F));
    ASSERT_TLM_Acceleration(0, Vector3(0.0F, 0.0F, 1.0F));
    ASSERT_EVENTS_SensorRecovered_SIZE(0);
}

// give the wrong chip and start. check that wrongChipId event fires once and the stateChanged event fires as well to go
// into FAULT.
//  check to make sure we still have the old value
void ImuManagerTester::testWrongChipId() {
    this->m_registers[0x75] = 0x12;
    this->start();
    ASSERT_EVENTS_WrongChipId_SIZE(1);
    ASSERT_EVENTS_WrongChipId(0, 0x12);
    ASSERT_EVENTS_StateChanged(1, ImuState::FAULT);
    ASSERT_EQ(this->m_registers[0x6B], 0x40);
}

// start and stop, check that stateChanged at position 2 is OFF. check that the chip is asleep. tick once, and check
// that rotation still has size 0
void ImuManagerTester::testStop() {
    this->start();
    this->sendCmd_STOP(0, 0);
    this->component.doDispatch();

    ASSERT_EVENTS_StateChanged(2, ImuState::OFF);
    ASSERT_EQ(this->m_registers[0x6B], 0x40);

    this->tick();
    ASSERT_TLM_Rotation_SIZE(0);
}

void ImuManagerTester::testCommandsAlwaysAnswer() {
    this->sendCmd_STOP(0, 0);
    this->component.doDispatch();

    ASSERT_CMD_RESPONSE_SIZE(1);

    this->start();
    this->start();
    ASSERT_CMD_RESPONSE_SIZE(3);

    ASSERT_EVENTS_StateChanged_SIZE(
        2);  // check that state changed only twice (setup and calibrating) so the second start did nothing
}

// manually turn on fail reads and check that there is a setupFailure as well as the state is now in FAULT
void ImuManagerTester::testSetupReadFails() {
    this->m_failReads = true;
    this->start();

    ASSERT_EVENTS_SetupFailed_SIZE(1);
    ASSERT_EVENTS_SetupFailed(0, Drv::I2cStatus::I2C_READ_ERR);
    ASSERT_EVENTS_StateChanged(1, ImuState::FAULT);
}

// start and tick once and check that rotation size should be 1, throw a fail read and tick again. rotation and
// acceleeration should both still be 1
void ImuManagerTester::testFailedReadKeepsOldData() {
    this->startRunning();
    this->tick();

    ASSERT_TLM_Rotation_SIZE(1);
    ASSERT_TLM_Acceleration_SIZE(1);

    this->m_failReads = true;
    this->tick();

    ASSERT_TLM_Rotation_SIZE(1);
    ASSERT_TLM_Acceleration_SIZE(1);
    ASSERT_from_sampleOut_SIZE(1);
}

void ImuManagerTester::testFiveFailedReads() {
    // go through 5 readings and make 4 of them fail, check to make sure we emit 4 readFiled events but not sensorFault
    // event because its less than 5
    this->start();
    for (U32 i = 0; i < 4; i++) {
        this->readOnce(true);
    }
    ASSERT_EVENTS_ReadFailed_SIZE(4);
    ASSERT_EVENTS_SensorFault_SIZE(0);

    // read a 5th failedRead , this one should cause a sensorFault because its 5 bad reads in a row
    this->readOnce(true);
    ASSERT_EVENTS_ReadFailed_SIZE(5);
    ASSERT_EVENTS_SensorFault_SIZE(1);
    ASSERT_EVENTS_SensorFault(0, FaultReason::FAILED_IN_A_ROW);
    ASSERT_EVENTS_StateChanged(2, ImuState::FAULT);

    // read again, we are now in FAULT so it should stay the same and wont update because it wont read
    this->readOnce(true);
    ASSERT_EVENTS_ReadFailed_SIZE(5);
    ASSERT_EVENTS_SensorFault_SIZE(1);
}

void ImuManagerTester::testTooManyFailedReads() {
    // make a read fail on purpose if its divisible by 2 to get alternating failed readings, check to make sure we got
    // 10 ReadFailed events but not sensor fault
    this->start();
    for (U32 i = 0; i < 20; i++) {
        this->readOnce(i % 2 == 0);
    }
    ASSERT_EVENTS_ReadFailed_SIZE(10);
    ASSERT_EVENTS_SensorFault_SIZE(0);

    // the 11th bad reading emits a sensorFault event and causes the system to go into FAULT STATE
    this->readOnce(true);
    ASSERT_EVENTS_SensorFault_SIZE(1);
    ASSERT_EVENTS_SensorFault(0, FaultReason::TOO_MANY_FAILED);
    ASSERT_EVENTS_StateChanged(2, ImuState::FAULT);
}

// get 4 failed reads, 1 good read then 4 more failed reads, there shouln't be a sensorFault because they are not 5 in a
// row
void ImuManagerTester::testGoodReadResetsRow() {
    this->start();
    for (U32 i = 0; i < 4; i++) {
        this->readOnce(true);
    }

    this->readOnce(false);

    for (U32 j = 0; j < 4; j++) {
        this->readOnce(true);
    }

    ASSERT_EVENTS_ReadFailed_SIZE(8);
    ASSERT_EVENTS_SensorFault_SIZE(0);
}

void ImuManagerTester::testOldFailuresForgotten() {
    // 20 alternating reads
    this->start();
    for (U32 i = 0; i < 20; i++) {
        this->readOnce(i % 2 == 0);
    }

    // 50 good reads
    for (U32 j = 0; j < 50; j++) {
        this->readOnce(false);
    }

    for (U32 k = 0; k < 20; k++) {
        this->readOnce(k % 2 == 0);
    }

    ASSERT_EVENTS_ReadFailed_SIZE(20);
    ASSERT_EVENTS_SensorFault_SIZE(0);
}

// get 4 failed readings, dispatch (it should reset), then 4 more failed readings. we expect to see no sensorFault
// because STOP then START resets the count
void ImuManagerTester::testRestartClearsFailures() {
    this->start();
    for (U32 i = 0; i < 6; i++) {
        this->readOnce(i % 2 == 0);
    }

    for (U32 j = 0; j < 4; j++) {
        this->readOnce(true);
    }

    this->sendCmd_STOP(0, 0);
    this->component.doDispatch();

    this->start();
    for (U32 k = 0; k < 4; k++) {
        this->readOnce(true);
    }

    ASSERT_EVENTS_SensorFault_SIZE(0);
}

// break sensor and tick 9 times which is exactly one tick before the system retries, make sure that every 10 ticks
// setupFailed triggers once
void ImuManagerTester::testRetriesEverySecond() {
    this->breakSensor();

    this->ticks(9);
    ASSERT_EVENTS_SetupFailed_SIZE(0);
    this->tick();
    ASSERT_EVENTS_SetupFailed_SIZE(1);

    this->ticks(9);
    ASSERT_EVENTS_SetupFailed_SIZE(1);
    this->tick();
    ASSERT_EVENTS_SetupFailed_SIZE(2);

    ASSERT_EVENTS_SensorRecovered_SIZE(0);
}

void ImuManagerTester::testRecoversFromFault() {
    this->breakSensor();

    // Simulate power loss putting the chip back into sleep mode (bit 6 = 0x40)
    this->m_registers[0x6B] = 0x40;

    // Repair the bus/sensor so I2C transfers succeed again
    this->m_failReads = false;
    this->ticks(10);

    ASSERT_EVENTS_StateChanged_SIZE(2);  // after we repair the sensor we should see 2 state changes : SETUP and RUNNING
    ASSERT_EVENTS_StateChanged(0, ImuState::SETUP);
    ASSERT_EVENTS_StateChanged(1, ImuState::RUNNING);
    ASSERT_EVENTS_SensorRecovered_SIZE(0);

    ASSERT_EQ(this->m_registers[0x6B], 0x00);
    this->ticks(1);
    ASSERT_EVENTS_SensorRecovered_SIZE(1);
    ASSERT_TLM_Rotation_SIZE(1);
}

void ImuManagerTester::testStopEndsRetries() {
    this->breakSensor();
    this->sendCmd_STOP(0, 0);
    this->component.doDispatch();

    this->ticks(20);
    ASSERT_EVENTS_StateChanged_SIZE(1);  // after STOP it should change once and be OFF
    ASSERT_EVENTS_StateChanged(0, ImuState::OFF);

    this->m_failReads = false;
    this->start();

    ASSERT_EVENTS_StateChanged(2, ImuState::RUNNING);
    ASSERT_EVENTS_SensorRecovered_SIZE(0);
}

void ImuManagerTester::testFrozenSensor() {
    this->start();
    this->ticks(30);
    ASSERT_EVENTS_SensorFault_SIZE(0);

    // before 19 ticks there shouldnt be a sensor fault. 19 because the last good sample before the freeze is identical
    // too so it counts as number 1
    this->m_frozen = true;
    this->ticks(18);
    ASSERT_EVENTS_SensorFault_SIZE(0);

    this->tick();
    ASSERT_EVENTS_SensorFault_SIZE(1);
    ASSERT_EVENTS_SensorFault(0, FaultReason::FROZEN);
    ASSERT_EVENTS_StateChanged(2, ImuState::FAULT);
}

void ImuManagerTester::testStillFrozenAfterRetry() {
    this->startRunning();
    this->ticks(1);

    this->m_frozen = true;
    this->ticks(19);
    ASSERT_EVENTS_SensorFault_SIZE(1);  // expect 1 sensorFault after 19 ticks of frozen sensor

    this->clearHistory();
    this->ticks(11);
    ASSERT_EVENTS_SensorFault_SIZE(1);
    ASSERT_EVENTS_SensorFault(0, FaultReason::FROZEN);
    ASSERT_EVENTS_SensorRecovered_SIZE(0);
    ASSERT_TLM_Rotation_SIZE(0);  // rotation size of 0 meaning no old data got out

    this->m_frozen = false;
    this->ticks(11);
    ASSERT_EVENTS_SensorRecovered_SIZE(1);
    ASSERT_TLM_Rotation_SIZE(1);

    this->ticks(1);
    ASSERT_EVENTS_SensorRecovered_SIZE(1);  // make sure recovered is sent only once, not with every sample
    ASSERT_TLM_Rotation_SIZE(2);
}

void ImuManagerTester::testCalibration() {
    this->setRotationX(786);
    this->start();
    this->ticks(25);
    this->setRotationX(1048);
    this->ticks(24);
    ASSERT_EVENTS_CalibrationDone_SIZE(0);

    this->tick();
    ASSERT_EVENTS_CalibrationDone_SIZE(1);
    ASSERT_EVENTS_CalibrationDone(0, 7.0F, 0.0F, 0.0F);

    this->setRotationX(2227);
    this->tick();
    ASSERT_TLM_Rotation(0, Vector3(10.0F, 0.0F, 0.0F));
    ASSERT_from_sampleOut(0, Vector3(10.0F, 0.0F, 0.0F), Vector3(0.0F, 0.0F, 0.0F));
}

void ImuManagerTester::testMovedDuringCalibration() {
    this->start();
    this->ticks(30);
    this->setRotationX(655);
    this->tick();
    ASSERT_EVENTS_CalibrationRestarted_SIZE(0);

    this->setRotationX(656);
    this->tick();
    ASSERT_EVENTS_CalibrationRestarted_SIZE(1);

    this->setRotationX(131);
    this->ticks(49);
    ASSERT_EVENTS_CalibrationDone_SIZE(0);
    this->tick();
    ASSERT_EVENTS_CalibrationDone(0, 1.0F, 0.0F, 0.0F);
}

void ImuManagerTester::testOffsetReusedAfterFault() {
    this->setRotationX(131);
    this->startRunning();

    this->m_failReads = true;
    this->ticks(5);

    this->m_failReads = false;
    this->clearHistory();

    this->setRotationX(1441);
    this->ticks(11);

    ASSERT_EVENTS_StateChanged_SIZE(2);
    ASSERT_EVENTS_StateChanged(1, ImuState::RUNNING);
    ASSERT_EVENTS_CalibrationDone_SIZE(0);
    ASSERT_TLM_Rotation(0, Vector3(10.0F, 0.0F, 0.0F));
}

void ImuManagerTester::testFaultDuringCalibration() {
    this->setRotationX(393);
    this->start();
    this->ticks(30);

    this->m_failReads = true;
    this->ticks(5);
    ASSERT_EVENTS_ReadFailed_SIZE(5);
    ASSERT_EVENTS_StateChanged(2, ImuState::FAULT);

    this->m_failReads = false;
    this->setRotationX(131);
    this->ticks(10);
    ASSERT_EVENTS_StateChanged(4, ImuState::CALIBRATING);

    this->ticks(49);
    ASSERT_EVENTS_CalibrationDone_SIZE(0);
    this->ticks(1);
    ASSERT_EVENTS_CalibrationDone_SIZE(1);
    ASSERT_EVENTS_CalibrationDone(0, 1.0F, 0.0F, 0.0F);
}

void ImuManagerTester::testRanges() {
    this->paramSet_GYRO_RANGE(GyroRange::DEG_500, Fw::ParamValid::VALID);
    this->paramSet_ACCEL_RANGE(AccelRange::G_8, Fw::ParamValid::VALID);
    this->component.loadParameters();

    this->start();
    ASSERT_EQ(this->m_registers[0x1B], 0x08);
    ASSERT_EQ(this->m_registers[0x1C], 0x10);
    ASSERT_EVENTS_RangesApplied(0, GyroRange::DEG_500, AccelRange::G_8);

    this->ticks(50);
    this->setRotationX(655);
    this->m_registers[0x3F] = 0x10;
    this->tick();
    ASSERT_TLM_Rotation(0, Vector3(10.0F, 0.0F, 0.0F));
    ASSERT_TLM_Acceleration(0, Vector3(0.0F, 0.0F, 1.0F));
}

void ImuManagerTester::testRangeChangeWaitsForSetup() {
    this->startRunning();
    this->setRotationX(1310);

    this->paramSet_GYRO_RANGE(GyroRange::DEG_500, Fw::ParamValid::VALID);
    this->paramSend_GYRO_RANGE(0, 0);

    this->tick();
    ASSERT_EQ(this->m_registers[0x1B], 0x00);
    ASSERT_TLM_Rotation(0, Vector3(10.0F, 0.0F, 0.0F));

    this->sendCmd_STOP(0, 0);
    this->component.doDispatch();
    this->start();
    this->tick();

    ASSERT_EQ(this->m_registers[0x1B], 0x08);
    ASSERT_TLM_Rotation(1, Vector3(20.0F, 0.0F, 0.0F));
}

}  // namespace ImuFlight
