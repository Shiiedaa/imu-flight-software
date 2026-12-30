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

void ImuManagerTester::start() {
    this->sendCmd_START(0, 0);
    this->component.doDispatch();
    this->tick();
}

void ImuManagerTester::testStartAndMeasure() {
    // preload fake sensor bytes
    this->m_registers[0x3F] = 0x40;
    this->m_registers[0x43] = 0x05;
    this->m_registers[0x44] = 0x1E;

    // tick once and confirm we are in OFF state
    this->tick();
    ASSERT_TLM_CurrentState(0, ImuState::OFF);
    ASSERT_TLM_Rotation_SIZE(0);  // confirm 0 measurements are read or published before startup

    // start and check that two stateChanged fired twice (SETUP AND RUNNING).
    // check ASS_EQ to prove that setupSensor() wrote 0 to POWER_REG
    this->start();
    ASSERT_EVENTS_StateChanged_SIZE(2);
    ASSERT_EVENTS_StateChanged(0, ImuState::SETUP);
    ASSERT_EVENTS_StateChanged(1, ImuState::RUNNING);
    ASSERT_EQ(this->m_registers[0x6B], 0x00);

    // tick once while RUNNING, confirm that rotation and acceleration telemetry was written once with vector3
    this->tick();
    ASSERT_TLM_Rotation_SIZE(1);
    ASSERT_TLM_Rotation(0, Vector3(10.0F, 0.0F, 0.0F));
    ASSERT_TLM_Acceleration(0, Vector3(0.0F, 0.0F, 1.0F));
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
        2);  // check that state changed only twice (setup and running) so the second start did nothing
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
    this->start();
    this->tick();

    ASSERT_TLM_Rotation_SIZE(1);
    ASSERT_TLM_Acceleration_SIZE(1);

    this->m_failReads = true;
    this->tick();

    ASSERT_TLM_Rotation_SIZE(1);
    ASSERT_TLM_Acceleration_SIZE(1);
}

}  // namespace ImuFlight
