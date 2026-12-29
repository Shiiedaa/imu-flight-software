// ======================================================================
// \title  ImuSimulatorTester.cpp
// \author kali
// \brief  cpp file for ImuSimulator component test harness implementation class
// ======================================================================

#include "ImuSimulatorTester.hpp"

namespace ImuFlight {

// ----------------------------------------------------------------------
// Construction and destruction
// ----------------------------------------------------------------------

ImuSimulatorTester::ImuSimulatorTester()
    : ImuSimulatorGTestBase("ImuSimulatorTester", ImuSimulatorTester::MAX_HISTORY_SIZE), component("ImuSimulator") {
    this->initComponents();
    this->connectPorts();
}

ImuSimulatorTester::~ImuSimulatorTester() {
    this->component.deinit();
}

// ----------------------------------------------------------------------
// Tests
// ----------------------------------------------------------------------

// ImuSimulator is passive so every call runs immediately and does not need doDispatch() to wait in queue
void ImuSimulatorTester::testChipId() {
    U8 reg = 0x75;
    U8 value = 0;
    Fw::Buffer writeBuffer(&reg, 1);
    Fw::Buffer readBuffer(&value, 1);

    ASSERT_EQ(this->invoke_to_writeRead(0, 0x68, writeBuffer, readBuffer), Drv::I2cStatus::I2C_OK);
    ASSERT_EQ(value, 0x68);

    this->sendCmd_SET_CHIP_ID(0, 0, 0x12);
    ASSERT_CMD_RESPONSE_SIZE(1);
    ASSERT_CMD_RESPONSE(0, ImuSimulator::OPCODE_SET_CHIP_ID, 0, Fw::CmdResponse::OK);
    ASSERT_EVENTS_ChipIdSet_SIZE(1);
    ASSERT_EVENTS_ChipIdSet(0, 0x12);

    ASSERT_EQ(this->invoke_to_writeRead(0, 0x68, writeBuffer, readBuffer), Drv::I2cStatus::I2C_OK);
    ASSERT_EQ(value, 0x12);
}

void ImuSimulatorTester::testWriteThenRead() {
    U8 message[] = {0x6B, 0x00, 0x05};
    Fw::Buffer messageBuffer(message, sizeof(message));

    ASSERT_EQ(this->invoke_to_write(0, 0x68, messageBuffer), Drv::I2cStatus::I2C_OK);

    U8 reg = 0x6B;
    U8 values[2] = {0xFF, 0xFF};
    Fw::Buffer writeBuffer(&reg, 1);
    Fw::Buffer readBuffer(values, sizeof(values));
    ASSERT_EQ(this->invoke_to_writeRead(0, 0x68, writeBuffer, readBuffer), Drv::I2cStatus::I2C_OK);
    ASSERT_EQ(values[0], 0x00);
    ASSERT_EQ(values[1], 0x05);
}

void ImuSimulatorTester::testWrongAddress() {
    U8 reg = 0x75;
    U8 value = 0;
    Fw::Buffer writeBuffer(&reg, 1);
    Fw::Buffer readBuffer(&value, 1);

    ASSERT_EQ(this->invoke_to_writeRead(0, 0x50, writeBuffer, readBuffer), Drv::I2cStatus::I2C_ADDRESS_ERR);
    ASSERT_EQ(value, 0);
}

void ImuSimulatorTester::testEmptyWrite() {
    U8 reg = 0x75;
    Fw::Buffer writeBuffer(&reg, 0);

    ASSERT_EQ(this->invoke_to_write(0, 0x68, writeBuffer), Drv::I2cStatus::I2C_WRITE_ERR);
}

}  // namespace ImuFlight
