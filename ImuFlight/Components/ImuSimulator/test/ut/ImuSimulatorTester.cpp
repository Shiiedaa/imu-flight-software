// ======================================================================
// \title  ImuSimulatorTester.cpp
// \author kali
// \brief  cpp file for ImuSimulator component test harness implementation class
// ======================================================================

#include "ImuSimulatorTester.hpp"
#include <cstring>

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

void ImuSimulatorTester::wakeChip() {
    U8 message[] = {0x6B, 0x00};
    Fw::Buffer messageBuffer(message, sizeof(message));
    ASSERT_EQ(this->invoke_to_write(0, 0x68, messageBuffer),
              Drv::I2cStatus::I2C_OK);  // clear sleep bit by setting 0x6B to 0
}

// combined I2C write-then-read and stich each adjacent raw byte pair into a signed 16-bit integer
void ImuSimulatorTester::readWords(U8 startReg, I16* words, U32 count) {
    U8 bytes[14] = {};
    ASSERT_LE(count * 2, sizeof(bytes));
    Fw::Buffer writeBuffer(&startReg, 1);
    Fw::Buffer readBuffer(bytes, count * 2);
    ASSERT_EQ(this->invoke_to_writeRead(0, 0x68, writeBuffer, readBuffer), Drv::I2cStatus::I2C_OK);
    for (U32 i = 0; i < count; i++) {
        words[i] = static_cast<I16>((bytes[2 * i] << 8) | bytes[2 * i + 1]);
    }
}

void ImuSimulatorTester::testMotion() {
    this->wakeChip();
    this->sendCmd_SET_ROTATION(0, 0, 10.0F, 0.0F, -20.0F);
    ASSERT_CMD_RESPONSE_SIZE(1);
    ASSERT_EVENTS_RotationSet_SIZE(1);  // confirm the rotationSet event fired once

    I16 rotation[3] = {};
    this->readWords(0x43, rotation, 3);

    // 131.0F is the gyroscope's scale factor
    ASSERT_NEAR(rotation[0] / 131.0F, 10.0F, 0.1F);
    ASSERT_NEAR(rotation[1] / 131.0F, 0.0F, 0.1F);
    ASSERT_NEAR(rotation[2] / 131.0F, -20.0F, 0.1F);
}

void ImuSimulatorTester::testNoise() {
    this->wakeChip();
    I16 previous[7] = {};
    this->readWords(0x3B, previous, 7);
    for (U32 i = 0; i < 100; i++) {
        I16 current[7] = {};
        this->readWords(0x3B, current, 7);
        ASSERT_NE(memcmp(previous, current, sizeof(current)),
                  0);  // make sure previous 7 values and current 7 values are not the same
        memcpy(previous, current, sizeof(current));
    }
}

void ImuSimulatorTester::testAcceleration() {
    this->wakeChip();
    this->sendCmd_SET_ACCELERATION(0, 0, 0.5F, 0.0F, -1.0F);

    I16 acceleration[3] = {};
    this->readWords(0x3B, acceleration, 3);

    ASSERT_NEAR(acceleration[0] / 16384.0F, 0.5F, 0.001F);
    ASSERT_NEAR(acceleration[1] / 16384.0F, 0.0F, 0.001F);
    ASSERT_NEAR(acceleration[2] / 16384.0F, -1.0F, 0.001F);
}

// dont wake up chip but still set rotation and read to make sure they are still 0 because the chip isnt awake
void ImuSimulatorTester::testAsleep() {
    this->sendCmd_SET_ROTATION(0, 0, 10.0F, 10.0F, 10.0F);

    I16 rotation[3] = {};
    this->readWords(0x43, rotation, 3);

    for (U32 i = 0; i < 3; i++) {
        ASSERT_EQ(rotation[i], 0);
    }
}

}  // namespace ImuFlight
