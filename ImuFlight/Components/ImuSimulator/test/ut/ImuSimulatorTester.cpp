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

U32 ImuSimulatorTester::countFailedReads(U32 reads) {
    U32 failed = 0;
    for (U32 i = 0; i < reads; i++) {
        U8 reg = 0x75;
        U8 value = 0;
        Fw::Buffer writeBuffer(&reg, 1);
        Fw::Buffer readBuffer(&value, 1);
        if (this->invoke_to_writeRead(0, 0x68, writeBuffer, readBuffer) == Drv::I2cStatus::I2C_READ_ERR) {
            failed++;
        }
    }
    return failed;
}

void ImuSimulatorTester::testFailureRate() {
    ASSERT_EQ(this->countFailedReads(1000), 0);  // make sure we start with a 0% failure rate by default

    this->sendCmd_SET_FAILURE_RATE(0, 0, 38);
    ASSERT_EVENTS_FailureRateSet_SIZE(1);
    ASSERT_EVENTS_FailureRateSet(0, 38);
    const U32 failed = this->countFailedReads(1000);
    ASSERT_NEAR(failed, 380, 50);  // confirm event fires with 38 and that 38 % of 1000 reads fail (380 ± 50)

    this->sendCmd_SET_FAILURE_RATE(0, 0, 38);
    ASSERT_EQ(this->countFailedReads(1000),
              failed);  // confirm that calling SET_FAILURE_RATE resets the failure generator's seed, so we get the same
                        // exact failure count this is repeatable contrairement a nextNoise where we want it to be NOT
                        // repeatable

    this->sendCmd_SET_FAILURE_RATE(0, 0, 100);
    ASSERT_EQ(this->countFailedReads(1000), 1000);  // confirm that at 100% everything should fail
}

void ImuSimulatorTester::testFreeze() {
    this->wakeChip();
    I16 first[7] = {};
    this->readWords(0x3B, first, 7);  // read values
    this->sendCmd_FREEZE(0, 0);       // freeze
    ASSERT_EVENTS_SensorFrozen_SIZE(1);
    for (U32 i = 0; i < 20;
         i++) {  // read values again 20 more times and make sure they stayed the same as before after the freeze
        I16 current[7] = {};
        this->readWords(0x3B, current, 7);
        ASSERT_EQ(memcmp(first, current, sizeof(current)), 0);
    }
}

void ImuSimulatorTester::testFailureRateLimit() {
    this->sendCmd_SET_FAILURE_RATE(0, 0, 101);  // set a failure rate of 101% (out of bounds)
    ASSERT_CMD_RESPONSE_SIZE(1);
    ASSERT_CMD_RESPONSE(0, ImuSimulator::OPCODE_SET_FAILURE_RATE, 0,
                        Fw::CmdResponse::VALIDATION_ERROR);  // make sure there is one command response and its an error
    ASSERT_EVENTS_FailureRateRejected_SIZE(1);               // make sure there is one failureRateRejected event
    ASSERT_EQ(this->countFailedReads(100),
              0);  // check that 100 reads give 0 failures meaning that nothing changed after a rejected rate
}

void ImuSimulatorTester::testRestore() {
    // break everything
    this->wakeChip();
    this->sendCmd_FREEZE(0, 0);
    this->sendCmd_SET_FAILURE_RATE(0, 0, 100);
    this->sendCmd_SET_CHIP_ID(0, 0, 0x12);

    // restore
    this->sendCmd_RESTORE(0, 0);
    ASSERT_EVENTS_SensorRestored_SIZE(1);       // check for one SensorRestored event
    ASSERT_EQ(this->countFailedReads(100), 0);  // check that 100 reads give 0  failures

    // read 7 words twice and check that theyre different
    I16 first[7] = {};
    I16 second[7] = {};
    this->readWords(0x3B, first, 7);
    this->readWords(0x3B, second, 7);
    ASSERT_NE(memcmp(first, second, sizeof(second)), 0);

    // read box 0x75 and check that its 0x68
    U8 reg = 0x75;
    U8 value = 0;
    Fw::Buffer writeBuffer(&reg, 1);
    Fw::Buffer readBuffer(&value, 1);
    ASSERT_EQ(this->invoke_to_writeRead(0, 0x68, writeBuffer, readBuffer), Drv::I2cStatus::I2C_OK);
    ASSERT_EQ(value, 0x68);
}

void ImuSimulatorTester::writeRegister(U8 reg, U8 value) {
    U8 message[] = {reg, value};
    Fw::Buffer buffer(message, sizeof(message));
    ASSERT_EQ(this->invoke_to_write(0, 0x68, buffer), Drv::I2cStatus::I2C_OK);
}

void ImuSimulatorTester::testRanges() {
    this->wakeChip();
    this->sendCmd_SET_ROTATION(0, 0, 400.0F, 0.0F, 0.0F);
    this->sendCmd_SET_ACCELERATION(0, 0, 3.0F, 0.0F, 0.0F);

    I16 value = 0;
    this->readWords(0x43, &value, 1);
    ASSERT_EQ(value, 32767);
    this->readWords(0x3B, &value, 1);
    ASSERT_EQ(value, 32767);

    this->writeRegister(0x1B, 0x08);
    this->writeRegister(0x1C, 0x08);

    this->readWords(0x43, &value, 1);
    ASSERT_NEAR(value / 65.5F, 400.0F, 0.2F);
    this->readWords(0x3B, &value, 1);
    ASSERT_NEAR(value / 8192.0F, 3.0F, 0.002F);
}

}  // namespace ImuFlight
