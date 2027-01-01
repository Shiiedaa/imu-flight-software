// ======================================================================
// \title  ImuSimulatorTestMain.cpp
// \author kali
// \brief  cpp file for ImuSimulator component test main function
// ======================================================================

#include "ImuSimulatorTester.hpp"

TEST(Nominal, ChipId) {
    ImuFlight::ImuSimulatorTester tester;
    tester.testChipId();
}

TEST(Nominal, WriteThenRead) {
    ImuFlight::ImuSimulatorTester tester;
    tester.testWriteThenRead();
}

TEST(OffNominal, WrongAddress) {
    ImuFlight::ImuSimulatorTester tester;
    tester.testWrongAddress();
}

TEST(OffNominal, EmptyWrite) {
    ImuFlight::ImuSimulatorTester tester;
    tester.testEmptyWrite();
}

TEST(Nominal, Motion) {
    ImuFlight::ImuSimulatorTester tester;
    tester.testMotion();
}

TEST(Nominal, Acceleration) {
    ImuFlight::ImuSimulatorTester tester;
    tester.testAcceleration();
}

TEST(Nominal, Noise) {
    ImuFlight::ImuSimulatorTester tester;
    tester.testNoise();
}

TEST(Nominal, Asleep) {
    ImuFlight::ImuSimulatorTester tester;
    tester.testAsleep();
}

TEST(Nominal, Ranges) {
    ImuFlight::ImuSimulatorTester tester;
    tester.testRanges();
}

TEST(OffNominal, FailureRate) {
    ImuFlight::ImuSimulatorTester tester;
    tester.testFailureRate();
}

TEST(OffNominal, FailureRateLimit) {
    ImuFlight::ImuSimulatorTester tester;
    tester.testFailureRateLimit();
}

TEST(OffNominal, Freeze) {
    ImuFlight::ImuSimulatorTester tester;
    tester.testFreeze();
}

TEST(Offnominal, Restore) {
    ImuFlight::ImuSimulatorTester tester;
    tester.testRestore();
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
