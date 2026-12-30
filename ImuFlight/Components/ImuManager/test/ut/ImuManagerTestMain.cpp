// ======================================================================
// \title  ImuManagerTestMain.cpp
// \author kali
// \brief  cpp file for ImuManager component test main function
// ======================================================================

#include "ImuManagerTester.hpp"

TEST(Nominal, StartAndMeasure) {
    ImuFlight::ImuManagerTester tester;
    tester.testStartAndMeasure();
}

TEST(Nominal, Stop) {
    ImuFlight::ImuManagerTester tester;
    tester.testStop();
}

TEST(Nominal, commandAlwaysAnswer) {
    ImuFlight::ImuManagerTester tester;
    tester.testCommandsAlwaysAnswer();
}

TEST(OffNominal, WrongChipId) {
    ImuFlight::ImuManagerTester tester;
    tester.testWrongChipId();
}

TEST(OffNominal, SetupReadFails) {
    ImuFlight::ImuManagerTester tester;
    tester.testSetupReadFails();
}

TEST(OffNominal, FailedReadKeepsOldData) {
    ImuFlight::ImuManagerTester tester;
    tester.testFailedReadKeepsOldData();
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
