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

TEST(Nominal, calibration) {
    ImuFlight::ImuManagerTester tester;
    tester.testCalibration();
}

TEST(Nominal, Ranges) {
    ImuFlight::ImuManagerTester tester;
    tester.testRanges();
}

TEST(Nominal, RangeChangeWaitsForSetup) {
    ImuFlight::ImuManagerTester tester;
    tester.testRangeChangeWaitsForSetup();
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

TEST(OffNominal, FiveFailedReads) {
    ImuFlight::ImuManagerTester tester;
    tester.testFiveFailedReads();
}

TEST(OffNominal, GoodReadResetsRow) {
    ImuFlight::ImuManagerTester tester;
    tester.testGoodReadResetsRow();
}

TEST(OffNominal, TooManyFailedReads) {
    ImuFlight::ImuManagerTester tester;
    tester.testTooManyFailedReads();
}

TEST(OffNominal, OldFailuresForgotten) {
    ImuFlight::ImuManagerTester tester;
    tester.testOldFailuresForgotten();
}

TEST(OffNominal, RestartClearsFailures) {
    ImuFlight::ImuManagerTester tester;
    tester.testRestartClearsFailures();
}

TEST(OffNominal, RetriesEverySecond) {
    ImuFlight::ImuManagerTester tester;
    tester.testRetriesEverySecond();
}

TEST(OffNominal, RecoversFromFault) {
    ImuFlight::ImuManagerTester tester;
    tester.testRecoversFromFault();
}

TEST(OffNominal, StopEndsRetries) {
    ImuFlight::ImuManagerTester tester;
    tester.testStopEndsRetries();
}

TEST(OffNominal, FrozenSensor) {
    ImuFlight::ImuManagerTester tester;
    tester.testFrozenSensor();
}

TEST(OffNominal, StillFrozenAfterRetry) {
    ImuFlight::ImuManagerTester tester;
    tester.testStillFrozenAfterRetry();
}

TEST(OffNominal, MovedDuringCalibration) {
    ImuFlight::ImuManagerTester tester;
    tester.testMovedDuringCalibration();
}

TEST(OffNominal, OffsetReusedAfterFault) {
    ImuFlight::ImuManagerTester tester;
    tester.testOffsetReusedAfterFault();
}

TEST(OffNominal, FaultDuringCalibration) {
    ImuFlight::ImuManagerTester tester;
    tester.testFaultDuringCalibration();
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
