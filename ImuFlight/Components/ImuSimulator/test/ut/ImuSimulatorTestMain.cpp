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

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
