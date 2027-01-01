// ======================================================================
// \title  AttitudeEstimatorTestMain.cpp
// \author kali
// \brief  cpp file for AttitudeEstimator component test main function
// ======================================================================

#include "AttitudeEstimatorTester.hpp"

TEST(Nominal, FirstSampleUsesGravity) {
    ImuFlight::AttitudeEstimatorTester tester;
    tester.testFirstSampleUsesGravity();
}

TEST(Nominal, GyroMovesAngle) {
    ImuFlight::AttitudeEstimatorTester tester;
    tester.testGyroMovesAngle();
}

TEST(Nominal, GravityCorrectsSlowly) {
    ImuFlight::AttitudeEstimatorTester tester;
    tester.testGravityCorrectsSlowly();
}

TEST(Nominal, DriftStaysSmall) {
    ImuFlight::AttitudeEstimatorTester tester;
    tester.testDriftStaysSmall();
}

TEST(Nominal, GapRestartsFromGravity) {
    ImuFlight::AttitudeEstimatorTester tester;
    tester.testGapRestartsFromGravity();
}

TEST(Nominal, RotationLimit) {
    ImuFlight::AttitudeEstimatorTester tester;
    tester.testRotationLimit();
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
