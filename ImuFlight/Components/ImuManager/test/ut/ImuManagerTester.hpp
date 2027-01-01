// ======================================================================
// \title  ImuManagerTester.hpp
// \author kali
// \brief  hpp file for ImuManager component test harness implementation class
// ======================================================================

#ifndef ImuFlight_ImuManagerTester_HPP
#define ImuFlight_ImuManagerTester_HPP

#include "ImuFlight/Components/ImuManager/ImuManager.hpp"
#include "ImuFlight/Components/ImuManager/ImuManagerGTestBase.hpp"

namespace ImuFlight {

class ImuManagerTester final : public ImuManagerGTestBase {
  public:
    // ----------------------------------------------------------------------
    // Constants
    // ----------------------------------------------------------------------

    // Maximum size of histories storing events, telemetry, and port outputs
    static const FwSizeType MAX_HISTORY_SIZE = 200;

    // Instance ID supplied to the component instance under test
    static const FwEnumStoreType TEST_INSTANCE_ID = 0;

    // Queue depth supplied to the component instance under test
    static const FwSizeType TEST_INSTANCE_QUEUE_DEPTH = 10;

  public:
    // ----------------------------------------------------------------------
    // Construction and destruction
    // ----------------------------------------------------------------------

    //! Construct object ImuManagerTester
    ImuManagerTester();

    //! Destroy object ImuManagerTester
    ~ImuManagerTester();

  public:
    // ----------------------------------------------------------------------
    // Tests
    // ----------------------------------------------------------------------

    void testStartAndMeasure();         // make sure START wakes the chip and the readings are converted correctly
    void testStop();                    // make sure STOP goes to OFF, puts the chip to sleep and stops measuring
    void testCommandsAlwaysAnswer();    // make sure every START and STOP gets a response, even when it changes nothing
    void testWrongChipId();             // make sure a wrong chip ID goes to FAULT and the chip is never woken
    void testSetupReadFails();          // make sure a failed read during SETUP goes to FAULT
    void testFailedReadKeepsOldData();  // make sure a failed read does not send new rotation or acceleration
    void testFiveFailedReads();         // make sure each failed read gives a warning and the 5th in a row goes to FAULT
    void testGoodReadResetsRow();       // make sure one good read resets the count of failures in a row
    void testTooManyFailedReads();      // make sure the 11th failure in the last 50 reads goes to FAULT
    void testOldFailuresForgotten();    // make sure failures older than the last 50 reads are not counted
    void testRestartClearsFailures();   // make sure STOP then START clears both failure counts
    void testRetriesEverySecond();      // make sure FAULT retries the setup every 10 ticks, not earlier or later
    void testRecoversFromFault();       // make sure a repaired sensor is woken and goes back to RUNNING by itself
    void testStopEndsRetries();         // make sure STOP during a FAULT ends the retries
    void testFrozenSensor();            // make sure 20 identical samples in a row go to FAULT
    void testStillFrozenAfterRetry();   // make sure a sensor that is still frozen is never reported as recovered
    void testCalibration();             // make sure 50 samples are averaged and subtracted from the rotation
    void testMovedDuringCalibration();  // make sure a change of more than 5 deg/s restarts the calibration
    void testOffsetReusedAfterFault();  // make sure a fault does not cause a new calibration
    void testFaultDuringCalibration();  // make sure a fault during calibration starts it again from zero
    void testRanges();                  // make sure SETUP writes both ranges and the conversion matches them
    void testRangeChangeWaitsForSetup();  // make sure a new range is not used before the next SETUP

  private:
    // ----------------------------------------------------------------------
    // Helper functions
    // ----------------------------------------------------------------------

    Drv::I2cStatus from_i2cWrite_handler(FwIndexType portNum, U32 addr, Fw::Buffer& serBuffer) override;
    Drv::I2cStatus from_i2cWriteRead_handler(FwIndexType portNum,
                                             U32 addr,
                                             Fw::Buffer& writeBuffer,
                                             Fw::Buffer& readBuffer) override;

    void tick();
    void readOnce(bool failed);
    void ticks(U32 count);  // tick several times
    void breakSensor();     // start, then fail reads until FAULT
    void start();
    void startRunning();
    void setRotationX(I16 counts);

    U8 m_registers[128] = {};
    bool m_failReads = false;
    bool m_frozen = false;

    //! Connect ports
    void connectPorts();

    //! Initialize components
    void initComponents();

  private:
    // ----------------------------------------------------------------------
    // Member variables
    // ----------------------------------------------------------------------

    //! The component under test
    ImuManager component;
};

}  // namespace ImuFlight

#endif
