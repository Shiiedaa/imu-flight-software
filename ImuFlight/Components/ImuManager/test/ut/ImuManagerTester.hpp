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
    static const FwSizeType MAX_HISTORY_SIZE = 10;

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

    void testStartAndMeasure();
    void testStop();
    void testCommandsAlwaysAnswer();
    void testWrongChipId();
    void testSetupReadFails();
    void testFailedReadKeepsOldData();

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
    void start();

    U8 m_registers[128] = {};
    bool m_failReads = false;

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
