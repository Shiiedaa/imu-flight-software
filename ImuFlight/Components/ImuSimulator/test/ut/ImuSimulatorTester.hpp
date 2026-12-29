// ======================================================================
// \title  ImuSimulatorTester.hpp
// \author kali
// \brief  hpp file for ImuSimulator component test harness implementation class
// ======================================================================

#ifndef ImuFlight_ImuSimulatorTester_HPP
#define ImuFlight_ImuSimulatorTester_HPP

#include "ImuFlight/Components/ImuSimulator/ImuSimulator.hpp"
#include "ImuFlight/Components/ImuSimulator/ImuSimulatorGTestBase.hpp"

namespace ImuFlight {

class ImuSimulatorTester final : public ImuSimulatorGTestBase {
  public:
    // ----------------------------------------------------------------------
    // Constants
    // ----------------------------------------------------------------------

    // Maximum size of histories storing events, telemetry, and port outputs
    static const FwSizeType MAX_HISTORY_SIZE = 10;

    // Instance ID supplied to the component instance under test
    static const FwEnumStoreType TEST_INSTANCE_ID = 0;

  public:
    // ----------------------------------------------------------------------
    // Construction and destruction
    // ----------------------------------------------------------------------

    //! Construct object ImuSimulatorTester
    ImuSimulatorTester();

    //! Destroy object ImuSimulatorTester
    ~ImuSimulatorTester();

  public:
    // ----------------------------------------------------------------------
    // Tests
    // ----------------------------------------------------------------------

    void testChipId();         // make sure we can read the ID, change it and read the new one
    void testWriteThenRead();  // make sure the value we write to a box comes back
    void testWrongAddress();   // make sure another address except the one specified gets an error
    void testEmptyWrite();     // make sure that a 0-byte write is rejected as it is empty

  private:
    // ----------------------------------------------------------------------
    // Helper functions
    // ----------------------------------------------------------------------

    //! Connect ports
    void connectPorts();

    //! Initialize components
    void initComponents();

  private:
    // ----------------------------------------------------------------------
    // Member variables
    // ----------------------------------------------------------------------

    //! The component under test
    ImuSimulator component;
};

}  // namespace ImuFlight

#endif
