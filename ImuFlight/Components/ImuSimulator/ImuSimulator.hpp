// ======================================================================
// \title  ImuSimulator.hpp
// \author kali
// \brief  hpp file for ImuSimulator component implementation class
// ======================================================================

#ifndef ImuFlight_ImuSimulator_HPP
#define ImuFlight_ImuSimulator_HPP

#include "ImuFlight/Components/ImuSimulator/ImuSimulatorComponentAc.hpp"

namespace ImuFlight {

class ImuSimulator final : public ImuSimulatorComponentBase {
  public:
    // ----------------------------------------------------------------------
    // Component construction and destruction
    // ----------------------------------------------------------------------

    //! Construct ImuSimulator object
    ImuSimulator(const char* const compName  //!< The component name
    );

    //! Destroy ImuSimulator object
    ~ImuSimulator();

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for typed input ports
    // ----------------------------------------------------------------------

    //! Handler implementation for read
    //!
    //! Port for guarded synchronous reading from I2C
    Drv::I2cStatus read_handler(FwIndexType portNum,   //!< The port number
                                U32 addr,              //!< I2C slave device address
                                Fw::Buffer& serBuffer  //!< Buffer with data to read/write to/from
                                ) override;

    //! Handler implementation for write
    //!
    //! Port for guarded synchronous writing to I2C
    Drv::I2cStatus write_handler(FwIndexType portNum,   //!< The port number
                                 U32 addr,              //!< I2C slave device address
                                 Fw::Buffer& serBuffer  //!< Buffer with data to read/write to/from
                                 ) override;

    //! Handler implementation for writeRead
    //!
    //! Port for synchronous writing and reading from I2C
    Drv::I2cStatus writeRead_handler(FwIndexType portNum,      //!< The port number
                                     U32 addr,                 //!< I2C slave device address
                                     Fw::Buffer& writeBuffer,  //!< Buffer to write data to the i2c device
                                     Fw::Buffer& readBuffer  //!< Buffer to read back data from the i2c device, must set
                                                             //!< size when passing in read buffer
                                     ) override;

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for commands
    // ----------------------------------------------------------------------

    //! Handler implementation for command SET_CHIP_ID
    void SET_CHIP_ID_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                U32 cmdSeq,           //!< The command sequence number
                                U8 chip_id) override;

    static constexpr U32 DEVICE_ADDRESS = 0x68;  //!< The default I2C address for the MPU-6050 IMU sensor
    static constexpr U8 WHO_AM_I_REG =
        0x75;  //!< The register address for the WHO_AM_I register in the MPU-6050 IMU sensor
    static constexpr U8 DEFAULT_CHIP_ID = 0x68;  //!< The default chip ID for the MPU-6050 IMU sensor
    static constexpr U32 REGISTER_COUNT = 128;   //!< The number of registers in the MPU-6050 IMU sensor

    U8 m_registers[REGISTER_COUNT] = {};  //!< The array of registers for the simulated MPU-6050 IMU sensor
    U8 m_registerPointer =
        0;  //!< The pointer to the current register for reading/writing in the simulated MPU-6050 IMU sensor
};

}  // namespace ImuFlight

#endif
