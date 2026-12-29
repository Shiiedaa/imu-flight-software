// ======================================================================
// \title  ImuManager.hpp
// \author kali
// \brief  hpp file for ImuManager component implementation class
// ======================================================================

#ifndef ImuFlight_ImuManager_HPP
#define ImuFlight_ImuManager_HPP

#include "ImuFlight/Components/ImuManager/ImuManagerComponentAc.hpp"

namespace ImuFlight {

class ImuManager final : public ImuManagerComponentBase {
  public:
    // ----------------------------------------------------------------------
    // Component construction and destruction
    // ----------------------------------------------------------------------

    //! Construct ImuManager object
    ImuManager(const char* const compName  //!< The component name
    );

    //! Destroy ImuManager object
    ~ImuManager();

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for typed input ports
    // ----------------------------------------------------------------------

    //! Handler implementation for run
    void run_handler(FwIndexType portNum,  //!< The port number
                     U32 context           //!< The call order
                     ) override;

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for commands
    // ----------------------------------------------------------------------

    //! Handler implementation for command START
    void START_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                          U32 cmdSeq            //!< The command sequence number
                          ) override;

    //! Handler implementation for command STOP
    void STOP_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                         U32 cmdSeq            //!< The command sequence number
                         ) override;
};

}  // namespace ImuFlight

#endif
