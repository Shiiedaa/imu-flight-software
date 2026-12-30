module ImuFlight {
    @ Fake MPU-6050 sensor made for testing
    passive component ImuSimulator {

        import Drv.I2c

        #guarded command because the chip ID should not be changed while the sensor is being used (mutual exclusion)
        guarded command SET_CHIP_ID(chip_id: U8)
        # This command sets the chip ID of the simulated sensor.
        # The default is 0x68, which is the standard ID for MPU-6050.
        # You can set it to any value to simulate different sensors.

        event ChipIdSet(chipId: U8) \
            severity activity high \
            format "Simulated chip ID set to 0x{x}"

        guarded command SET_ROTATION(x: F32, y: F32, z: F32)

        guarded command SET_ACCELERATION(x: F32, y: F32, z: F32)

        event RotationSet(x: F32, y: F32, z: F32) \
            severity activity high \
            format "Simulated rotation set to {}, {}, {} deg/s"

        event AccelerationSet(x: F32, y: F32, z: F32) \
            severity activity high \
            format "Simulated acceleration set to {}, {}, {} g"

        guarded command SET_FAILURE_RATE(percent: U8)

        guarded command FREEZE
        guarded command RESTORE

        event FailureRateSet(percent: U8) \
            severity activity high \
            format "Simulated read failure rate set to {} percent"

        event FailureRateRejected(percent: U8) \
            severity warning low \
            format "Failure rate {} rejected, the maximum is 100 percent"

        event SensorFrozen \
            severity activity high \
            format "Simulated sensor frozen"

        event SensorRestored \
            severity activity high \
            format "Simulated sensor back to normal"

        ##############################################################################
        #### Uncomment the following examples to start customizing your component ####
        ##############################################################################

        # @ Example async command
        # async command COMMAND_NAME(param_name: U32)

        # @ Example telemetry counter
        # telemetry ExampleCounter: U64

        # @ Example event
        # event ExampleStateEvent(example_state: Fw.On) severity activity high id 0 format "State set to {}"

        # @ Example port: receiving calls from the rate group
        # sync input port run: Svc.Sched

        # @ Example parameter
        # param PARAMETER_NAME: U32

        ###############################################################################
        # Standard AC Ports: Required for Channels, Events, Commands, and Parameters  #
        ###############################################################################
        @ Port for requesting the current time
        time get port timeCaller

        @ Enables command handling
        import Fw.Command

        @ Enables event handling
        import Fw.Event

    }
}
