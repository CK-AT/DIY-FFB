using DiyFfb.InputControllerProtocol;

namespace DiyFfb.InputControllers
{
    /// <summary>
    /// Built-in example configs for the element editor (Plan 30 §11).
    ///
    /// These are copies of InputController/src/DefaultConfig.cpp
    /// (defaults::md500_collective / defaults::warthog_grip /
    /// defaults::warthog_s3_devkitc), not a shared source:
    /// the firmware builds nanopb structs in C++ and the plugin protobuf objects in
    /// C#, and neither can read the other's form at build time. Change both
    /// together. A scratch harness compiles DefaultConfig.cpp natively and compares
    /// both configs field by field with these.
    /// </summary>
    public static class InputControllerTemplates
    {
        // DefaultConfig.h ids.
        private const uint Md500ButtonIdFirst = 1;  // 1..4
        private const uint Md500As5600Id = 10;
        private const uint Md500AxisId = 20;
        private const uint WarthogChainId = 1;

        /// <summary>
        /// The MD500 collective grip: also the firmware's first-boot default.
        /// GPIO 8..11 (pull-up, active low, 5 ms) -> buttons 0..3; AS5600 on bus 0
        /// (SDA 1 / SCL 2, 100 kHz, internal pull-ups) -> X, auto-calibrating;
        /// threshold 0.75 / 0.73 of X -> button 4.
        /// </summary>
        public static InputControllerConfig Md500Collective()
        {
            var c = new InputControllerConfig
            {
                Identity = new InputControllerIdentity { ProductName = "DIY-FFB-Grip-MD500-Collective", Pid = 0x8230 },
            };
            c.I2CBuses.Add(new InputControllerI2cBus { Bus = 0, Sda = 1, Scl = 2, FreqHz = 100000, InternalPullups = true });

            uint[] buttonPins = { 8, 9, 10, 11 };
            for (uint i = 0; i < buttonPins.Length; i++)
            {
                uint id = Md500ButtonIdFirst + i;
                c.DigitalPins.Add(new InputControllerDigitalPin
                {
                    Id = id,
                    Pin = buttonPins[i],
                    Pull = InputControllerPull.Up,
                    ActiveLow = true,
                    DebounceMs = 5,
                });
                c.ButtonMaps.Add(new InputControllerButtonMap
                {
                    Source = new InputControllerChannelRef { Source = id, Bit = 0 },
                    OutputButton = i,
                    Invert = false,
                });
            }

            c.As5600.Add(new InputControllerAs5600 { Id = Md500As5600Id, Bus = 0, Invert = false, MaxStep = 512 });
            c.AxisProcs.Add(new InputControllerAxisProc
            {
                Id = Md500AxisId,
                Source = Md500As5600Id,
                OutputAxis = 0,  // X
                Calibration = InputControllerCalibrationMode.InputControllerCalibrationAuto,
                Invert = false,
                DeadzoneLow = 0.0f,
                DeadzoneHigh = 0.0f,
            });
            // 0.73f == 0.75f - 0.02f in float: the grip's switch points, bit for bit.
            c.ThresholdButtons.Add(new InputControllerThresholdButton
            {
                Source = Md500AxisId,
                On = 0.75f,
                Off = 0.73f,
                OutputButton = (uint)buttonPins.Length,
            });
            return c;
        }

        /// <summary>
        /// Thrustmaster Warthog grip on a dedicated S3-Zero: one 3-byte shift chain
        /// (CS 4 / SCK 5 / MISO 6, GripReader settings written out), bit n ->
        /// button n. No hat maps yet (Plan 30 §12).
        /// </summary>
        public static InputControllerConfig WarthogGrip()
        {
            const uint bytes = 3;
            var c = new InputControllerConfig
            {
                Identity = new InputControllerIdentity { ProductName = "DIY-FFB-Grip-Warthog", Pid = 0x8231 },
            };
            c.ShiftChains.Add(new InputControllerShiftRegChain
            {
                Id = WarthogChainId,
                Sck = 5,
                Miso = 6,
                Cs = 4,
                Bytes = bytes,
                FreqHz = 500000,
                SpiMode = 0,
                DebouncePolls = 3,
                ActiveLow = true,
                DisconnectOnAllZero = true,
            });
            for (uint bit = 0; bit < bytes * 8; bit++)
            {
                c.ButtonMaps.Add(new InputControllerButtonMap
                {
                    Source = new InputControllerChannelRef { Source = WarthogChainId, Bit = bit },
                    OutputButton = bit,
                    Invert = false,
                });
            }
            return c;
        }

        /// <summary>
        /// The Warthog grip on an ESP32-S3-DevKitC-1 ("gateway 2"): the firmware's
        /// first-boot default on that board (defaults::warthog_s3_devkitc). Same
        /// chain as <see cref="WarthogGrip"/>, but on the wiring the FFB firmware
        /// read it on (CS 8 / SCK 9 / MISO 10) and with 8-poll debounce: 8 x 4 ms
        /// ticks is the ~33 ms the FFB firmware's ~100 Hz poll gave with 3 reads.
        /// Bit n -> button n (the FFB firmware used 24 + n). Identity
        /// DIY-FFB-HOTAS-Warthog / 0x8231. Also shipped as
        /// InputController/configs/hotas_warthog_s3_devkitc.json.
        /// </summary>
        public static InputControllerConfig WarthogDevkitc()
        {
            InputControllerConfig c = WarthogGrip();
            c.Identity = new InputControllerIdentity { ProductName = "DIY-FFB-HOTAS-Warthog", Pid = 0x8231 };
            InputControllerShiftRegChain chain = c.ShiftChains[0];
            chain.Cs = 8;
            chain.Sck = 9;
            chain.Miso = 10;
            chain.DebouncePolls = 8;
            return c;
        }
    }
}
