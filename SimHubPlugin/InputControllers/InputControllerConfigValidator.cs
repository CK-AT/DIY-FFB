using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using DiyFfb.InputControllerProtocol;

namespace DiyFfb.InputControllers
{
    /// <summary>What an element id refers to (one id namespace, Plan 30 §13.1).</summary>
    public enum InputElementKind
    {
        None,
        DigitalPin,
        ShiftChain,
        As5600,
        AxisProc,
    }

    public struct InputElementRef
    {
        public InputElementRef(InputElementKind kind, int index)
        {
            Kind = kind;
            Index = index;
        }

        public InputElementKind Kind { get; }
        public int Index { get; }
    }

    /// <summary>
    /// One problem in a config. <see cref="Field"/> uses the firmware's spelling
    /// ("digital_pins[2].pin", "hat_maps[0]", "i2c_buses"), so a client issue and a
    /// device ApplyResult name the same place.
    /// </summary>
    public sealed class InputConfigIssue
    {
        public InputConfigIssue(InputControllerApplyError error, string reason, string list, int index, string member)
        {
            Error = error;
            Reason = reason;
            List = list;
            Index = index;
            Member = member;
            Field = index < 0
                ? (member == null ? list : $"{list}.{member}")
                : (member == null ? $"{list}[{index}]" : $"{list}[{index}].{member}");
        }

        public InputControllerApplyError Error { get; }
        public string Reason { get; }
        /// <summary>Proto list name ("digital_pins"), or "identity".</summary>
        public string List { get; }
        /// <summary>Element index in <see cref="List"/>, -1 for list-level or identity issues.</summary>
        public int Index { get; }
        /// <summary>Field inside the element ("pin", "source.bit"), null for the element itself.</summary>
        public string Member { get; }
        public string Field { get; }

        // No reference to the connection's error texts: this file stays free of
        // WPF/serial dependencies so the scratch harness can compile it alone.
        public override string ToString() => $"{Field}: {Reason}";
    }

    /// <summary>
    /// Board knowledge for validation. Taken from <see cref="InputControllerInfo.Limits"/>
    /// (Plan 30 §7: the UI never hard-codes board knowledge); the fallbacks are the
    /// proto's nanopb max_count values and the fixed HID descriptor, and only apply
    /// until a device has reported its limits.
    /// </summary>
    public sealed class InputBoardRules
    {
        public uint MaxI2cBuses = 2;
        public uint MaxDigitalPins = 24;
        public uint MaxAs5600 = 2;
        public uint MaxShiftChains = 2;
        public uint MaxAxisProcs = 8;
        public uint MaxThresholdButtons = 16;
        public uint MaxButtonMaps = 128;
        public uint MaxHatMaps = 2;
        public uint ButtonCount = 128;
        public uint HatCount = 2;
        public uint AxisCount = 8;
        public uint PidMin = 0x8230;
        public uint PidMax = 0x823F;
        public uint ProductNameMaxLen = 48;

        /// <summary>Bit n = GPIO n may be used. 0 when the board hasn't said (then any GPIO 0..63 passes).</summary>
        public ulong AllowedPinMask;

        public bool PinsKnown => AllowedPinMask != 0;

        /// <summary>Allowed pins in ascending order.</summary>
        public IEnumerable<uint> AllowedPins
        {
            get
            {
                for (uint p = 0; p < 64; p++)
                {
                    if (((AllowedPinMask >> (int)p) & 1) != 0) yield return p;
                }
            }
        }

        /// <summary>Same test as the firmware's BoardPolicy::pin_allowed (any GPIO while the board hasn't reported).</summary>
        public bool PinAllowed(uint pin) => pin < 64 && (!PinsKnown || ((AllowedPinMask >> (int)pin) & 1) != 0);

        public static InputBoardRules FromLimits(InputControllerLimits l)
        {
            var r = new InputBoardRules();
            if (l == null)
            {
                return r;
            }
            // A zero would mean "not reported" (older firmware / proto3 default),
            // except max_shift_chains, which phase-1 firmware reports as 0 on purpose.
            r.MaxI2cBuses = Pick(l.MaxI2CBuses, r.MaxI2cBuses);
            r.MaxDigitalPins = Pick(l.MaxDigitalPins, r.MaxDigitalPins);
            r.MaxAs5600 = Pick(l.MaxAs5600, r.MaxAs5600);
            r.MaxShiftChains = l.MaxShiftChains;
            r.MaxAxisProcs = Pick(l.MaxAxisProcs, r.MaxAxisProcs);
            r.MaxThresholdButtons = Pick(l.MaxThresholdButtons, r.MaxThresholdButtons);
            r.MaxButtonMaps = Pick(l.MaxButtonMaps, r.MaxButtonMaps);
            r.MaxHatMaps = Pick(l.MaxHatMaps, r.MaxHatMaps);
            r.ButtonCount = Pick(l.ButtonCount, r.ButtonCount);
            r.HatCount = Pick(l.HatCount, r.HatCount);
            r.AxisCount = Pick(l.AxisCount, r.AxisCount);
            r.PidMin = Pick(l.PidMin, r.PidMin);
            r.PidMax = Pick(l.PidMax, r.PidMax);
            r.ProductNameMaxLen = Pick(l.ProductNameMaxLen, r.ProductNameMaxLen);
            foreach (uint p in l.AllowedPins)
            {
                if (p < 64) r.AllowedPinMask |= 1UL << (int)p;
            }
            return r;
        }

        private static uint Pick(uint reported, uint fallback) => reported != 0 ? reported : fallback;
    }

    /// <summary>
    /// Client-side mirror of firmware_libs/InputElements/src/InputElementsValidate.cpp
    /// (ie::validate), so the editor shows a conflict before anything is sent. The
    /// device's ApplyResult stays the final say.
    ///
    /// Same checks, same order, same field paths and error codes; the difference is
    /// that the firmware stops at the first problem while this collects all of
    /// them (the list's first entry is what the firmware would report). Where the
    /// firmware returns early inside one element, the checks that depend on the
    /// failed value are skipped here too (e.g. no "one AS5600 per bus" check for a
    /// bus that doesn't exist). Keep the two in step: the scratch harness diffs
    /// them on the firmware's native-test cases plus random configs.
    /// </summary>
    public static class InputControllerConfigValidator
    {
        // Wire-value ranges, as in InputElementsValidate.cpp (see the why there).
        private const uint I2cFreqMin = 10000;
        private const uint I2cFreqMax = 1000000;
        private const uint DebounceMaxMs = 1000;
        private const int As5600Counts = 4096;
        private const uint As5600MaxStepMax = As5600Counts / 2 - 1;
        private const int StoredSpanMax = 1 << 24;
        private const float DeadzoneSumMax = 0.9f;
        private const uint SpiFreqMin = 100000;
        private const uint SpiFreqMax = 4000000;
        private const uint SpiModeMax = 3;
        private const uint ShiftDebouncePollsMax = 50;
        private const uint ShiftChainMaxBytes = 4;

        private const InputControllerApplyError TooMany = InputControllerApplyError.InputControllerApplyTooMany;
        private const InputControllerApplyError PinNotAllowed = InputControllerApplyError.InputControllerApplyPinNotAllowed;
        private const InputControllerApplyError PinInUse = InputControllerApplyError.InputControllerApplyPinInUse;
        private const InputControllerApplyError DuplicateId = InputControllerApplyError.InputControllerApplyDuplicateId;
        private const InputControllerApplyError BadReference = InputControllerApplyError.InputControllerApplyBadReference;
        private const InputControllerApplyError OutOfRange = InputControllerApplyError.InputControllerApplyOutOfRange;
        private const InputControllerApplyError Conflict = InputControllerApplyError.InputControllerApplyConflict;
        private const InputControllerApplyError IdentityInvalid = InputControllerApplyError.InputControllerApplyIdentityInvalid;

        /// <summary>
        /// First element with this id, searched in the firmware's order (pins,
        /// chains, AS5600, AxisProcs). 0 is "unset" and never found.
        /// </summary>
        public static InputElementRef FindElement(InputControllerConfig cfg, uint id)
        {
            if (id == 0) return default(InputElementRef);
            for (int i = 0; i < cfg.DigitalPins.Count; i++)
                if (cfg.DigitalPins[i].Id == id) return new InputElementRef(InputElementKind.DigitalPin, i);
            for (int i = 0; i < cfg.ShiftChains.Count; i++)
                if (cfg.ShiftChains[i].Id == id) return new InputElementRef(InputElementKind.ShiftChain, i);
            for (int i = 0; i < cfg.As5600.Count; i++)
                if (cfg.As5600[i].Id == id) return new InputElementRef(InputElementKind.As5600, i);
            for (int i = 0; i < cfg.AxisProcs.Count; i++)
                if (cfg.AxisProcs[i].Id == id) return new InputElementRef(InputElementKind.AxisProc, i);
            return default(InputElementRef);
        }

        /// <summary>Digital channels an element provides; 0 = not a digital source.</summary>
        public static uint DigitalChannelCount(InputControllerConfig cfg, InputElementRef el)
        {
            switch (el.Kind)
            {
                case InputElementKind.DigitalPin: return 1;
                // uint arithmetic wraps like the firmware's uint32_t.
                case InputElementKind.ShiftChain: return unchecked(cfg.ShiftChains[el.Index].Bytes * 8u);
                default: return 0;
            }
        }

        public static List<InputConfigIssue> Validate(InputControllerConfig cfg, InputBoardRules board)
        {
            var issues = new List<InputConfigIssue>();
            void Fail(InputControllerApplyError e, string reason, string list, int index, string member) =>
                issues.Add(new InputConfigIssue(e, reason, list, index, member));

            // ---- Identity -------------------------------------------------------
            if (cfg.Identity == null)
            {
                Fail(IdentityInvalid, "identity missing", "identity", -1, null);
            }
            else
            {
                ValidateIdentity(cfg.Identity, board, issues);
            }

            // ---- List sizes ------------------------------------------------------
            // On the device an over-long list already fails to decode
            // (DECODE_FAILED, nanopb max_count); the validator's own TOO_MANY
            // check is what the client can name precisely.
            CheckCount(cfg.I2CBuses.Count, board.MaxI2cBuses, "i2c_buses", issues);
            CheckCount(cfg.DigitalPins.Count, board.MaxDigitalPins, "digital_pins", issues);
            CheckCount(cfg.As5600.Count, board.MaxAs5600, "as5600", issues);
            CheckCount(cfg.ShiftChains.Count, board.MaxShiftChains, "shift_chains", issues);
            CheckCount(cfg.AxisProcs.Count, board.MaxAxisProcs, "axis_procs", issues);
            CheckCount(cfg.ThresholdButtons.Count, board.MaxThresholdButtons, "threshold_buttons", issues);
            CheckCount(cfg.ButtonMaps.Count, board.MaxButtonMaps, "button_maps", issues);
            CheckCount(cfg.HatMaps.Count, board.MaxHatMaps, "hat_maps", issues);

            // ---- Element ids: non-zero and unique across the referenceable lists.
            // An id is unique iff the first-match lookup lands on the element itself
            // (so with a clash the LATER element in search order is the one named).
            CheckIds(cfg, cfg.DigitalPins.Select(p => p.Id), InputElementKind.DigitalPin, "digital_pins", issues);
            CheckIds(cfg, cfg.ShiftChains.Select(p => p.Id), InputElementKind.ShiftChain, "shift_chains", issues);
            CheckIds(cfg, cfg.As5600.Select(p => p.Id), InputElementKind.As5600, "as5600", issues);
            CheckIds(cfg, cfg.AxisProcs.Select(p => p.Id), InputElementKind.AxisProc, "axis_procs", issues);

            ulong used = 0;
            InputControllerApplyError Claim(uint pin)
            {
                if (!board.PinAllowed(pin)) return PinNotAllowed;
                if (pin < 64 && ((used >> (int)pin) & 1) != 0) return PinInUse;
                if (pin < 64) used |= 1UL << (int)pin;
                return InputControllerApplyError.InputControllerApplyOk;
            }
            void ClaimOrFail(uint pin, string list, int i, string member)
            {
                InputControllerApplyError e = Claim(pin);
                if (e != InputControllerApplyError.InputControllerApplyOk)
                {
                    Fail(e, e == PinNotAllowed
                        ? "pin not usable on this board (USB, strapping, flash/PSRAM, LED or no GPIO)"
                        : "pin already used by another element", list, i, member);
                }
            }

            // ---- I2C buses ---------------------------------------------------------
            var busDefined = new bool[Math.Max(board.MaxI2cBuses, 1)];
            for (int i = 0; i < cfg.I2CBuses.Count; i++)
            {
                InputControllerI2cBus b = cfg.I2CBuses[i];
                if (b.Bus >= board.MaxI2cBuses)
                {
                    Fail(OutOfRange, $"bus must be 0..{board.MaxI2cBuses - 1}", "i2c_buses", i, "bus");
                }
                else if (busDefined[b.Bus])
                {
                    Fail(Conflict, "bus defined twice", "i2c_buses", i, "bus");
                }
                else
                {
                    busDefined[b.Bus] = true;
                }
                ClaimOrFail(b.Sda, "i2c_buses", i, "sda");
                ClaimOrFail(b.Scl, "i2c_buses", i, "scl");
                if (b.FreqHz < I2cFreqMin || b.FreqHz > I2cFreqMax)
                {
                    Fail(OutOfRange, "freq_hz must be 10000..1000000", "i2c_buses", i, "freq_hz");
                }
            }

            // ---- Digital pins ------------------------------------------------------
            for (int i = 0; i < cfg.DigitalPins.Count; i++)
            {
                InputControllerDigitalPin p = cfg.DigitalPins[i];
                ClaimOrFail(p.Pin, "digital_pins", i, "pin");
                if (unchecked((uint)(int)p.Pull) > (uint)InputControllerPull.Down)
                {
                    Fail(OutOfRange, "unknown pull", "digital_pins", i, "pull");
                }
                if (p.DebounceMs > DebounceMaxMs)
                {
                    Fail(OutOfRange, "debounce_ms must be 0..1000", "digital_pins", i, "debounce_ms");
                }
            }

            // ---- Shift-register chains ---------------------------------------------
            for (int i = 0; i < cfg.ShiftChains.Count; i++)
            {
                InputControllerShiftRegChain c = cfg.ShiftChains[i];
                ClaimOrFail(c.Sck, "shift_chains", i, "sck");
                ClaimOrFail(c.Miso, "shift_chains", i, "miso");
                ClaimOrFail(c.Cs, "shift_chains", i, "cs");
                if (c.Bytes < 1 || c.Bytes > ShiftChainMaxBytes)
                {
                    Fail(OutOfRange, "bytes must be 1..4", "shift_chains", i, "bytes");
                }
                if (c.FreqHz != 0 && (c.FreqHz < SpiFreqMin || c.FreqHz > SpiFreqMax))
                {
                    Fail(OutOfRange, "freq_hz must be 0 (500 kHz) or 100000..4000000", "shift_chains", i, "freq_hz");
                }
                if (c.SpiMode > SpiModeMax)
                {
                    Fail(OutOfRange, "spi_mode must be 0..3", "shift_chains", i, "spi_mode");
                }
                if (c.DebouncePolls > ShiftDebouncePollsMax)
                {
                    Fail(OutOfRange, "debounce_polls must be 0 (3) .. 50", "shift_chains", i, "debounce_polls");
                }
            }

            // ---- AS5600 ------------------------------------------------------------
            var busHasAs5600 = new bool[busDefined.Length];
            for (int i = 0; i < cfg.As5600.Count; i++)
            {
                InputControllerAs5600 a = cfg.As5600[i];
                if (a.Bus >= board.MaxI2cBuses || !busDefined[a.Bus])
                {
                    Fail(BadReference, "bus not defined in i2c_buses", "as5600", i, "bus");
                }
                else if (busHasAs5600[a.Bus])
                {
                    // Fixed address 0x36: a second one on the same bus would answer together.
                    Fail(Conflict, "only one AS5600 per I2C bus (fixed address 0x36)", "as5600", i, "bus");
                }
                else
                {
                    busHasAs5600[a.Bus] = true;
                }
                if (a.MaxStep < 1 || a.MaxStep > As5600MaxStepMax)
                {
                    Fail(OutOfRange, "max_step must be 1..2047", "as5600", i, "max_step");
                }
            }

            // ---- Axis processors ---------------------------------------------------
            var axisWritten = new bool[Math.Max(board.AxisCount, 1)];
            for (int i = 0; i < cfg.AxisProcs.Count; i++)
            {
                InputControllerAxisProc a = cfg.AxisProcs[i];
                if (FindElement(cfg, a.Source).Kind != InputElementKind.As5600)
                {
                    Fail(BadReference, "source is not an analog input element", "axis_procs", i, "source");
                }
                if (a.OutputAxis >= board.AxisCount)
                {
                    Fail(OutOfRange, $"output_axis must be 0..{board.AxisCount - 1}", "axis_procs", i, "output_axis");
                }
                else if (axisWritten[a.OutputAxis])
                {
                    Fail(Conflict, "axis already written by another axis_proc", "axis_procs", i, "output_axis");
                }
                else
                {
                    axisWritten[a.OutputAxis] = true;
                }
                uint cal = unchecked((uint)(int)a.Calibration);
                if (cal > (uint)InputControllerCalibrationMode.InputControllerCalibrationStored)
                {
                    Fail(OutOfRange, "unknown calibration mode", "axis_procs", i, "calibration");
                }
                else if (a.Calibration == InputControllerCalibrationMode.InputControllerCalibrationStored)
                {
                    if (a.StoredSpan < 1 || a.StoredSpan > StoredSpanMax)
                    {
                        Fail(OutOfRange, "stored_span must be > 0", "axis_procs", i, "stored_span");
                    }
                    // AS5600 is a wrapping source: the stored start is an absolute angle.
                    if (a.StoredMin < 0 || a.StoredMin >= As5600Counts)
                    {
                        Fail(OutOfRange, "stored_min must be an angle 0..4095", "axis_procs", i, "stored_min");
                    }
                }
                // The sum in float, as on the device (an explicit cast keeps C# from
                // using a wider intermediate).
                if (!Finite(a.DeadzoneLow) || !Finite(a.DeadzoneHigh) || a.DeadzoneLow < 0.0f || a.DeadzoneHigh < 0.0f ||
                    (float)(a.DeadzoneLow + a.DeadzoneHigh) > DeadzoneSumMax)
                {
                    // The firmware names deadzone_low for either deadzone.
                    Fail(OutOfRange, "deadzones must be >= 0 and leave at least 10% of travel", "axis_procs", i, "deadzone_low");
                }
            }

            // ---- Threshold buttons -------------------------------------------------
            for (int i = 0; i < cfg.ThresholdButtons.Count; i++)
            {
                InputControllerThresholdButton t = cfg.ThresholdButtons[i];
                if (FindElement(cfg, t.Source).Kind != InputElementKind.AxisProc)
                {
                    Fail(BadReference, "source is not an axis_proc", "threshold_buttons", i, "source");
                }
                if (!UnitInterval(t.On)) Fail(OutOfRange, "on must be 0..1", "threshold_buttons", i, "on");
                if (!UnitInterval(t.Off)) Fail(OutOfRange, "off must be 0..1", "threshold_buttons", i, "off");
                if (t.OutputButton >= board.ButtonCount)
                {
                    Fail(OutOfRange, $"output_button must be 0..{board.ButtonCount - 1}", "threshold_buttons", i, "output_button");
                }
            }

            // ---- Button maps (several writers per button are OR-ed: allowed) -----
            for (int i = 0; i < cfg.ButtonMaps.Count; i++)
            {
                InputControllerButtonMap b = cfg.ButtonMaps[i];
                CheckChannel(cfg, b.Source, true, "button_maps", i, "source", issues);
                if (b.OutputButton >= board.ButtonCount)
                {
                    Fail(OutOfRange, $"output_button must be 0..{board.ButtonCount - 1}", "button_maps", i, "output_button");
                }
            }

            // ---- Hat maps ----------------------------------------------------------
            var hatWritten = new bool[Math.Max(board.HatCount, 1)];
            for (int i = 0; i < cfg.HatMaps.Count; i++)
            {
                InputControllerHatMap h = cfg.HatMaps[i];
                if (h.OutputHat >= board.HatCount)
                {
                    Fail(OutOfRange, $"output_hat must be 0..{board.HatCount - 1}", "hat_maps", i, "output_hat");
                }
                else if (hatWritten[h.OutputHat])
                {
                    Fail(Conflict, "hat already written by another hat_map", "hat_maps", i, "output_hat");
                }
                else
                {
                    hatWritten[h.OutputHat] = true;
                }
                if (h.Up == null && h.Right == null && h.Down == null && h.Left == null)
                {
                    Fail(BadReference, "hat has no direction wired", "hat_maps", i, null);
                }
                CheckChannel(cfg, h.Up, false, "hat_maps", i, "up", issues);
                CheckChannel(cfg, h.Right, false, "hat_maps", i, "right", issues);
                CheckChannel(cfg, h.Down, false, "hat_maps", i, "down", issues);
                CheckChannel(cfg, h.Left, false, "hat_maps", i, "left", issues);
            }

            return issues;
        }

        private static void ValidateIdentity(InputControllerIdentity identity, InputBoardRules board, List<InputConfigIssue> issues)
        {
            if (identity.Pid < board.PidMin || identity.Pid > board.PidMax)
            {
                issues.Add(new InputConfigIssue(IdentityInvalid,
                    $"PID must be 0x{board.PidMin:X4}..0x{board.PidMax:X4} (InputController block)", "identity", -1, "pid"));
            }
            // The device sees the UTF-8 bytes up to the first NUL (strnlen).
            // More than max bytes fails to decode there (nanopb max_size);
            // here it is the same "1..48 characters" rule.
            byte[] bytes = Encoding.UTF8.GetBytes(identity.ProductName ?? "");
            int len = Array.IndexOf(bytes, (byte)0);
            if (len < 0) len = bytes.Length;
            if (len == 0 || len > board.ProductNameMaxLen)
            {
                issues.Add(new InputConfigIssue(IdentityInvalid, $"product name must be 1..{board.ProductNameMaxLen} characters",
                    "identity", -1, "product_name"));
                return;
            }
            // The USB string descriptor widens char to UTF-16 one byte at a time:
            // only printable ASCII comes out as typed.
            for (int i = 0; i < len; i++)
            {
                if (bytes[i] < 0x20 || bytes[i] > 0x7E)
                {
                    issues.Add(new InputConfigIssue(IdentityInvalid, "product name must be printable ASCII",
                        "identity", -1, "product_name"));
                    return;
                }
            }
        }

        private static void CheckCount(int count, uint max, string list, List<InputConfigIssue> issues)
        {
            if (count > max)
            {
                issues.Add(new InputConfigIssue(TooMany, $"more elements than the firmware supports (max {max})", list, -1, null));
            }
        }

        private static void CheckIds(InputControllerConfig cfg, IEnumerable<uint> ids, InputElementKind kind, string list,
                                     List<InputConfigIssue> issues)
        {
            int i = 0;
            foreach (uint id in ids)
            {
                if (id == 0)
                {
                    issues.Add(new InputConfigIssue(OutOfRange, "id must be >= 1", list, i, "id"));
                }
                else
                {
                    InputElementRef el = FindElement(cfg, id);
                    if (el.Kind != kind || el.Index != i)
                    {
                        issues.Add(new InputConfigIssue(DuplicateId, "id used by another element", list, i, "id"));
                    }
                }
                i++;
            }
        }

        private static void CheckChannel(InputControllerConfig cfg, InputControllerChannelRef channel, bool required,
                                         string list, int i, string name, List<InputConfigIssue> issues)
        {
            // Presence is the message being set (nanopb has_*), as in ConfigCodec.
            if (channel == null)
            {
                if (required) issues.Add(new InputConfigIssue(BadReference, "channel missing", list, i, name));
                return;
            }
            InputElementRef el = FindElement(cfg, channel.Source);
            uint channels = DigitalChannelCount(cfg, el);
            if (channels == 0)
            {
                issues.Add(new InputConfigIssue(BadReference, "source is not a digital input element", list, i, name + ".source"));
            }
            else if (channel.Bit >= channels)
            {
                issues.Add(new InputConfigIssue(BadReference, "bit beyond the source's channels", list, i, name + ".bit"));
            }
        }

        private static bool Finite(float v) => !float.IsNaN(v) && !float.IsInfinity(v);

        private static bool UnitInterval(float v) => Finite(v) && v >= 0.0f && v <= 1.0f;
    }
}
