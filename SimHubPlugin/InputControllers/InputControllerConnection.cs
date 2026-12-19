using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using DiyFfb.InputControllerProtocol;
using ProtbufTest;

namespace DiyFfb.InputControllers
{
    public enum InputControllerLinkState
    {
        /// <summary>Not present, or the port couldn't be opened.</summary>
        Offline,
        /// <summary>Port open, waiting for InputControllerInfo.</summary>
        Connecting,
        Online,
        /// <summary>The device announced a restart (identity change, reboot command); waiting for it to come back.</summary>
        Restarting,
        /// <summary>Port released to the USB flasher.</summary>
        Suspended,
    }

    /// <summary>
    /// The protocol link to one InputController (Plan 30 §8) on its own CDC port,
    /// independent of the gateway connection. Created and (re)opened by
    /// <see cref="InputControllerManager"/>; identified by the USB serial number,
    /// because a new identity gives the same board a new PID and COM port.
    ///
    /// Threading (lessons of 4d2d76cf): messages are handled on the serial reader
    /// thread and only publish immutable protobuf objects, a latest-state slot and
    /// version counters. Nothing here touches the Dispatcher; the UI polls from a
    /// DispatcherTimer. Writes go through an ordered task chain, so no caller
    /// (UI thread included) ever blocks on the port.
    /// </summary>
    public sealed class InputControllerConnection
    {
        // USB CDC ignores the baud rate. Anything but 1200, which is the bootloader touch.
        private const int BaudRate = 115200;
        // nanopb's largest InputControllerMessage is 4877 B (+2 CRC, +COBS overhead).
        // 8 KB leaves room for larger limits without a plugin change.
        private const int MaxEncodedFrame = 8192;
        // The firmware stops streaming 5 s after the last START_STREAM.
        private const int StreamKeepAliveMs = 2000;
        // How long one RenewStreamLease() keeps the stream wanted. The UI renews every
        // refresh tick while the live view is on screen, so this only bounds how long
        // a vanished UI keeps the device streaming; hiding the tab or switching device
        // stops the stream explicitly (StopStream). It was 1.5 s, so a UI-thread stall
        // longer than that would expire the lease, send STOP_STREAM and freeze the live
        // view until the next tick restarted it. 6 s rides out such stalls; the
        // firmware's own 5 s keep-alive timeout still ends a stream whose host is gone.
        // (Not the cause of the 2026-12-19 gaps -- that was a millis() wrap in the
        // firmware, fixed in 0.2.8 -- but a lease shorter than UI hiccups is fragile.)
        private const int StreamLeaseMs = 6000;
        // While idle, an occasional GET_INFO: a write to a handle whose device has
        // gone (a reboot that kept the COM number) fails, and the manager reopens.
        private const int IdlePingMs = 10000;
        // The firmware restarts 250 ms after its reply; give it time to drop off USB
        // before releasing the handle, so the reopen can't hit the dying instance.
        private const int RestartCloseDelayMs = 1000;
        private const int RestartTimeoutS = 30;
        private const int MaxLogLines = 300;
        // Safety net for a port that opens but never answers (seen on hardware:
        // firmware <= 0.2.4 only talks while DTR AND RTS are up, see Open()).
        // After InfoWaitMs without InputControllerInfo, ask once more; after another
        // InfoWaitMs, close and reopen -- the DTR drop/raise is a fresh "port
        // opened" edge for the firmware. Reopens back off up to NoAnswerMaxBackoffS.
        private const int InfoWaitMs = 3000;
        private const int NoAnswerMaxBackoffS = 30;

        private readonly object sync = new object();
        private readonly Action<InputControllerConnection, InputControllerConfig> configReceived;
        private readonly Action<InputControllerConnection> serialLearned;

        private ProtobufSerial<InputControllerMessage> port;
        private Task sendChain = Task.CompletedTask;
        private bool streaming;
        private long streamLeaseUntilTicks;
        private long lastKeepAliveTicks;
        private long lateKeepAliveMs;
        private long lastTrafficTicks;
        private long closeAtTicks;
        private long restartSinceTicks;
        private bool writeFailed;
        private long openedAtTicks;
        private bool infoRetrySent;
        private int noAnswerReopens;
        private long reopenNotBeforeTicks;

        private InputControllerState pendingState;
        private int version;

        private readonly LinkedList<KeyValuePair<long, string>> log = new LinkedList<KeyValuePair<long, string>>();
        private long logSeq;

        internal InputControllerConnection(UsbPort usb,
                                           Action<InputControllerConnection, InputControllerConfig> configReceived,
                                           Action<InputControllerConnection> serialLearned)
        {
            this.configReceived = configReceived;
            this.serialLearned = serialLearned;
            UpdateUsb(usb);
            Serial = usb.UsbSerial;
        }

        // ------------------------------------------------------------ state

        /// <summary>
        /// USB serial number (lowercase hex eFuse MAC). From the USB device node if
        /// Windows exposes it, otherwise from InputControllerInfo once connected.
        /// </summary>
        public string Serial { get; private set; }

        public string Com { get; private set; }
        public int Pid { get; private set; }
        /// <summary>iProduct as Windows enumerated it; may be null.</summary>
        public string UsbProductName { get; private set; }

        public InputControllerLinkState LinkState { get; private set; }
        public string StatusText { get; private set; } = "";

        /// <summary>Latest info; replaced, never mutated.</summary>
        public InputControllerInfo Info { get; private set; }
        /// <summary>Latest config read from the device; replaced, never mutated. Clone before editing.</summary>
        public InputControllerConfig Config { get; private set; }

        public InputControllerApplyResult LastResult { get; private set; }
        /// <summary>What the last reply-producing request was (the firmware doesn't tag replies).</summary>
        public string LastResultOperation { get; private set; }
        private string pendingOperation;

        /// <summary>Bumped on every change except state samples; the UI compares it to refresh.</summary>
        public int Version => Volatile.Read(ref version);

        public bool IsOpen
        {
            get { lock (sync) return port != null; }
        }

        public bool IsStreaming
        {
            get { lock (sync) return streaming; }
        }

        public string DisplayName
        {
            get
            {
                string name = Info?.ActiveIdentity?.ProductName;
                if (string.IsNullOrWhiteSpace(name)) name = UsbProductName;
                return string.IsNullOrWhiteSpace(name) ? "Input controller" : name;
            }
        }

        /// <summary>The newest state sample since the last call, or null (latest-value slot).</summary>
        public InputControllerState TakeState() => Interlocked.Exchange(ref pendingState, null);

        /// <summary>Adds a line to this controller's log (UI diagnostics, any thread).</summary>
        public void Note(string text) => AddLog(text);

        /// <summary>
        /// Link counters of the open port (frames decoded OK, CRC/decode errors,
        /// oversize, dropped by the queue) -- tells "frames arrive damaged" from "no
        /// frames sent" when the live view stalls. Null when no port is open.
        /// </summary>
        public string LinkStats()
        {
            ProtobufSerial<InputControllerMessage> p;
            lock (sync) p = port;
            if (p == null) return null;
            return $"frames ok {p.FramesOk}, crc/decode errors {p.CrcErrors}, oversize {p.OversizeFrames}, dropped {p.DroppedFrames}";
        }

        /// <summary>Log lines with a sequence number above <paramref name="afterSeq"/>; advances it.</summary>
        public List<string> GetLogSince(ref long afterSeq)
        {
            var lines = new List<string>();
            lock (log)
            {
                foreach (var entry in log)
                {
                    if (entry.Key > afterSeq) lines.Add(entry.Value);
                }
                afterSeq = logSeq;
            }
            return lines;
        }

        private void Bump() => Interlocked.Increment(ref version);

        private void AddLog(string text)
        {
            lock (log)
            {
                log.AddLast(new KeyValuePair<long, string>(++logSeq, $"{DateTime.Now:HH:mm:ss}  {text}"));
                while (log.Count > MaxLogLines) log.RemoveFirst();
            }
            Bump();
        }

        // ------------------------------------------------------- open/close

        internal void UpdateUsb(UsbPort usb)
        {
            Com = usb.Com;
            Pid = usb.Pid;
            if (!string.IsNullOrWhiteSpace(usb.ProductName)) UsbProductName = usb.ProductName;
        }

        /// <summary>Called by the manager's timer thread.</summary>
        internal bool Open(UsbPort usb)
        {
            ProtobufSerial<InputControllerMessage> p;
            lock (sync)
            {
                // Backing off after "no answer" reopens: try again on a later scan.
                // Keeps the status Close() set ("No answer ... reopening").
                if (DateTime.UtcNow.Ticks < reopenNotBeforeTicks) return false;
                CloseLocked();
                UpdateUsb(usb);
                if (Serial == null && usb.UsbSerial != null) Serial = usb.UsbSerial;

                p = new ProtobufSerial<InputControllerMessage>(usb.Com, BaudRate, MaxEncodedFrame);
                p.OnMessage += OnMessage;
                bool ok;
                string why = null;
                try
                {
                    // AsyncSerial raises DTR before the open: the firmware only sends
                    // (and announces itself with info) while DTR is up.
                    //
                    // RTS too, for InputController ports ONLY. Firmware <= 0.2.4 gated
                    // sending on USBCDC's operator bool, which the core sets only when
                    // DTR AND RTS are high; with RTS low (.NET's default) the grip stayed
                    // silent -- "connecting" until a replug. 0.2.5+ checks DTR alone
                    // (DiyUsb::host_connected), so this only rescues older devices.
                    // Safe here: InputController firmware calls enableReboot(false)
                    // (DiyUsb::begin_cdc) since its first release, so the core's DTR/RTS
                    // bootloader sequence that AsyncSerial guards against is off.
                    // NOT done for FFB board ports: AsyncSerial is also used against
                    // older FFB builds and the CH343 UART bridge, where RTS drives the
                    // EN/IO0 auto-reset circuit -- raising it there could reset the board.
                    p.RtsEnable = true;
                    ok = p.Open();
                }
                catch (Exception ex)
                {
                    ok = false;
                    why = ex.Message;
                }
                if (!ok)
                {
                    p.OnMessage -= OnMessage;
                    try { p.Close(); } catch (Exception) { }
                    // Right after a restart the old port can still be listed for a
                    // moment; keep saying "restarting" until the reopen works.
                    if (LinkState != InputControllerLinkState.Restarting)
                    {
                        LinkState = InputControllerLinkState.Offline;
                        StatusText = $"Can't open {usb.Com}" + (why != null ? $": {why}" : " (in use by another program?)");
                    }
                    Bump();
                    return false;
                }

                port = p;
                streaming = false;
                writeFailed = false;
                closeAtTicks = 0;
                lastTrafficTicks = DateTime.UtcNow.Ticks;
                openedAtTicks = lastTrafficTicks;
                infoRetrySent = false;
                LinkState = InputControllerLinkState.Connecting;
                StatusText = $"Connecting on {usb.Com}";
            }
            AddLog($"Opened {usb.Com} (PID 0x{usb.Pid:X4})");
            // The firmware sends info by itself on DTR, but ask anyway: it may have
            // gone out before the reader was listening.
            SendCommand(InputControllerCommandType.InputControllerCommandGetInfo);
            RequestConfig();
            return true;
        }

        /// <summary>Releases the port. Keeps everything learned, so a reconnect picks up where it left off.</summary>
        internal void Close(InputControllerLinkState newState, string status)
        {
            bool wasOpen;
            lock (sync)
            {
                wasOpen = port != null;
                CloseLocked();
                LinkState = newState;
                StatusText = status;
            }
            if (wasOpen) AddLog($"Closed {Com}: {status}");
            Bump();
        }

        private void CloseLocked()
        {
            var p = port;
            port = null;
            streaming = false;
            if (p == null) return;
            p.OnMessage -= OnMessage;
            try
            {
                p.Close();
            }
            catch (Exception)
            {
                // Device already gone; the handle is released either way.
            }
        }

        /// <summary>True when the open port should be dropped and reopened (failed write, due restart).</summary>
        internal bool NeedsReopen
        {
            get
            {
                lock (sync)
                {
                    return port != null && (writeFailed || (closeAtTicks != 0 && DateTime.UtcNow.Ticks >= closeAtTicks));
                }
            }
        }

        /// <summary>Manager timer, about once a second: stream keep-alive, idle ping, due restarts.</summary>
        internal void Service()
        {
            if (NeedsReopen)
            {
                bool restarting;
                lock (sync) restarting = closeAtTicks != 0;
                Close(restarting ? InputControllerLinkState.Restarting : InputControllerLinkState.Offline,
                      restarting ? "Restarting; waiting for it to re-enumerate" : "Link lost; reconnecting");
                return;
            }

            long now = DateTime.UtcNow.Ticks;
            bool sendKeepAlive = false, sendStop = false, sendPing = false;
            bool askAgain = false, noAnswer = false;
            string com;
            lock (sync)
            {
                if (port == null) return;
                com = Com;
                if (LinkState == InputControllerLinkState.Connecting)
                {
                    long waited = now - openedAtTicks;
                    if (!infoRetrySent && waited >= TimeSpan.TicksPerMillisecond * InfoWaitMs)
                    {
                        infoRetrySent = true;
                        askAgain = true;
                    }
                    else if (infoRetrySent && waited >= TimeSpan.TicksPerMillisecond * 2 * InfoWaitMs)
                    {
                        noAnswer = true;
                        // 2, 4, 8, 16, 30, 30 ... s between reopens.
                        int backoffS = Math.Min(NoAnswerMaxBackoffS, 2 << Math.Min(noAnswerReopens, 4));
                        noAnswerReopens++;
                        reopenNotBeforeTicks = now + TimeSpan.TicksPerSecond * backoffS;
                    }
                }
                if (streaming)
                {
                    if (now >= Interlocked.Read(ref streamLeaseUntilTicks))
                    {
                        streaming = false;
                        sendStop = true;
                    }
                    else if (now - lastKeepAliveTicks >= TimeSpan.TicksPerMillisecond * StreamKeepAliveMs)
                    {
                        // Diagnostics: a keep-alive this late means Service() itself
                        // didn't run (timer starved); the firmware stops at 5 s.
                        long lateMs = (now - lastKeepAliveTicks) / TimeSpan.TicksPerMillisecond;
                        if (lateMs > 3500) lateKeepAliveMs = lateMs;
                        lastKeepAliveTicks = now;
                        sendKeepAlive = true;
                    }
                }
                else if (now - lastTrafficTicks >= TimeSpan.TicksPerMillisecond * IdlePingMs)
                {
                    lastTrafficTicks = now;
                    sendPing = true;
                }
            }
            if (noAnswer)
            {
                AddLog($"No answer from controller, reopening {com}");
                Close(InputControllerLinkState.Offline, $"No answer from controller; reopening {com}");
                return;
            }
            if (askAgain)
            {
                AddLog("No info from controller yet, asking again");
                SendCommand(InputControllerCommandType.InputControllerCommandGetInfo);
            }
            if (sendStop) SendCommand(InputControllerCommandType.InputControllerCommandStopStream);
            if (lateKeepAliveMs > 0)
            {
                AddLog($"keep-alive sent {lateKeepAliveMs} ms after the previous one (plugin timer stalled)");
                lateKeepAliveMs = 0;
            }
            if (sendKeepAlive) SendCommand(InputControllerCommandType.InputControllerCommandStartStream);
            if (sendPing) SendCommand(InputControllerCommandType.InputControllerCommandGetInfo);
        }

        // -------------------------------------------------------- streaming

        /// <summary>
        /// Keeps the state stream running for <see cref="StreamLeaseMs"/>. Call it
        /// repeatedly while the live view is on screen; starts the stream at once if
        /// it isn't running. Cheap and non-blocking: safe from the UI thread.
        /// </summary>
        public void RenewStreamLease()
        {
            long now = DateTime.UtcNow.Ticks;
            Interlocked.Exchange(ref streamLeaseUntilTicks, now + TimeSpan.TicksPerMillisecond * StreamLeaseMs);
            bool start = false;
            lock (sync)
            {
                if (port != null && !streaming)
                {
                    streaming = true;
                    lastKeepAliveTicks = now;
                    start = true;
                }
            }
            if (start) SendCommand(InputControllerCommandType.InputControllerCommandStartStream);
        }

        /// <summary>Stops the stream now (live view hidden, other device selected).</summary>
        public void StopStream()
        {
            Interlocked.Exchange(ref streamLeaseUntilTicks, 0);
            bool stop;
            lock (sync)
            {
                stop = port != null && streaming;
                streaming = false;
            }
            if (stop) SendCommand(InputControllerCommandType.InputControllerCommandStopStream);
        }

        // ----------------------------------------------------------- sending

        public bool RequestInfo() => SendCommand(InputControllerCommandType.InputControllerCommandGetInfo);

        public bool RequestConfig()
        {
            return Send(new InputControllerMessage { GetConfig = new InputControllerConfigRequest() }, null);
        }

        /// <summary>Sends a config to apply. The reply arrives as <see cref="LastResult"/>.</summary>
        public bool ApplyConfig(InputControllerConfig config, string operation)
        {
            return Send(new InputControllerMessage { Config = config.Clone() }, operation);
        }

        public bool ResetCalibration(uint axisProcId)
        {
            return SendCommand(InputControllerCommandType.InputControllerCommandResetCalibration, axisProcId);
        }

        public bool SaveCalibration()
        {
            return SendCommand(InputControllerCommandType.InputControllerCommandSaveCalibration, 0, "Save calibration");
        }

        public bool ClearConfig()
        {
            return SendCommand(InputControllerCommandType.InputControllerCommandClearConfig, 0, "Clear config");
        }

        public bool Reboot()
        {
            // No reply: the firmware just restarts.
            bool sent = SendCommand(InputControllerCommandType.InputControllerCommandReboot);
            if (sent) ExpectRestart("Reboot requested");
            return sent;
        }

        private bool SendCommand(InputControllerCommandType type, uint target = 0, string operation = null)
        {
            return Send(new InputControllerMessage { Command = new InputControllerCommand { Type = type, Target = target } }, operation);
        }

        private bool Send(InputControllerMessage msg, string operation)
        {
            lock (sync)
            {
                var p = port;
                if (p == null) return false;
                if (operation != null) pendingOperation = operation;
                lastTrafficTicks = DateTime.UtcNow.Ticks;
                // Ordered, off the caller's thread: SerialPort.Write can block while
                // the device doesn't drain (its default write timeout is infinite).
                sendChain = sendChain.ContinueWith(_ => Write(p, msg), TaskScheduler.Default);
            }
            return true;
        }

        private void Write(ProtobufSerial<InputControllerMessage> p, InputControllerMessage msg)
        {
            try
            {
                if (!p.WriteMessage(msg)) throw new InvalidOperationException("port closed");
            }
            catch (Exception ex)
            {
                bool current;
                lock (sync)
                {
                    current = ReferenceEquals(p, port);
                    if (current) writeFailed = true;
                }
                if (current) AddLog($"Write failed: {ex.Message}");
            }
        }

        /// <summary>Restarting for longer than a board takes to come back (USB re-enumeration is a few seconds).</summary>
        internal bool RestartOverdue
        {
            get
            {
                lock (sync)
                {
                    return LinkState == InputControllerLinkState.Restarting
                        && DateTime.UtcNow.Ticks - restartSinceTicks > TimeSpan.TicksPerSecond * RestartTimeoutS;
                }
            }
        }

        private void ExpectRestart(string why)
        {
            lock (sync)
            {
                if (port == null) return;
                restartSinceTicks = DateTime.UtcNow.Ticks;
                closeAtTicks = DateTime.UtcNow.Ticks + TimeSpan.TicksPerMillisecond * RestartCloseDelayMs;
                streaming = false;
                LinkState = InputControllerLinkState.Restarting;
                StatusText = why;
            }
            AddLog(why);
        }

        // ---------------------------------------------------------- receiving

        // Serial reader thread.
        private void OnMessage(object sender, object message)
        {
            var msg = message as InputControllerMessage;
            if (msg == null) return;
            lock (sync)
            {
                // A late frame from a port we already dropped.
                if (!ReferenceEquals(sender, port)) return;
            }

            switch (msg.PayloadCase)
            {
                case InputControllerMessage.PayloadOneofCase.Info:
                    HandleInfo(msg.Info);
                    break;
                case InputControllerMessage.PayloadOneofCase.Config:
                    Config = msg.Config;
                    Bump();
                    configReceived?.Invoke(this, msg.Config);
                    break;
                case InputControllerMessage.PayloadOneofCase.ApplyResult:
                    HandleResult(msg.ApplyResult);
                    break;
                case InputControllerMessage.PayloadOneofCase.State:
                    Volatile.Write(ref pendingState, msg.State);
                    break;
                case InputControllerMessage.PayloadOneofCase.Log:
                    AddLog($"[{LogLevelText(msg.Log.Level)}] {msg.Log.Text}");
                    break;
                default:
                    break;
            }
        }

        private void HandleInfo(InputControllerInfo info)
        {
            bool learned = false;
            lock (sync)
            {
                Info = info;
                noAnswerReopens = 0;
                reopenNotBeforeTicks = 0;
                if (!string.IsNullOrEmpty(info.Serial))
                {
                    string serial = info.Serial.ToLowerInvariant();
                    learned = Serial != serial;
                    Serial = serial;
                }
                if (LinkState == InputControllerLinkState.Connecting || LinkState == InputControllerLinkState.Offline)
                {
                    LinkState = InputControllerLinkState.Online;
                }
                if (LinkState == InputControllerLinkState.Online)
                {
                    StatusText = info.SafeMode ? $"Online on {Com} — SAFE MODE" : $"Online on {Com}";
                }
            }
            Bump();
            if (learned) serialLearned?.Invoke(this);
        }

        private void HandleResult(InputControllerApplyResult result)
        {
            string op;
            lock (sync)
            {
                op = pendingOperation ?? "Request";
                pendingOperation = null;
            }
            LastResultOperation = op;
            LastResult = result;
            AddLog(result.Ok
                ? $"{op}: OK" + (string.IsNullOrEmpty(result.Reason) ? "" : $" ({result.Reason})")
                : $"{op}: rejected, {DescribeError(result)}");

            if (result.Ok && result.RebootPending)
            {
                ExpectRestart("Identity changed: the controller restarts and re-enumerates");
            }
            else if (result.Ok)
            {
                // set_config and clear_config don't echo the config, and they change
                // config_source / safe mode: read both back so the UI (and the backup)
                // show what the device now runs.
                SendCommand(InputControllerCommandType.InputControllerCommandGetInfo);
                RequestConfig();
            }
        }

        public static string DescribeError(InputControllerApplyResult r)
        {
            string text = ErrorText(r.Error);
            if (!string.IsNullOrEmpty(r.Field)) text += $" at {r.Field}";
            if (!string.IsNullOrEmpty(r.Reason)) text += $": {r.Reason}";
            return text;
        }

        public static string ErrorText(InputControllerApplyError e)
        {
            switch (e)
            {
                case InputControllerApplyError.InputControllerApplyOk: return "OK";
                case InputControllerApplyError.InputControllerApplyDecodeFailed: return "DECODE_FAILED";
                case InputControllerApplyError.InputControllerApplyTooMany: return "TOO_MANY";
                case InputControllerApplyError.InputControllerApplyPinNotAllowed: return "PIN_NOT_ALLOWED";
                case InputControllerApplyError.InputControllerApplyPinInUse: return "PIN_IN_USE";
                case InputControllerApplyError.InputControllerApplyDuplicateId: return "DUPLICATE_ID";
                case InputControllerApplyError.InputControllerApplyBadReference: return "BAD_REFERENCE";
                case InputControllerApplyError.InputControllerApplyOutOfRange: return "OUT_OF_RANGE";
                case InputControllerApplyError.InputControllerApplyConflict: return "CONFLICT";
                case InputControllerApplyError.InputControllerApplyIdentityInvalid: return "IDENTITY_INVALID";
                case InputControllerApplyError.InputControllerApplyNotSupported: return "NOT_SUPPORTED";
                case InputControllerApplyError.InputControllerApplyStorageFailed: return "STORAGE_FAILED";
                case InputControllerApplyError.InputControllerApplyNothingToDo: return "NOTHING_TO_DO";
                default: return e.ToString();
            }
        }

        private static string LogLevelText(InputControllerLogLevel level)
        {
            switch (level)
            {
                case InputControllerLogLevel.InputControllerLogWarning: return "warn";
                case InputControllerLogLevel.InputControllerLogError: return "error";
                default: return "info";
            }
        }
    }
}
