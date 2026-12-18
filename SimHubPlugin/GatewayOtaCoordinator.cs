using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Linq;

namespace DiyFfb
{
    /// <summary>One axis row of a "from gateway" OTA run (Plan 31 phase 2): what the UI shows.</summary>
    public sealed class GatewayOtaAxisEntry : INotifyPropertyChanged
    {
        public event PropertyChangedEventHandler PropertyChanged;

        public GatewayOtaAxisEntry(AxisID axisId, string fromVersion, bool allowDowngrade)
        {
            AxisId = axisId;
            FromVersion = string.IsNullOrWhiteSpace(fromVersion) ? "-" : fromVersion;
            AllowDowngrade = allowDowngrade;
        }

        public AxisID AxisId { get; }
        public string Name => $"Axis {(int)AxisId}";
        public string FromVersion { get; }
        public bool AllowDowngrade { get; }

        private double progress;
        private string phaseText = "Waiting";
        private bool isFailed;
        private bool isDone;

        /// <summary>0..100, download progress (100 once confirmed).</summary>
        public double Progress { get => progress; set => Set(ref progress, value, nameof(Progress)); }
        /// <summary>Phase, result or failure reason in plain words.</summary>
        public string PhaseText { get => phaseText; set => Set(ref phaseText, value, nameof(PhaseText)); }
        public bool IsFailed { get => isFailed; set => Set(ref isFailed, value, nameof(IsFailed)); }
        public bool IsDone { get => isDone; set => Set(ref isDone, value, nameof(IsDone)); }

        private void Set<T>(ref T field, T value, string name)
        {
            if (EqualityComparer<T>.Default.Equals(field, value)) return;
            field = value;
            PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(name));
        }
    }

    public sealed class GatewayOtaResult
    {
        public bool OldGateway { get; set; }
        public bool Aborted { get; set; }
        public int Confirmed { get; set; }
        public int UpToDate { get; set; }
        public int Failed { get; set; }
        /// <summary>Of <see cref="Failed"/>: not back on CAN within the grace period (not updated, re-run later).</summary>
        public int Offline { get; set; }
        public string Summary { get; set; }
    }

    /// <summary>
    /// "Update the axes from the gateway" (Plan 31 §2.2, §7.2): the gateway runs
    /// a SoftAP + HTTP server and serves its own image; this asks it for up to
    /// <c>batch</c> axes at a time (phase 4; 1 = sequential), follows the
    /// gateway's OtaSessionStatus records, confirms each axis by its own
    /// DeviceInfo and stops the session at the end.
    ///
    /// Not a mode of <see cref="OtaUpdateCoordinator"/>: that one only polls
    /// versions, while this one is driven by a status stream with early failures,
    /// refusals and a session to stop. Pure and single-threaded (call everything
    /// on the UI thread) with the clock passed in, so a harness can feed it
    /// synthetic record sequences.
    /// </summary>
    public sealed class GatewayOtaCoordinator
    {
        // Every request is answered by a 0.4.8+ gateway within milliseconds; an
        // older one ignores the unknown target (Plan 31 §7.1).
        public static readonly TimeSpan OldGatewayTimeout = TimeSpan.FromSeconds(3);
        // Request (or the gateway's actual relay, whichever is later) -> axis back
        // on the gateway's version (§2.2; 45 s was too tight).
        public static readonly TimeSpan AxisTimeout = TimeSpan.FromSeconds(90);
        // "stopping" / "image_unconfirmed" refusals are transient: re-ask this
        // often, up to TransientLimit (the gateway's own self-test takes <= 120 s).
        public static readonly TimeSpan TransientRetry = TimeSpan.FromSeconds(3);
        public static readonly TimeSpan TransientLimit = TimeSpan.FromSeconds(150);
        // Gateway says CONFIRMED but its relayed DeviceInfo hasn't reached us.
        public static readonly TimeSpan ConfirmGrace = TimeSpan.FromSeconds(10);
        // Fix requested by the user (phase 4): an axis that is not on CAN when
        // its turn comes (a short ping gap, still re-homing, or not back yet
        // after the gateway's reboot) waits this long for it to reappear before
        // it is reported "offline: not updated". It holds no batch slot meanwhile.
        public static readonly TimeSpan OfflineGrace = TimeSpan.FromSeconds(30);
        // 4 = the gateway's HTTP worker limit (firmware OtaAp::k_max_parallel).
        public const int MaxBatchSize = 4;
        // Session lost under the run (gateway reboot / USB re-enumeration):
        // wait this long for the gateway to come back, then continue with a new
        // session. A link that stays gone aborts the run as before.
        public static readonly TimeSpan GatewayRecoveryWait = TimeSpan.FromSeconds(60);
        public const int MaxSessionRecoveries = 3;

        // Retry policy (phase 4, after the user saw an axis stay failed with
        // "OTA: HTTP failed"; same rule as the firmware's OtaAp::retry_decision):
        // every failure is retried, unknown codes too, RetryCount times (3
        // attempts), then once more in a final round after every other axis is
        // done, so a transient problem neither blocks the batch nor depends on
        // timing luck. Final at once: an expected "declined" and a second
        // "rolled_back" on the same axis.
        public int RetryCount { get; set; } = 2;

        private enum RunState { Pending, WaitingOnline, InFlight, Done }

        // Per-axis run: its own attempts, timers and confirmation state, so
        // several can be in flight at once.
        private sealed class AxisRun
        {
            public GatewayOtaAxisEntry Entry;
            public RunState State = RunState.Pending;
            public int Attempt;
            public DateTime TAxisFirstRequest; // first request of this axis (transient refusals)
            public DateTime TRequest;          // latest request (fresh-boot rule)
            public DateTime TTimeoutBase;      // latest request, or the gateway's relay after it
            public DateTime? TResend;          // scheduled re-ask after a transient refusal
            public DateTime? TGatewayConfirmed;
            public DateTime TWaitStart;        // WaitingOnline since
            public bool Relayed;               // gateway reported REQUEST_SENT for this request
            public bool Accepted;              // gateway sent a record for it since the request
            public bool Downloaded;            // gateway reported every byte sent (DownloadDone/Confirmed)
            public bool Offline;               // finished as "offline: not updated"
            public int Rollbacks;              // "rolled_back" failures so far
            public bool FinalCandidate;        // failed after its retries: once more in the final round
            public bool InFinalRound;
            public bool EverDownloaded;        // some attempt got DOWNLOAD_DONE (may already run the new image)
            public string LastReason;
            public DateTime LastFreshInfo = DateTime.MinValue;
        }

        private readonly Action<AxisID, bool, bool, uint> sendRequest;   // axis, allowDowngrades, force, parallel (0 = not sent)
        private readonly Action sendStop;
        private readonly Action<AxisID> requestDeviceInfo;
        private readonly Action<string, bool> log;                       // text, isError
        private readonly Func<AxisID, bool> isAxisOnline;               // null = always online

        private readonly List<GatewayOtaAxisEntry> axes = new List<GatewayOtaAxisEntry>();
        private readonly List<AxisRun> runs = new List<AxisRun>();
        private readonly Dictionary<AxisID, string> knownVersions = new Dictionary<AxisID, string>();
        private string expectedVersion = string.Empty;
        private bool force;
        private int batchSize = 1;
        private uint parallelField;         // StartOtaUpdate.parallel_axes; 0 for a gateway without the capability

        private DateTime tFirstRequest;     // of the run (old-gateway detection)
        private bool anyRequestSent;
        private bool gatewayAnswered;
        private bool scheduling;
        private bool finalRoundStarted;
        private bool paused;                // gateway lost: no requests until it is back
        private DateTime tPaused;
        private string pauseWhy;
        private int sessionRecoveries;
        private string lastSessionText = string.Empty;

        public GatewayOtaCoordinator(Action<AxisID, bool, bool, uint> sendRequest, Action sendStop,
            Action<AxisID> requestDeviceInfo, Action<string, bool> log, Func<AxisID, bool> isAxisOnline = null)
        {
            this.sendRequest = sendRequest;
            this.sendStop = sendStop;
            this.requestDeviceInfo = requestDeviceInfo;
            this.log = log;
            this.isAxisOnline = isAxisOnline;
        }

        public IReadOnlyList<GatewayOtaAxisEntry> Axes => axes;
        public bool IsRunning { get; private set; }
        public string ExpectedVersion => expectedVersion;
        public int BatchSize => batchSize;
        /// <summary>Session-level line for the UI (gateway state, old gateway, summary).</summary>
        public string StatusText { get; private set; } = string.Empty;

        public event Action Changed;
        public event Action<GatewayOtaResult> Finished;

        // ------------------------------------------------------------ inputs

        /// <param name="targets">Axes in update order, with their current version and
        /// whether the user agreed to a downgrade. May include axes that are offline
        /// right now: they are waited for (<see cref="OfflineGrace"/>).</param>
        /// <param name="gatewayVersion">What the gateway runs = what it serves.</param>
        /// <param name="forceReinstall">Reinstall equal versions (served Version "").</param>
        /// <param name="batch">Axes in flight at once, 1..<see cref="MaxBatchSize"/>.</param>
        /// <param name="gatewayParallel">The gateway honours StartOtaUpdate.parallel_axes
        /// (DeviceCapability.OtaApParallel, 0.4.9+). Without it the run is sequential:
        /// a 0.4.8 gateway would queue the extra requests and serve them one by one,
        /// and our per-axis 90 s timeouts would expire on the queued ones.</param>
        public void Start(IEnumerable<GatewayOtaAxisEntry> targets, string gatewayVersion, bool forceReinstall, DateTime now,
            int batch = 1, bool gatewayParallel = false)
        {
            if (IsRunning) throw new InvalidOperationException("A gateway OTA run is already active.");
            axes.Clear();
            runs.Clear();
            axes.AddRange(targets);
            foreach (var entry in axes) runs.Add(new AxisRun { Entry = entry });
            expectedVersion = gatewayVersion ?? string.Empty;
            force = forceReinstall;
            batchSize = gatewayParallel ? Math.Max(1, Math.Min(MaxBatchSize, batch)) : 1;
            parallelField = gatewayParallel ? (uint)batchSize : 0u;
            gatewayAnswered = false;
            anyRequestSent = false;
            finalRoundStarted = false;
            paused = false;
            sessionRecoveries = 0;
            tFirstRequest = now;
            IsRunning = true;
            foreach (var entry in axes)
            {
                knownVersions[entry.AxisId] = entry.FromVersion;
            }
            string mode = batchSize > 1 ? $", {batchSize} at a time" : string.Empty;
            SetStatus($"Updating {axes.Count} axis/axes to v{expectedVersion} from the gateway{mode}{(force ? " (reinstall)" : "")}.");
            Schedule(now);
        }

        public void OnStatus(OtaSessionStatus status, DateTime now)
        {
            if (!IsRunning || status == null) return;
            gatewayAnswered = true;

            if (status.AxisId == AxisID.AxisUndefined)
            {
                OnSessionRecord(status, now);
                return;
            }

            AxisRun run = RunOf(status.AxisId);
            if (run == null || run.State != RunState.InFlight) return;  // e.g. a late record of a finished axis
            GatewayOtaAxisEntry entry = run.Entry;

            if (status.Phase == OtaAxisPhase.Refused)
            {
                OnRefused(run, status.Detail, now);
                return;
            }

            run.Accepted = true;
            switch (status.Phase)
            {
                case OtaAxisPhase.Queued:
                    if (status.Detail == "waiting_online")
                        SetPhase(run, "Waiting for the axis to come back on CAN...");
                    else if (status.State == OtaSessionState.Up)
                        SetPhase(run, batchSize > 1 ? "Queued (staggered start)" : "Queued");
                    else
                        SetPhase(run, "Gateway is starting its access point...");
                    break;
                case OtaAxisPhase.RequestSent:
                    // The gateway may have held it (stagger, waiting for CAN): the
                    // 90 s budget counts from its actual relay.
                    if (!run.Relayed)
                    {
                        run.Relayed = true;
                        run.TTimeoutBase = now;
                    }
                    SetPhase(run, "Joining the gateway's WiFi...");
                    break;
                case OtaAxisPhase.Joined:
                    SetPhase(run, "Joined, checking the version...");
                    break;
                case OtaAxisPhase.Downloading:
                {
                    double pct = status.BytesTotal > 0 ? 100.0 * status.BytesSent / status.BytesTotal : 0;
                    entry.Progress = Math.Min(100.0, pct);
                    SetPhase(run, status.BytesTotal > 0
                        ? $"Downloading {pct:0} % ({status.BytesSent / 1024} / {status.BytesTotal / 1024} KB)"
                        : "Downloading...");
                    break;
                }
                case OtaAxisPhase.DownloadDone:
                    run.Downloaded = true;
                    run.EverDownloaded = true;
                    entry.Progress = 100;
                    SetPhase(run, "Installed, rebooting...");
                    break;
                case OtaAxisPhase.Confirmed:
                    run.Downloaded = true;
                    run.TGatewayConfirmed = run.TGatewayConfirmed ?? now;
                    entry.Progress = 100;
                    if (!TryConfirmFromDeviceInfo(run, now))
                    {
                        // The relayed DeviceInfo normally arrives just before this
                        // record; ask once in case it got lost.
                        SetPhase(run, "Rebooted, checking its version...");
                        requestDeviceInfo?.Invoke(entry.AxisId);
                    }
                    break;
                case OtaAxisPhase.Failed:
                    OnAxisFailed(run, status.Detail, now);
                    break;
            }
            Changed?.Invoke();
        }

        /// <summary>Every DeviceInfo from an axis (relayed by the gateway).</summary>
        public void OnDeviceInfo(AxisID axisId, string version, uint uptimeS, bool rolledBack, DateTime now)
        {
            if (axisId == AxisID.AxisUndefined) return;
            knownVersions[axisId] = string.IsNullOrWhiteSpace(version) ? "-" : version;
            if (!IsRunning) return;
            AxisRun run = RunOf(axisId);
            // Before the download finished, a reboot is not the new image (e.g.
            // a power-cycled axis, whose persistent rolled_back flag may be an
            // old one).
            if (run == null || run.State != RunState.InFlight || !run.Accepted || !run.Downloaded) return;

            // Only a board that booted after our request says anything about the
            // new image; an answer to a DeviceInfoRequest from before the reboot
            // (long uptime) is ignored. Same rule as the gateway (§3.6).
            if (TimeSpan.FromSeconds(uptimeS) > now - run.TRequest) return;
            run.LastFreshInfo = now;
            if (VersionsEqual(version, expectedVersion))
            {
                TryConfirmFromDeviceInfo(run, now);
            }
            else if (rolledBack)
            {
                OnAxisFailed(run, "rolled_back", now);
            }
            // A fresh boot on another version without the flag: the gateway
            // reports old_version within its poll; nothing to add here.
            Changed?.Invoke();
        }

        /// <summary>The plugin lost the gateway (USB port closed, or it rebooted: <paramref name="why"/>).</summary>
        public void OnGatewayDisconnected(DateTime now, string why = null)
        {
            if (!IsRunning) return;
            Abort((why ?? "The gateway's USB connection was lost.") +
                  " An axis cut off mid-download keeps its old firmware; reconnect and retry.",
                  sendStopToGateway: false);
        }

        /// <summary>
        /// The gateway's session is gone under the run, but the gateway may come
        /// back (it rebooted, or its USB port closed and the plugin reconnects):
        /// the axes in flight go back to the queue and nothing is sent until
        /// <see cref="OnGatewayBack"/>, for up to <see cref="GatewayRecoveryWait"/>.
        /// </summary>
        public void OnGatewayLinkLost(DateTime now, string why)
        {
            if (!IsRunning || paused) return;
            if (sessionRecoveries >= MaxSessionRecoveries)
            {
                Abort((why ?? "The gateway was lost.") + $" Gave up after {MaxSessionRecoveries} recoveries.", sendStopToGateway: false);
                return;
            }
            sessionRecoveries++;
            paused = true;
            tPaused = now;
            pauseWhy = why ?? "The gateway was lost.";
            RequeueInFlight("waiting for the gateway to come back");
            log?.Invoke($"OTA from gateway: {pauseWhy} Waiting up to {GatewayRecoveryWait.TotalSeconds:0} s for it, then continuing.", true);
            SetStatus($"{pauseWhy} Waiting for the gateway...");
        }

        /// <summary>A fresh gateway DeviceInfo after <see cref="OnGatewayLinkLost"/>.</summary>
        public void OnGatewayBack(DateTime now, string gatewayVersion)
        {
            if (!IsRunning || !paused) return;
            if (!VersionsEqual(gatewayVersion, expectedVersion))
            {
                Abort($"The gateway came back on v{gatewayVersion}, not v{expectedVersion}; not continuing.", sendStopToGateway: false);
                return;
            }
            paused = false;
            log?.Invoke($"OTA from gateway: the gateway is back after {(now - tPaused).TotalSeconds:0.0} s; continuing with a new session.", false);
            SetStatus($"Updating to v{expectedVersion} from the gateway (resumed).");
            // An axis that was rebooting into the new image may already run it.
            foreach (AxisRun run in runs.Where(r => r.State == RunState.Pending && r.EverDownloaded)) requestDeviceInfo?.Invoke(run.Entry.AxisId);
            Schedule(now);
        }

        public bool IsWaitingForGateway => IsRunning && paused;

        /// <summary>User pressed Stop.</summary>
        public void Cancel(DateTime now)
        {
            if (!IsRunning) return;
            Abort("Stopped by the user.", sendStopToGateway: true);
        }

        public void Tick(DateTime now)
        {
            if (!IsRunning) return;

            if (paused)
            {
                if (now - tPaused >= GatewayRecoveryWait)
                {
                    Abort($"{pauseWhy} The gateway did not come back within {GatewayRecoveryWait.TotalSeconds:0} s. " +
                          "An axis cut off mid-download keeps its old firmware; reconnect and retry.", sendStopToGateway: false);
                }
                return;
            }

            if (anyRequestSent && !gatewayAnswered && now - tFirstRequest >= OldGatewayTimeout)
            {
                OldGateway();
                return;
            }

            foreach (AxisRun run in runs.ToList())
            {
                if (!IsRunning) return;
                if (run.State != RunState.InFlight) continue;

                if (run.TResend.HasValue && now >= run.TResend.Value)
                {
                    run.TResend = null;
                    Send(run, now, isRetry: true);
                    continue;
                }

                if (run.TGatewayConfirmed.HasValue && now - run.TGatewayConfirmed.Value >= ConfirmGrace)
                {
                    // The gateway saw the new version in the axis' DeviceInfo; we
                    // just never got the relayed copy. Trust it, but say so.
                    Complete(run, $"Updated to v{expectedVersion} (confirmed by the gateway)", failed: false, now: now);
                    continue;
                }

                if (!run.TResend.HasValue && now - run.TTimeoutBase >= AxisTimeout)
                {
                    OnAxisFailed(run, "timeout", now);
                }
            }
            if (IsRunning) Schedule(now);
        }

        // ------------------------------------------------------------ steps

        private AxisRun RunOf(AxisID axisId) => runs.FirstOrDefault(r => r.Entry.AxisId == axisId);

        private int InFlightCount => runs.Count(r => r.State == RunState.InFlight);

        private bool IsOnline(AxisID axisId) => isAxisOnline == null || isAxisOnline(axisId);

        // Starts axes in order while batch slots are free. An axis whose turn
        // comes while it is offline waits (no slot) for up to OfflineGrace, so
        // the axes behind it go ahead; the gateway staggers the actual relays
        // (~5 s apart) so the axes don't reboot and re-home all at once.
        private void Schedule(DateTime now)
        {
            if (scheduling || !IsRunning || paused) return;
            scheduling = true;
            try
            {
              while (true)
              {
                foreach (AxisRun run in runs)
                {
                    if (run.State != RunState.Pending && run.State != RunState.WaitingOnline) continue;
                    GatewayOtaAxisEntry entry = run.Entry;
                    if ((run.Attempt == 0 || run.EverDownloaded) && !force && knownVersions.TryGetValue(entry.AxisId, out string version)
                        && VersionsEqual(version, expectedVersion))
                    {
                        // Up to date from the start, or a retried axis whose
                        // earlier attempt did install (seen in a fresh DeviceInfo).
                        if (run.EverDownloaded)
                        {
                            CompleteNoSchedule(run, $"Updated to v{expectedVersion}", failed: false);
                            continue;
                        }
                        run.State = RunState.Done;
                        entry.Progress = 100;
                        entry.PhaseText = $"Already on v{expectedVersion}";
                        entry.IsDone = true;
                        Changed?.Invoke();
                        continue;
                    }
                    bool slot = InFlightCount < batchSize;
                    if (!slot && run.State == RunState.Pending) continue;  // not its turn yet

                    if (!IsOnline(entry.AxisId))
                    {
                        if (run.State == RunState.Pending)
                        {
                            run.State = RunState.WaitingOnline;
                            run.TWaitStart = now;
                            entry.PhaseText = $"Offline on CAN, waiting up to {OfflineGrace.TotalSeconds:0} s for it to come back...";
                            log?.Invoke($"OTA from gateway: {entry.Name} is offline on CAN, waiting for it.", false);
                            Changed?.Invoke();
                        }
                        else if (now - run.TWaitStart >= OfflineGrace)
                        {
                            // It already waited OfflineGrace: no normal retries,
                            // but one more look in the final round.
                            run.Offline = true;
                            run.LastReason = "offline";
                            bool again = !run.InFinalRound && !finalRoundStarted;
                            run.FinalCandidate = again;
                            CompleteNoSchedule(run, $"Offline: not updated (not back on CAN within {OfflineGrace.TotalSeconds:0} s). " +
                                (again ? "Checked once more at the end." : "Run the update again once it is back."), failed: true);
                        }
                        continue;
                    }
                    if (!slot) continue;  // back, but every slot is busy: keeps its place
                    if (run.State == RunState.WaitingOnline)
                    {
                        log?.Invoke($"OTA from gateway: {entry.Name} is back on CAN after {(now - run.TWaitStart).TotalSeconds:0.0} s.", false);
                    }
                    run.State = RunState.InFlight;
                    if (run.Attempt == 0) run.TAxisFirstRequest = now;
                    Send(run, now, isRetry: run.Attempt > 0 || run.InFinalRound);
                    Changed?.Invoke();
                }
                // Final round: once everything else is done, every axis that
                // failed after its retries gets one more pass.
                if (!finalRoundStarted && runs.All(r => r.State == RunState.Done) && runs.Any(r => r.FinalCandidate))
                {
                    finalRoundStarted = true;
                    foreach (AxisRun run in runs.Where(r => r.FinalCandidate))
                    {
                        run.FinalCandidate = false;
                        run.InFinalRound = true;
                        run.State = RunState.Pending;
                        run.Entry.IsDone = false;
                        run.Entry.IsFailed = false;
                        run.Entry.PhaseText = $"Final round: {ReasonText(run.LastReason)}";
                        log?.Invoke($"OTA from gateway: final round for {run.Entry.Name} (last failure: {ReasonText(run.LastReason)}).", false);
                    }
                    Changed?.Invoke();
                    continue;
                }
                break;
              }
            }
            finally
            {
                scheduling = false;
            }
            if (IsRunning && runs.All(r => r.State == RunState.Done)) Finish(now);
        }

        // Back to the queue without counting an attempt (the session was lost,
        // not the axis' fault).
        private void RequeueInFlight(string why)
        {
            foreach (AxisRun run in runs.Where(r => r.State == RunState.InFlight))
            {
                run.State = RunState.Pending;
                run.TResend = null;
                run.TGatewayConfirmed = null;
                run.Accepted = false;
                run.Downloaded = false;
                run.Entry.Progress = 0;
                SetPhase(run, $"Interrupted, {why}...");
                log?.Invoke($"OTA from gateway: {run.Entry.Name} interrupted, re-queued.", false);
            }
            Changed?.Invoke();
        }

        private void SetPhase(AxisRun run, string text)
        {
            string prefix = run.InFinalRound ? "[final round] "
                          : run.Attempt > 0 ? $"[retry {run.Attempt}/{RetryCount}] "
                          : string.Empty;
            run.Entry.PhaseText = prefix + text;
        }

        private void Send(AxisRun run, DateTime now, bool isRetry)
        {
            GatewayOtaAxisEntry entry = run.Entry;
            if (!anyRequestSent)
            {
                anyRequestSent = true;
                tFirstRequest = now;
            }
            run.TRequest = now;
            run.TTimeoutBase = now;
            run.TResend = null;
            run.TGatewayConfirmed = null;
            run.Relayed = false;
            run.Accepted = false;
            run.Downloaded = false;
            run.LastFreshInfo = DateTime.MinValue;
            entry.IsFailed = false;
            entry.Progress = 0;
            if (!isRetry || entry.PhaseText == null ||
                !(entry.PhaseText.StartsWith("Retry") || entry.PhaseText.StartsWith("Final round")))
            {
                SetPhase(run, "Asking the gateway...");
            }
            sendRequest?.Invoke(entry.AxisId, entry.AllowDowngrade, force, parallelField);
        }

        private bool TryConfirmFromDeviceInfo(AxisRun run, DateTime now)
        {
            if (run.LastFreshInfo < run.TRequest) return false;
            if (!knownVersions.TryGetValue(run.Entry.AxisId, out string v) || !VersionsEqual(v, expectedVersion)) return false;
            Complete(run, $"Updated to v{expectedVersion}", failed: false, now: now);
            return true;
        }

        private void OnSessionRecord(OtaSessionStatus status, DateTime now)
        {
            string text;
            switch (status.State)
            {
                case OtaSessionState.Starting: text = "Gateway: starting its WiFi access point..."; break;
                case OtaSessionState.Up: text = "Gateway: access point up."; break;
                case OtaSessionState.Stopping: text = $"Gateway: session stopping ({StopText(status.Detail)})."; break;
                default: text = string.IsNullOrEmpty(status.Detail) ? "Gateway: no session." : $"Gateway: session ended ({StopText(status.Detail)})."; break;
            }
            if (text != lastSessionText)
            {
                lastSessionText = text;
                log?.Invoke(text, false);
            }

            // The session ended under the axes being served (hard cap, console,
            // USB host gone, ...). Only once the gateway took our request: a
            // stale end record of the previous session must not fail a new one.
            bool ended = status.State == OtaSessionState.Idle || status.State == OtaSessionState.Stopping;
            bool hit = ended && runs.Any(r => r.State == RunState.InFlight && r.Accepted && !r.TResend.HasValue && !r.TGatewayConfirmed.HasValue);
            if (hit && status.Detail == "console")
            {
                // Stopped on purpose at the UART console.
                Abort("The gateway's session was stopped from its UART console.", sendStopToGateway: false);
                return;
            }
            if (hit)
            {
                // Ended under us (hard cap, usb_host_gone while the link stayed
                // up, ...): re-queue the axes in flight and go on with a new
                // session; the next request starts one (a "stopping" refusal
                // meanwhile is re-asked every 3 s). Bounded.
                if (sessionRecoveries >= MaxSessionRecoveries)
                {
                    Abort($"The gateway's session ended ({StopText(status.Detail)}) {MaxSessionRecoveries + 1} times; giving up.", sendStopToGateway: true);
                    return;
                }
                sessionRecoveries++;
                log?.Invoke($"OTA from gateway: the gateway's session ended ({StopText(status.Detail)}); continuing with a new one.", true);
                RequeueInFlight("starting a new gateway session");
                Schedule(now);
            }
            Changed?.Invoke();
        }

        private void OnRefused(AxisRun run, string code, DateTime now)
        {
            GatewayOtaAxisEntry entry = run.Entry;
            if (code == "stopping" || code == "image_unconfirmed")
            {
                if (now - run.TAxisFirstRequest < TransientLimit)
                {
                    entry.PhaseText = $"Waiting: {ReasonText(code)}";
                    run.TResend = now + TransientRetry;
                    Changed?.Invoke();
                    return;
                }
            }
            // A refusal that holds for every axis (the gateway's own household
            // OTA is running, ...): nothing else will go through either. Not
            // Complete(): that would start the next axis.
            entry.PhaseText = $"Refused: {ReasonText(code)}";
            entry.IsFailed = true;
            entry.IsDone = true;
            run.State = RunState.Done;
            Abort($"The gateway refused: {ReasonText(code)}", sendStopToGateway: false);
        }

        private void OnAxisFailed(AxisRun run, string code, DateTime now)
        {
            if (run.State == RunState.Done) return;
            GatewayOtaAxisEntry entry = run.Entry;
            code = string.IsNullOrEmpty(code) ? "unknown" : code;
            run.LastReason = code;
            if ((code == "declined" || code == "client_failed") && !force
                && knownVersions.TryGetValue(entry.AxisId, out string v) && VersionsEqual(v, expectedVersion))
            {
                // The axis runs the gateway's version: unknown at the start and
                // equal, or an earlier attempt installed it.
                Complete(run, run.EverDownloaded ? $"Updated to v{expectedVersion}" : $"Already on v{expectedVersion}", failed: false, now: now);
                return;
            }
            if (code == "rolled_back") run.Rollbacks++;
            string attemptText = run.InFinalRound ? "final round" : $"attempt {run.Attempt + 1}/{RetryCount + 1}";
            log?.Invoke($"OTA from gateway: {entry.Name} {attemptText} failed: {ReasonText(code)}.", true);

            switch (Decide(code, run.Attempt, RetryCount, run.Rollbacks, run.InFinalRound))
            {
                case RetryDecision.Retry:
                    run.Attempt++;
                    entry.PhaseText = $"Retry {run.Attempt}/{RetryCount}: {ReasonText(code)}";
                    if (code == "offline")
                    {
                        // Back to the queue, through the plugin's own wait for it
                        // on CAN (no slot meanwhile).
                        run.State = RunState.Pending;
                        run.TResend = null;
                        run.TGatewayConfirmed = null;
                        Changed?.Invoke();
                        Schedule(now);
                        return;
                    }
                    Send(run, now, isRetry: true);
                    Changed?.Invoke();
                    return;
                case RetryDecision.FinalRound:
                    run.FinalCandidate = true;
                    if (code == "offline") run.Offline = true;
                    Complete(run, FailText(code) + " - once more at the end", failed: true, now: now);
                    return;
                default:
                    if (code == "offline") run.Offline = true;
                    Complete(run, FailText(code), failed: true, now: now);
                    return;
            }
        }

        private static string FailText(string code) => code == "offline"
            ? "Offline: not updated (the gateway did not see it on CAN). Run the update again once it is back."
            : $"Failed: {ReasonText(code)}";

        public enum RetryDecision { Retry, FinalRound, Final }

        /// <summary>The retry rule (mirrors the firmware's OtaAp::retry_decision).
        /// <paramref name="retriesDone"/>: retries already made for this axis.</summary>
        public static RetryDecision Decide(string code, int retriesDone, int retryCount, int rollbacks, bool inFinalRound)
        {
            if (code == "declined") return RetryDecision.Final;              // an expected decline (the gateway classified it)
            if (code == "rolled_back" && rollbacks >= 2) return RetryDecision.Final;  // the image is bad on this axis
            if (inFinalRound) return RetryDecision.Final;
            if (retriesDone < retryCount) return RetryDecision.Retry;
            return RetryDecision.FinalRound;
        }

        private void Complete(AxisRun run, string text, bool failed, DateTime now)
        {
            if (run.State == RunState.Done) return;
            CompleteNoSchedule(run, text, failed);
            if (IsRunning) Schedule(now);  // a slot is free: next axis
        }

        private void CompleteNoSchedule(AxisRun run, string text, bool failed)
        {
            GatewayOtaAxisEntry entry = run.Entry;
            run.State = RunState.Done;
            entry.PhaseText = text;
            entry.IsFailed = failed;
            entry.IsDone = true;
            if (!failed) entry.Progress = 100;
            run.TResend = null;
            run.TGatewayConfirmed = null;
            log?.Invoke($"OTA from gateway: {entry.Name}: {text}", failed);
            Changed?.Invoke();
        }

        // The stop is still sent: firmware before 0.4.7 ignores it like the
        // request, while a 0.4.7 gateway (serves, but sends no status) may have
        // queued the axis and would otherwise update it unobserved.
        private void OldGateway()
        {
            Abort("The gateway did not answer: its firmware is too old to update the axes itself (0.4.8+ needed). " +
                  "USB-flash the gateway first, or use the household-WiFi OTA.", sendStopToGateway: true, oldGateway: true);
        }

        private void Abort(string why, bool sendStopToGateway, bool oldGateway = false)
        {
            if (!IsRunning) return;
            foreach (AxisRun run in runs.Where(r => r.State != RunState.Done))
            {
                run.Entry.PhaseText = !oldGateway && run.State == RunState.InFlight ? "Stopped" : "Not started";
                run.Entry.IsFailed = true;
                run.Entry.IsDone = true;
                run.State = RunState.Done;
            }
            if (sendStopToGateway) sendStop?.Invoke();
            IsRunning = false;
            log?.Invoke($"OTA from gateway: {why}", true);
            SetStatus(why);
            Finished?.Invoke(BuildResult(why, aborted: true, oldGateway: oldGateway));
        }

        private void Finish(DateTime now)
        {
            // AP down now rather than after the gateway's 60 s idle timeout. Not
            // if nothing was ever asked (all up to date / all offline).
            if (anyRequestSent) sendStop?.Invoke();
            IsRunning = false;
            GatewayOtaResult result = BuildResult(null, aborted: false, oldGateway: false);
            SetStatus(result.Summary);
            log?.Invoke($"OTA from gateway: {result.Summary}", result.Failed > 0);
            Finished?.Invoke(result);
        }

        private GatewayOtaResult BuildResult(string why, bool aborted, bool oldGateway)
        {
            var result = new GatewayOtaResult { Aborted = aborted, OldGateway = oldGateway };
            foreach (AxisRun run in runs)
            {
                GatewayOtaAxisEntry entry = run.Entry;
                if (entry.IsFailed)
                {
                    result.Failed++;
                    if (run.Offline) result.Offline++;
                }
                else if (entry.PhaseText.StartsWith("Already")) result.UpToDate++;
                else if (entry.IsDone) result.Confirmed++;
            }
            string offline = result.Offline > 0
                ? $" {result.Offline} of them offline, not updated: run the update again once they are back on CAN."
                : string.Empty;
            result.Summary = why ?? $"Done: {result.Confirmed} updated to v{expectedVersion}, {result.UpToDate} already up to date, {result.Failed} failed.{offline}";
            return result;
        }

        private void SetStatus(string text)
        {
            StatusText = text;
            Changed?.Invoke();
        }

        /// <summary>
        /// After a gateway USB flash (§2.1, fix requested by the user): the axes
        /// come back on CAN at different times after the gateway reboots. Start
        /// once every axis known before the flash is back, or after
        /// <see cref="OfflineGrace"/> with those that are (the rest stay in the
        /// run and are waited for again when their turn comes).
        /// </summary>
        public static bool ReadyToStartAfterFlash(IEnumerable<AxisID> known, Func<AxisID, bool> isBack, TimeSpan waited,
            out List<AxisID> missing)
        {
            missing = known.Where(a => !isBack(a)).ToList();
            return missing.Count == 0 || waited >= OfflineGrace;
        }

        // ------------------------------------------------------------ helpers

        public static string ReasonText(string code)
        {
            switch (code ?? string.Empty)
            {
                case "no_join": return "the axis did not join the gateway's WiFi within 30 s (antenna / distance?)";
                case "declined": return "the axis did not download: same or newer version, or a different board (tick \"Reinstall\" to force)";
                case "client_failed": return "the axis fetched the update info but never downloaded the firmware (network error on the axis)";
                case "unknown": return "unknown error";
                case "stalled": return "the download stalled (weak WiFi link?); the axis keeps its old firmware";
                case "download_aborted": return "the download broke off; the axis keeps its old firmware";
                case "rolled_back": return "the new firmware failed its self-test on the axis and was rolled back";
                case "old_version": return "the axis rebooted but still runs its old version";
                case "no_confirm": return "the axis did not come back on CAN within 60 s after the download";
                case "offline": return "the axis was not on CAN (the gateway waited 30 s for it)";
                case "relay_failed": return "the gateway could not send the request to the axis over CAN";
                case "ap_start": return "the gateway could not start its WiFi access point";
                case "aborted": return "the session was stopped";
                case "timeout": return "no result within 90 s";
                case "sta_ota_busy": return "the gateway is running its own household-WiFi update";
                case "image_unconfirmed": return "the gateway's own new firmware has not passed its self-test yet (up to 2 min)";
                case "stopping": return "the previous session is still shutting down";
                case "invalid_axis": return "invalid axis";
                case "queue_full": return "too many axes queued";
                default: return StopText(code);
            }
        }

        public static string StopText(string code)
        {
            switch (code ?? string.Empty)
            {
                case "idle": return "60 s without activity";
                case "hard_cap": return "10 min limit reached";
                case "usb_host_gone": return "the PC closed the gateway's USB port";
                case "host_request": return "stopped by the plugin";
                case "console": return "stopped from the UART console";
                case "ap_start": return "the access point did not start";
                case "not_running": return "no session was running";
                case "": return "-";
                default: return code;
            }
        }

        public static bool VersionsEqual(string a, string b)
        {
            if (string.IsNullOrWhiteSpace(a) || string.IsNullOrWhiteSpace(b) || a == "-" || b == "-") return false;
            return string.Equals(a.Trim(), b.Trim(), StringComparison.OrdinalIgnoreCase);
        }

        /// <summary>Numeric per dot component, like the axes' ESP32OTAPull. Unknown = 0.</summary>
        public static int CompareVersions(string a, string b)
        {
            if (string.IsNullOrWhiteSpace(a) || string.IsNullOrWhiteSpace(b) || a == "-" || b == "-") return 0;
            string[] pa = a.Trim().Split('.');
            string[] pb = b.Trim().Split('.');
            for (int i = 0; i < Math.Max(pa.Length, pb.Length); i++)
            {
                int va = i < pa.Length && int.TryParse(pa[i], out int x) ? x : 0;
                int vb = i < pb.Length && int.TryParse(pb[i], out int y) ? y : 0;
                if (va != vb) return va < vb ? -1 : 1;
            }
            return 0;
        }
    }
}
