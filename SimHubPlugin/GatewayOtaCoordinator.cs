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
        public string Summary { get; set; }
    }

    /// <summary>
    /// "Update the axes from the gateway" (Plan 31 §2.2, §7.2): the gateway runs
    /// a SoftAP + HTTP server and serves its own image; this asks it for one axis
    /// at a time, follows the gateway's OtaSessionStatus records, confirms each
    /// axis by its own DeviceInfo and stops the session at the end.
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
        // Request -> axis back on the gateway's version (§2.2; 45 s was too tight).
        public static readonly TimeSpan AxisTimeout = TimeSpan.FromSeconds(90);
        // "stopping" / "image_unconfirmed" refusals are transient: re-ask this
        // often, up to TransientLimit (the gateway's own self-test takes <= 120 s).
        public static readonly TimeSpan TransientRetry = TimeSpan.FromSeconds(3);
        public static readonly TimeSpan TransientLimit = TimeSpan.FromSeconds(150);
        // Gateway says CONFIRMED but its relayed DeviceInfo hasn't reached us.
        public static readonly TimeSpan ConfirmGrace = TimeSpan.FromSeconds(10);

        public int RetryCount { get; set; } = 1;

        private readonly Action<AxisID, bool, bool> sendRequest;   // axis, allowDowngrades, force
        private readonly Action sendStop;
        private readonly Action<AxisID> requestDeviceInfo;
        private readonly Action<string, bool> log;                 // text, isError

        private readonly List<GatewayOtaAxisEntry> axes = new List<GatewayOtaAxisEntry>();
        private readonly Dictionary<AxisID, string> knownVersions = new Dictionary<AxisID, string>();
        private string expectedVersion = string.Empty;
        private bool force;

        private int current = -1;           // index into axes
        private int attempt;
        private DateTime tFirstRequest;     // of the run (old-gateway detection)
        private DateTime tAxisFirstRequest; // of the current axis (transient refusals)
        private DateTime tRequest;          // latest request for the current axis
        private DateTime? tResend;          // scheduled re-ask after a transient refusal
        private DateTime? tGatewayConfirmed;
        private bool gatewayAnswered;
        private bool accepted;              // gateway sent a record for the current axis since the request
        private bool downloaded;            // gateway reported every byte sent (DownloadDone/Confirmed)
        private string lastSessionText = string.Empty;

        public GatewayOtaCoordinator(Action<AxisID, bool, bool> sendRequest, Action sendStop,
            Action<AxisID> requestDeviceInfo, Action<string, bool> log)
        {
            this.sendRequest = sendRequest;
            this.sendStop = sendStop;
            this.requestDeviceInfo = requestDeviceInfo;
            this.log = log;
        }

        public IReadOnlyList<GatewayOtaAxisEntry> Axes => axes;
        public bool IsRunning { get; private set; }
        public string ExpectedVersion => expectedVersion;
        /// <summary>Session-level line for the UI (gateway state, old gateway, summary).</summary>
        public string StatusText { get; private set; } = string.Empty;

        public event Action Changed;
        public event Action<GatewayOtaResult> Finished;

        // ------------------------------------------------------------ inputs

        /// <param name="targets">Axes in update order, with their current version and
        /// whether the user agreed to a downgrade.</param>
        /// <param name="gatewayVersion">What the gateway runs = what it serves.</param>
        /// <param name="forceReinstall">Reinstall equal versions (served Version "").</param>
        public void Start(IEnumerable<GatewayOtaAxisEntry> targets, string gatewayVersion, bool forceReinstall, DateTime now)
        {
            if (IsRunning) throw new InvalidOperationException("A gateway OTA run is already active.");
            axes.Clear();
            axes.AddRange(targets);
            expectedVersion = gatewayVersion ?? string.Empty;
            force = forceReinstall;
            gatewayAnswered = false;
            tFirstRequest = now;
            current = -1;
            IsRunning = true;
            foreach (var entry in axes)
            {
                knownVersions[entry.AxisId] = entry.FromVersion;
            }
            SetStatus($"Updating {axes.Count} axis/axes to v{expectedVersion} from the gateway{(force ? " (reinstall)" : "")}.");
            NextAxis(now);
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

            GatewayOtaAxisEntry entry = Current;
            if (entry == null || status.AxisId != entry.AxisId) return;  // e.g. a late record of a finished axis

            if (status.Phase == OtaAxisPhase.Refused)
            {
                OnRefused(entry, status.Detail, now);
                return;
            }

            accepted = true;
            switch (status.Phase)
            {
                case OtaAxisPhase.Queued:
                    entry.PhaseText = status.State == OtaSessionState.Up ? "Queued" : "Gateway is starting its access point...";
                    break;
                case OtaAxisPhase.RequestSent:
                    entry.PhaseText = "Joining the gateway's WiFi...";
                    break;
                case OtaAxisPhase.Joined:
                    entry.PhaseText = "Joined, checking the version...";
                    break;
                case OtaAxisPhase.Downloading:
                {
                    double pct = status.BytesTotal > 0 ? 100.0 * status.BytesSent / status.BytesTotal : 0;
                    entry.Progress = Math.Min(100.0, pct);
                    entry.PhaseText = status.BytesTotal > 0
                        ? $"Downloading {pct:0} % ({status.BytesSent / 1024} / {status.BytesTotal / 1024} KB)"
                        : "Downloading...";
                    break;
                }
                case OtaAxisPhase.DownloadDone:
                    downloaded = true;
                    entry.Progress = 100;
                    entry.PhaseText = "Installed, rebooting...";
                    break;
                case OtaAxisPhase.Confirmed:
                    downloaded = true;
                    tGatewayConfirmed = tGatewayConfirmed ?? now;
                    entry.Progress = 100;
                    if (!TryConfirmFromDeviceInfo(entry, now))
                    {
                        // The relayed DeviceInfo normally arrives just before this
                        // record; ask once in case it got lost.
                        entry.PhaseText = "Rebooted, checking its version...";
                        requestDeviceInfo?.Invoke(entry.AxisId);
                    }
                    break;
                case OtaAxisPhase.Failed:
                    OnAxisFailed(entry, status.Detail, now);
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
            GatewayOtaAxisEntry entry = Current;
            // Before the download finished, a reboot is not the new image (e.g.
            // a power-cycled axis, whose persistent rolled_back flag may be an
            // old one).
            if (entry == null || entry.AxisId != axisId || !accepted || !downloaded) return;

            // Only a board that booted after our request says anything about the
            // new image; an answer to a DeviceInfoRequest from before the reboot
            // (long uptime) is ignored. Same rule as the gateway (§3.6).
            if (TimeSpan.FromSeconds(uptimeS) > now - tRequest) return;
            lastFreshInfoUtc = now;
            if (VersionsEqual(version, expectedVersion))
            {
                TryConfirmFromDeviceInfo(entry, now);
            }
            else if (rolledBack)
            {
                OnAxisFailed(entry, "rolled_back", now);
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

        /// <summary>User pressed Stop.</summary>
        public void Cancel(DateTime now)
        {
            if (!IsRunning) return;
            Abort("Stopped by the user.", sendStopToGateway: true);
        }

        public void Tick(DateTime now)
        {
            if (!IsRunning) return;
            GatewayOtaAxisEntry entry = Current;
            if (entry == null) return;

            if (!gatewayAnswered && now - tFirstRequest >= OldGatewayTimeout)
            {
                OldGateway();
                return;
            }

            if (tResend.HasValue && now >= tResend.Value)
            {
                tResend = null;
                Send(entry, now, isRetry: true);
                return;
            }

            if (tGatewayConfirmed.HasValue && entry.IsDone == false && now - tGatewayConfirmed.Value >= ConfirmGrace)
            {
                // The gateway saw the new version in the axis' DeviceInfo; we
                // just never got the relayed copy. Trust it, but say so.
                Complete(entry, $"Updated to v{expectedVersion} (confirmed by the gateway)", failed: false, now: now);
                return;
            }

            if (!tResend.HasValue && now - tRequest >= AxisTimeout)
            {
                OnAxisFailed(entry, "timeout", now);
            }
        }

        // ------------------------------------------------------------ steps

        private GatewayOtaAxisEntry Current => current >= 0 && current < axes.Count ? axes[current] : null;
        // Last DeviceInfo of the current axis that passed the fresh-boot rule.
        private DateTime lastFreshInfoUtc = DateTime.MinValue;

        private void NextAxis(DateTime now)
        {
            while (++current < axes.Count)
            {
                GatewayOtaAxisEntry entry = axes[current];
                knownVersions.TryGetValue(entry.AxisId, out string version);
                if (!force && VersionsEqual(version, expectedVersion))
                {
                    entry.Progress = 100;
                    entry.PhaseText = $"Already on v{expectedVersion}";
                    entry.IsDone = true;
                    continue;
                }
                attempt = 0;
                tAxisFirstRequest = now;
                Send(entry, now, isRetry: false);
                Changed?.Invoke();
                return;
            }
            Finish(now);
        }

        private void Send(GatewayOtaAxisEntry entry, DateTime now, bool isRetry)
        {
            tRequest = now;
            tResend = null;
            tGatewayConfirmed = null;
            accepted = false;
            downloaded = false;
            lastFreshInfoUtc = DateTime.MinValue;
            entry.IsFailed = false;
            entry.Progress = 0;
            if (!isRetry || entry.PhaseText == null || !entry.PhaseText.StartsWith("Failed"))
            {
                entry.PhaseText = "Asking the gateway...";
            }
            sendRequest?.Invoke(entry.AxisId, entry.AllowDowngrade, force);
        }

        private bool TryConfirmFromDeviceInfo(GatewayOtaAxisEntry entry, DateTime now)
        {
            if (lastFreshInfoUtc < tRequest) return false;
            if (!knownVersions.TryGetValue(entry.AxisId, out string v) || !VersionsEqual(v, expectedVersion)) return false;
            Complete(entry, $"Updated to v{expectedVersion}", failed: false, now: now);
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

            // The session ended under the axis being served (hard cap, console,
            // USB host gone, ...). Only once the gateway took our request: a
            // stale end record of the previous session must not fail a new one.
            bool ended = status.State == OtaSessionState.Idle || status.State == OtaSessionState.Stopping;
            GatewayOtaAxisEntry entry = Current;
            if (ended && entry != null && accepted && !entry.IsDone && !tResend.HasValue && !tGatewayConfirmed.HasValue)
            {
                OnAxisFailed(entry, string.IsNullOrEmpty(status.Detail) ? "aborted" : status.Detail, now);
            }
            Changed?.Invoke();
        }

        private void OnRefused(GatewayOtaAxisEntry entry, string code, DateTime now)
        {
            if (code == "stopping" || code == "image_unconfirmed")
            {
                if (now - tAxisFirstRequest < TransientLimit)
                {
                    entry.PhaseText = $"Waiting: {ReasonText(code)}";
                    tResend = now + TransientRetry;
                    Changed?.Invoke();
                    return;
                }
            }
            // A refusal that holds for every axis (the gateway's own household
            // OTA is running, ...): nothing else will go through either. Not
            // Complete(): that would ask for the next axis.
            entry.PhaseText = $"Refused: {ReasonText(code)}";
            entry.IsFailed = true;
            entry.IsDone = true;
            Abort($"The gateway refused: {ReasonText(code)}", sendStopToGateway: false);
        }

        private void OnAxisFailed(GatewayOtaAxisEntry entry, string code, DateTime now)
        {
            if (entry.IsDone) return;
            if (code == "declined" && knownVersions.TryGetValue(entry.AxisId, out string v) && VersionsEqual(v, expectedVersion))
            {
                // Unknown version at the start, turned out equal: nothing to do.
                Complete(entry, $"Already on v{expectedVersion}", failed: false, now: now);
                return;
            }
            if (attempt < RetryCount && IsRetryable(code))
            {
                attempt++;
                log?.Invoke($"OTA from gateway: {entry.Name} failed ({ReasonText(code)}), retrying ({attempt}/{RetryCount}).", true);
                entry.PhaseText = $"Failed: {ReasonText(code)} - retrying";
                Send(entry, now, isRetry: true);
                Changed?.Invoke();
                return;
            }
            Complete(entry, $"Failed: {ReasonText(code)}", failed: true, now: now);
        }

        private void Complete(GatewayOtaAxisEntry entry, string text, bool failed, DateTime now)
        {
            if (entry.IsDone) return;
            entry.PhaseText = text;
            entry.IsFailed = failed;
            entry.IsDone = true;
            if (!failed) entry.Progress = 100;
            tResend = null;
            tGatewayConfirmed = null;
            log?.Invoke($"OTA from gateway: {entry.Name}: {text}", failed);
            Changed?.Invoke();
            if (IsRunning && entry == Current) NextAxis(now);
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
            foreach (var entry in axes.Where(a => !a.IsDone))
            {
                entry.PhaseText = oldGateway ? "Not started" : (entry == Current ? "Stopped" : "Not started");
                entry.IsFailed = true;
                entry.IsDone = true;
            }
            if (sendStopToGateway) sendStop?.Invoke();
            IsRunning = false;
            log?.Invoke($"OTA from gateway: {why}", true);
            SetStatus(why);
            Finished?.Invoke(BuildResult(why, aborted: true, oldGateway: oldGateway));
        }

        private void Finish(DateTime now)
        {
            sendStop?.Invoke();  // AP down now rather than after the gateway's 60 s idle timeout
            IsRunning = false;
            GatewayOtaResult result = BuildResult(null, aborted: false, oldGateway: false);
            SetStatus(result.Summary);
            log?.Invoke($"OTA from gateway: {result.Summary}", result.Failed > 0);
            Finished?.Invoke(result);
        }

        private GatewayOtaResult BuildResult(string why, bool aborted, bool oldGateway)
        {
            var result = new GatewayOtaResult { Aborted = aborted, OldGateway = oldGateway };
            foreach (var entry in axes)
            {
                if (entry.IsFailed) result.Failed++;
                else if (entry.PhaseText.StartsWith("Already")) result.UpToDate++;
                else if (entry.IsDone) result.Confirmed++;
            }
            result.Summary = why ?? $"Done: {result.Confirmed} updated to v{expectedVersion}, {result.UpToDate} already up to date, {result.Failed} failed.";
            return result;
        }

        private void SetStatus(string text)
        {
            StatusText = text;
            Changed?.Invoke();
        }

        // ------------------------------------------------------------ helpers

        // Worth one more attempt: link/timing problems. Not: the axis declined
        // (same version / other board), it rolled back (would again), it is
        // offline, or the session was stopped on purpose.
        private static bool IsRetryable(string code)
        {
            switch (code)
            {
                case "no_join":
                case "stalled":
                case "download_aborted":
                case "no_confirm":
                case "old_version":
                case "relay_failed":
                case "ap_start":
                case "timeout":
                    return true;
                default:
                    return false;
            }
        }

        public static string ReasonText(string code)
        {
            switch (code ?? string.Empty)
            {
                case "no_join": return "the axis did not join the gateway's WiFi within 30 s (antenna / distance?)";
                case "declined": return "the axis did not download: same or newer version, or a different board (tick \"Reinstall\" to force)";
                case "stalled": return "the download stalled (weak WiFi link?); the axis keeps its old firmware";
                case "download_aborted": return "the download broke off; the axis keeps its old firmware";
                case "rolled_back": return "the new firmware failed its self-test on the axis and was rolled back";
                case "old_version": return "the axis rebooted but still runs its old version";
                case "no_confirm": return "the axis did not come back on CAN within 60 s after the download";
                case "offline": return "the axis is offline on CAN";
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
