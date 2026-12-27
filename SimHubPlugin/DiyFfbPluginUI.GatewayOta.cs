using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Media;

namespace DiyFfb
{
    // Plan 31 phase 2: "Update axes from gateway". The gateway (0.4.8+) opens a
    // short-lived access point and serves the image it runs to each axis; this
    // part of the UI starts it, shows per-axis progress from OtaSessionStatus and
    // ends it. The decisions live in GatewayOtaCoordinator; everything here runs
    // on the UI thread (HandleMessage, stateUiTimer, button handlers).
    public partial class DiyFfbPluginUI
    {
        // First firmware that serves the axes AND reports OtaSessionStatus. 0.4.7
        // has the SERVES_OTA_AP capability but no status, so the plugin couldn't
        // follow or confirm a session there.
        private const string GatewayOtaMinVersion = "0.4.8";
        // Phase 4: default axes in flight at once (setting, 1..4). 2 until the
        // phase-3 rig tests show no gateway brown-out (reset_reason) with more.
        internal const int GatewayOtaDefaultBatch = 2;
        private static readonly TimeSpan GatewayOtaVersionWait = TimeSpan.FromSeconds(3);
        private static readonly TimeSpan GatewayReconnectWait = TimeSpan.FromSeconds(30);
        private static readonly TimeSpan AxesOnlineWait = TimeSpan.FromSeconds(10);

        private readonly ObservableCollection<GatewayOtaAxisEntry> gatewayOtaAxes = new ObservableCollection<GatewayOtaAxisEntry>();
        private GatewayOtaCoordinator gatewayOta;
        private DateTime gatewayOtaStartUtc;
        private DateTime gatewayBootUtc = DateTime.MinValue;   // now - uptime of the gateway during a run
        private DateTime gatewayRecoveryAskUtc = DateTime.MinValue;
        private bool gatewayOtaStarting;           // between the button and coordinator.Start (dialogs, waits)
        private Action<string> gatewayOtaExtraLog;  // the USB Flash dialog's log while it drives a run
        private bool householdOtaRunning;

        // Latest DeviceInfo facts, with the time they arrived (to tell a fresh
        // answer from one before a flash/request).
        private readonly Dictionary<AxisID, DateTime> axisInfoUtc = new Dictionary<AxisID, DateTime>();
        private readonly HashSet<AxisID> axisInfoRequested = new HashSet<AxisID>();
        private string gatewayInfoVersion;
        private uint gatewayInfoCapabilities;
        private uint gatewayInfoUptimeS;
        private DateTime gatewayInfoUtc = DateTime.MinValue;

        // The gateway's view of CAN (GatewayState.axes_present, every ~10 ms) and
        // every axis seen on it in this SimHub session. Fix requested by the
        // user: a run covers every axis seen, not only those online at the
        // instant it starts, so one in a short CAN gap isn't skipped.
        private uint gatewayAxesPresent;
        private DateTime gatewayStateUtc = DateTime.MinValue;
        private readonly HashSet<AxisID> axesSeenForOta = new HashSet<AxisID>();
        private static readonly TimeSpan GatewayStateFresh = TimeSpan.FromSeconds(1);

        private GatewayOtaCoordinator GatewayOta
        {
            get
            {
                if (gatewayOta == null)
                {
                    gatewayOta = new GatewayOtaCoordinator(SendGatewayOtaRequest, SendGatewayOtaStop, SendAxisDeviceInfoRequest,
                        (text, isError) => LogGatewayOta(text, isError), IsAxisOnCanForOta);
                    gatewayOta.Changed += () =>
                    {
                        if (TextBlock_GatewayOtaStatus != null) TextBlock_GatewayOtaStatus.Text = gatewayOta.StatusText;
                    };
                    gatewayOta.Finished += OnGatewayOtaFinished;
                    if (ItemsControl_GatewayOta != null) ItemsControl_GatewayOta.ItemsSource = gatewayOtaAxes;
                }
                return gatewayOta;
            }
        }

        private bool GatewayPortOpen => Plugin?.ESPsync_serialPort != null && Plugin.ESPsync_serialPort.IsOpen;

        private GatewayID GatewayIdForOta => last_gateway_id == GatewayID.GatewayUndefined ? GatewayID._1 : last_gateway_id;

        // ------------------------------------------------------------ wire

        // parallel: StartOtaUpdate.parallel_axes, 0 (field not sent) for a gateway
        // without DeviceCapability.OtaApParallel.
        private void SendGatewayOtaRequest(AxisID axisId, bool allowDowngrades, bool force, uint parallel)
        {
            if (!GatewayPortOpen) return;
            Plugin.ESPsync_serialPort.WriteMessage(new Message
            {
                StartOtaUpdate = new StartOtaUpdate
                {
                    Target = OtaTarget.AxesFromGateway,
                    TargetAxisId = axisId,
                    AllowDowngrades = allowDowngrades,
                    Force = force,
                    ParallelAxes = parallel,
                }
            });
        }

        // Online as the gateway sees it right now (what its relay depends on).
        private bool IsAxisOnCanForOta(AxisID axisId)
        {
            if (DateTime.UtcNow - gatewayStateUtc > GatewayStateFresh) return false;
            return (gatewayAxesPresent & (1u << ((int)axisId - 1))) != 0;
        }

        private int GatewayOtaBatchSetting
        {
            get
            {
                int n = Plugin?.Settings.GatewayOtaBatchSize ?? GatewayOtaDefaultBatch;
                return Math.Max(1, Math.Min(GatewayOtaCoordinator.MaxBatchSize, n));
            }
        }

        // Called with the other OTA settings when the UI loads.
        private void InitGatewayOtaBatchUi()
        {
            if (ComboBox_GatewayOtaBatch == null) return;
            if (ComboBox_GatewayOtaBatch.Items.Count == 0)
            {
                for (int n = 1; n <= GatewayOtaCoordinator.MaxBatchSize; n++) ComboBox_GatewayOtaBatch.Items.Add(n);
            }
            ComboBox_GatewayOtaBatch.SelectedItem = GatewayOtaBatchSetting;
        }

        private void ComboBox_GatewayOtaBatch_SelectionChanged(object sender, System.Windows.Controls.SelectionChangedEventArgs e)
        {
            if (Plugin != null && ComboBox_GatewayOtaBatch?.SelectedItem is int n)
            {
                Plugin.Settings.GatewayOtaBatchSize = n;
            }
        }

        // AXIS_UNDEFINED with the new target ends the session (§7.1).
        private void SendGatewayOtaStop()
        {
            if (!GatewayPortOpen) return;
            Plugin.ESPsync_serialPort.WriteMessage(new Message
            {
                StartOtaUpdate = new StartOtaUpdate { Target = OtaTarget.AxesFromGateway, TargetAxisId = AxisID.AxisUndefined }
            });
        }

        private void SendAxisDeviceInfoRequest(AxisID axisId)
        {
            if (!GatewayPortOpen) return;
            Plugin.ESPsync_serialPort.WriteMessage(new Message { DeviceInfoRequest = new DeviceInfoRequest { AxisId = axisId } });
        }

        private void SendGatewayDeviceInfoRequest()
        {
            if (!GatewayPortOpen) return;
            Plugin.ESPsync_serialPort.WriteMessage(new Message { DeviceInfoRequest = new DeviceInfoRequest { GatewayId = GatewayIdForOta } });
        }

        // ------------------------------------------------------------ inputs (UI thread)

        private void OnOtaSessionStatus(OtaSessionStatus status)
        {
            if (gatewayOta != null && gatewayOta.IsRunning)
            {
                gatewayOta.OnStatus(status, DateTime.UtcNow);
            }
        }

        private void OnGatewayOtaDeviceInfo(DeviceInfo info)
        {
            DateTime now = DateTime.UtcNow;
            if (info.SourceCase == DeviceInfo.SourceOneofCase.AxisId)
            {
                axisInfoUtc[info.AxisId] = now;
                OnAxisCapabilities(info.AxisId, info.Capabilities);  // Plan 32 debug stream gate
                axesSeenForOta.Add(info.AxisId);
                gatewayOta?.OnDeviceInfo(info.AxisId, info.FwVersion, info.UptimeS, info.RolledBack, now);
            }
            else if (info.SourceCase == DeviceInfo.SourceOneofCase.GatewayId)
            {
                gatewayInfoVersion = info.FwVersion;
                gatewayInfoCapabilities = info.Capabilities;
                gatewayInfoUptimeS = info.UptimeS;
                gatewayInfoUtc = now;
                if (gatewayOta != null && gatewayOta.IsRunning)
                {
                    // A gateway that booted since its last DeviceInfo has lost the
                    // session (brown-out, watchdog, ...): re-queue and continue with
                    // a new session (phase 4, user request: retry, don't give up).
                    // A USB-only reconnect keeps its uptime but closes the port,
                    // which TickGatewayOta catches.
                    DateTime boot = now - TimeSpan.FromSeconds(info.UptimeS);
                    if (gatewayBootUtc != DateTime.MinValue && boot - gatewayBootUtc > TimeSpan.FromSeconds(3))
                    {
                        gatewayOta.OnGatewayLinkLost(now, $"The gateway rebooted during the update (reset reason {info.ResetReason}).");
                    }
                    gatewayBootUtc = boot;
                    if (gatewayOta.IsWaitingForGateway && GatewayPortOpen) gatewayOta.OnGatewayBack(now, info.FwVersion);
                }
            }
            RefreshGatewayOtaHint();
        }

        // Ask a freshly seen axis for its DeviceInfo once, so the button can be
        // highlighted when versions differ without opening any dialog.
        private void OnGatewayStateForOta(GatewayState state)
        {
            gatewayAxesPresent = state.AxesPresent;
            gatewayStateUtc = DateTime.UtcNow;
            for (AxisID axisId = AxisID._1; axisId <= AxisID._8; axisId++)
            {
                bool present = (state.AxesPresent & (1u << ((int)axisId - 1))) != 0;
                if (present) axesSeenForOta.Add(axisId);
                if (!present)
                {
                    axisInfoRequested.Remove(axisId);
                }
                else if (axisInfoRequested.Add(axisId) && !(gatewayOta?.IsRunning ?? false))
                {
                    SendAxisDeviceInfoRequest(axisId);
                }
            }
            if (gatewayInfoUtc == DateTime.MinValue && !(gatewayOta?.IsRunning ?? false) && axisInfoRequested.Count > 0
                && !gatewayInfoAsked)
            {
                gatewayInfoAsked = true;
                SendGatewayDeviceInfoRequest();
            }
        }
        private bool gatewayInfoAsked;

        // stateUiTimer, ~30 Hz.
        private void TickGatewayOta()
        {
            if (gatewayOta == null || !gatewayOta.IsRunning) return;
            DateTime now = DateTime.UtcNow;
            if (!GatewayPortOpen)
            {
                // The plugin's auto-reconnect retries every 2 s; the coordinator
                // waits GatewayRecoveryWait for it, then aborts as before.
                gatewayOta.OnGatewayLinkLost(now, "The gateway's USB connection was lost.");
            }
            else if (gatewayOta.IsWaitingForGateway && now - gatewayRecoveryAskUtc > TimeSpan.FromSeconds(2))
            {
                // Back on USB: its DeviceInfo (version, uptime) resumes the run.
                gatewayRecoveryAskUtc = now;
                SendGatewayDeviceInfoRequest();
            }
            gatewayOta.Tick(now);
        }

        // ------------------------------------------------------------ highlight

        private void RefreshGatewayOtaHint()
        {
            if (TextBlock_GatewayOtaHint == null) return;
            string hint = string.Empty;
            bool highlight = false;
            if (!string.IsNullOrWhiteSpace(gatewayInfoVersion) && !(gatewayOta?.IsRunning ?? false))
            {
                if (!GatewayCanServe(out string why))
                {
                    hint = why;
                }
                else
                {
                    var differing = axes.Values
                        .Where(a => a.IsOnline && ota_axis_versions.TryGetValue(a.ID, out string v) && v != "-"
                                    && !GatewayOtaCoordinator.VersionsEqual(v, gatewayInfoVersion))
                        .Select(a => $"axis {(int)a.ID} v{ota_axis_versions[a.ID]}")
                        .ToList();
                    if (differing.Count > 0)
                    {
                        highlight = true;
                        hint = $"Gateway runs v{gatewayInfoVersion}, {string.Join(", ", differing)}.";
                    }
                }
            }
            TextBlock_GatewayOtaHint.Text = hint;
            if (Border_GatewayOtaHighlight != null)
            {
                Border_GatewayOtaHighlight.BorderBrush = highlight ? Brushes.Orange : Brushes.Transparent;
            }
        }

        private bool GatewayCanServe(out string why)
        {
            why = null;
            bool capability = (gatewayInfoCapabilities & (uint)DeviceCapability.ServesOtaAp) != 0;
            if (capability && GatewayOtaCoordinator.CompareVersions(gatewayInfoVersion, GatewayOtaMinVersion) >= 0)
            {
                return true;
            }
            why = $"The gateway runs v{gatewayInfoVersion}, which can't update the axes itself (needs v{GatewayOtaMinVersion}+). " +
                  // Plan 31 phase 5: the household path now sits collapsed under "Other update methods",
                  // so name where to find it.
                  "USB-flash the gateway first (USB Flash...), or use the household WiFi OTA under \"Other update methods\".";
            return false;
        }

        // ------------------------------------------------------------ buttons

        private async void btn_gateway_ota_Click(object sender, RoutedEventArgs e)
        {
            await StartGatewayOtaAsync();
        }

        private void btn_gateway_ota_stop_Click(object sender, RoutedEventArgs e)
        {
            if (gatewayOta != null && gatewayOta.IsRunning)
            {
                gatewayOta.Cancel(DateTime.UtcNow);
            }
            else
            {
                SendGatewayOtaStop();  // also ends a session left over from an earlier run
            }
        }

        private void LogGatewayOta(string text, bool isError)
        {
            SetDebugOutput(text, isError ? UiLogLevel.Error : UiLogLevel.Info);
            gatewayOtaExtraLog?.Invoke(text);
        }

        /// <summary>
        /// Reads fresh versions, checks the gateway can serve, asks for
        /// confirmation (§6.1) and starts the run. Returns false if it did not start.
        /// </summary>
        private async Task<bool> StartGatewayOtaAsync()
        {
            if (gatewayOtaStarting || (gatewayOta?.IsRunning ?? false))
            {
                LogGatewayOta("An update from the gateway is already running.", false);
                return false;
            }
            if (!GatewayPortOpen)
            {
                LogGatewayOta("Connect the gateway first.", true);
                return false;
            }
            if (householdOtaRunning)
            {
                LogGatewayOta("A household-WiFi OTA is running; wait for it to finish.", true);
                return false;
            }

            gatewayOtaStarting = true;
            btn_gateway_ota.IsEnabled = false;
            try
            {
                // Every axis seen in this SimHub session takes part, also one that
                // is momentarily off CAN: the coordinator waits for it (fix
                // requested by the user). Fresh versions only from those online:
                // the gateway is the source of truth, and an axis may have been
                // updated another way since its last DeviceInfo.
                List<AxisID> online = axes.Values.Where(a => a.IsOnline).Select(a => a.ID).ToList();
                foreach (AxisID axisId in online) axesSeenForOta.Add(axisId);
                List<AxisID> targets = axesSeenForOta.OrderBy(a => a).ToList();
                DateTime asked = DateTime.UtcNow;
                SendGatewayDeviceInfoRequest();
                foreach (AxisID axisId in online) SendAxisDeviceInfoRequest(axisId);
                while (DateTime.UtcNow - asked < GatewayOtaVersionWait)
                {
                    bool all = gatewayInfoUtc >= asked
                               && online.All(a => axisInfoUtc.TryGetValue(a, out DateTime t) && t >= asked);
                    if (all) break;
                    await Task.Delay(100);
                }

                if (gatewayInfoUtc == DateTime.MinValue || string.IsNullOrWhiteSpace(gatewayInfoVersion))
                {
                    LogGatewayOta("The gateway did not report its version. Check the USB connection.", true);
                    return false;
                }
                if (!GatewayCanServe(out string why))
                {
                    LogGatewayOta(why, true);
                    ShowGatewayOtaMessage(why, MessageBoxImage.Warning);
                    return false;
                }
                if (targets.Count == 0)
                {
                    LogGatewayOta("No axis has been seen on CAN.", true);
                    return false;
                }
                // Phase 4: several axes at once only with a gateway that honours
                // StartOtaUpdate.parallel_axes (0.4.9+). A 0.4.8 gateway would queue
                // the extra requests and serve them one by one, so the plugin's
                // per-axis timeouts would expire: send it one axis at a time.
                bool gatewayParallel = (gatewayInfoCapabilities & (uint)DeviceCapability.OtaApParallel) != 0;
                int batch = gatewayParallel ? GatewayOtaBatchSetting : 1;
                if (!gatewayParallel && GatewayOtaBatchSetting > 1)
                {
                    LogGatewayOta($"The gateway runs v{gatewayInfoVersion}: it updates one axis at a time (several at once needs v0.4.9+).", false);
                }

                string target = gatewayInfoVersion;
                bool force = Checkbox_GatewayOtaForce?.IsChecked == true;
                var lines = new StringBuilder();
                var entries = new List<GatewayOtaAxisEntry>();
                int toUpdate = 0;
                int offlineCount = 0;
                foreach (AxisID axisId in targets)
                {
                    string from = ota_axis_versions.TryGetValue(axisId, out string v) ? v : "-";
                    bool offlineNow = !IsAxisOnCanForOta(axisId);
                    bool equal = GatewayOtaCoordinator.VersionsEqual(from, target);
                    bool downgrade = GatewayOtaCoordinator.CompareVersions(from, target) > 0;
                    string note = equal ? (force ? " (reinstall)" : " (up to date, skipped)")
                                : downgrade ? "  DOWNGRADE"
                                : from == "-" ? " (version unknown)" : string.Empty;
                    if (offlineNow && (!equal || force))
                    {
                        note += $"  (currently offline; will wait up to {GatewayOtaCoordinator.OfflineGrace.TotalSeconds:0} s)";
                        offlineCount++;
                    }
                    lines.AppendLine($"  Axis {(int)axisId}: v{from} -> v{target}{note}");
                    if (!equal || force) toUpdate++;
                    // Saying yes below is the downgrade consent of Plan 31 §4.
                    entries.Add(new GatewayOtaAxisEntry(axisId, from, allowDowngrade: downgrade));
                }
                if (toUpdate == 0)
                {
                    LogGatewayOta($"All axes already run v{target}. Tick \"Reinstall same version\" to install it again.", false);
                    return false;
                }

                // Phase 4: with a batch, downloads overlap, but the gateway tells
                // the axes to fetch ~5 s apart, so they still reboot and re-home
                // one after another (homing current, a whole rig moving at once).
                string restart = batch > 1
                    ? $"Up to {batch} axes update at the same time. Their restarts are staggered by about 5 s, " +
                      "so they stop force feedback, reboot and re-home one after another. "
                    : "Axes stop force feedback, reboot and re-home one after another. ";
                string text =
                    $"Update {toUpdate} axis/axes from the gateway to v{target}?\n\n{lines}\n" +
                    restart +
                    "Keep hands and feet off the controls.\n\n" +
                    (offlineCount > 0 ? "Axes that are offline right now are updated when they come back on CAN.\n\n" : string.Empty) +
                    "The plugin sends no force feedback until the update has finished.";
                if (MessageBox.Show(Window.GetWindow(this), text, "Update axes from gateway",
                        MessageBoxButton.YesNo, MessageBoxImage.Warning) != MessageBoxResult.Yes)
                {
                    LogGatewayOta("Update from the gateway cancelled.", false);
                    return false;
                }
                if (!GatewayPortOpen)
                {
                    LogGatewayOta("The gateway disconnected.", true);
                    return false;
                }

                gatewayOtaAxes.Clear();
                foreach (var entry in entries) gatewayOtaAxes.Add(entry);
                GatewayOtaCoordinator coordinator = GatewayOta;
                if (ItemsControl_GatewayOta != null) ItemsControl_GatewayOta.ItemsSource = gatewayOtaAxes;
                gatewayOtaStartUtc = DateTime.UtcNow;
                gatewayBootUtc = gatewayInfoUtc - TimeSpan.FromSeconds(gatewayInfoUptimeS);
                if (Plugin != null) Plugin.SuppressFfbForOta = true;
                btn_gateway_ota_stop.IsEnabled = true;
                btn_start_ota.IsEnabled = false;
                TextBlock_GatewayOtaHint.Text = string.Empty;
                Border_GatewayOtaHighlight.BorderBrush = Brushes.Transparent;
                coordinator.Start(entries, target, force, gatewayOtaStartUtc, batch, gatewayParallel);
                return true;
            }
            finally
            {
                gatewayOtaStarting = false;
                btn_gateway_ota.IsEnabled = !(gatewayOta?.IsRunning ?? false);
            }
        }

        private void OnGatewayOtaFinished(GatewayOtaResult result)
        {
            if (Plugin != null) Plugin.SuppressFfbForOta = false;
            btn_gateway_ota.IsEnabled = true;
            btn_gateway_ota_stop.IsEnabled = false;
            btn_start_ota.IsEnabled = true;
            if (TextBlock_GatewayOtaStatus != null) TextBlock_GatewayOtaStatus.Text = result.Summary;
            gatewayOtaExtraLog?.Invoke(result.Summary);
            gatewayOtaExtraLog = null;
            if (result.OldGateway)
            {
                ShowGatewayOtaMessage(result.Summary, MessageBoxImage.Warning);
            }
            // Versions may have changed: refresh the highlight from fresh answers.
            SendGatewayDeviceInfoRequest();
            foreach (var entry in gatewayOtaAxes) SendAxisDeviceInfoRequest(entry.AxisId);
            RefreshGatewayOtaHint();
        }

        private void ShowGatewayOtaMessage(string text, MessageBoxImage image)
        {
            MessageBox.Show(Window.GetWindow(this), text, "Update axes from gateway", MessageBoxButton.OK, image);
        }

        // ------------------------------------------------------------ after a USB flash

        /// <summary>
        /// USB Flash dialog, "Then update the axes from the gateway" (§2.1): wait for
        /// the flashed gateway to come back with the new version and the
        /// capability, give the axes a moment on CAN, then the normal start
        /// (confirmation dialog included). <paramref name="sink"/> mirrors the log
        /// into the dialog.
        /// </summary>
        internal async Task UpdateAxesAfterGatewayFlashAsync(string flashedVersion, DateTime flashStartUtc, Action<string> sink)
        {
            void Say(string text) { sink?.Invoke(text); SetDebugOutput(text); }

            Say("Waiting for the gateway to reconnect...");
            DateTime deadline = DateTime.UtcNow + GatewayReconnectWait;
            DateTime lastAsk = DateTime.MinValue;
            while (gatewayInfoUtc < flashStartUtc && DateTime.UtcNow < deadline)
            {
                // The gateway sends DeviceInfo when the host opens its port; ask
                // as well, in case the plugin reconnected before it booted.
                if (GatewayPortOpen && DateTime.UtcNow - lastAsk > TimeSpan.FromSeconds(2))
                {
                    lastAsk = DateTime.UtcNow;
                    SendGatewayDeviceInfoRequest();
                }
                await Task.Delay(200);
            }
            if (gatewayInfoUtc < flashStartUtc)
            {
                Say("The gateway did not reconnect within 30 s. Use \"Update axes from gateway\" in the OTA tab once it is back.");
                return;
            }
            if (!GatewayOtaCoordinator.VersionsEqual(gatewayInfoVersion, flashedVersion))
            {
                Say($"The gateway reports v{gatewayInfoVersion}, not the flashed v{flashedVersion}: not updating the axes.");
                return;
            }
            if (!GatewayCanServe(out string why))
            {
                Say(why);
                return;
            }

            // Fix requested by the user (seen on hardware: an axis that was back
            // late was skipped). The axes come back on CAN at different times
            // after the gateway's reboot: wait for every axis known before the
            // flash, up to OfflineGrace, judged by GatewayStates from the new
            // gateway. Axes still missing stay in the run and are waited for
            // again when their turn comes.
            List<AxisID> known = axesSeenForOta.OrderBy(a => a).ToList();
            DateTime reconnected = gatewayInfoUtc;
            Say(known.Count > 0
                ? $"Gateway runs v{gatewayInfoVersion}. Waiting for axes {string.Join(", ", known.Select(a => (int)a))} on CAN..."
                : $"Gateway runs v{gatewayInfoVersion}. Waiting for the axes on CAN...");
            DateTime waitStart = DateTime.UtcNow;
            bool Back(AxisID a) => gatewayStateUtc >= reconnected && IsAxisOnCanForOta(a);
            List<AxisID> missing;
            while (true)
            {
                if (known.Count == 0)
                {
                    // Nothing seen before the flash (plugin just started): any axis will do.
                    if (axes.Values.Any(a => a.IsOnline) || DateTime.UtcNow - waitStart >= AxesOnlineWait) break;
                }
                else if (GatewayOtaCoordinator.ReadyToStartAfterFlash(known, Back, DateTime.UtcNow - waitStart, out missing))
                {
                    if (missing.Count > 0)
                    {
                        Say($"Axis/axes {string.Join(", ", missing.Select(a => (int)a))} not back on CAN after " +
                            $"{GatewayOtaCoordinator.OfflineGrace.TotalSeconds:0} s; starting with the others, they are waited for in the run.");
                    }
                    break;
                }
                await Task.Delay(200);
            }
            if (known.Count == 0)
            {
                // The rest of the axes re-register within a few CAN pings.
                await Task.Delay(TimeSpan.FromSeconds(3));
                if (!axes.Values.Any(a => a.IsOnline))
                {
                    Say("No axis came online on CAN.");
                    return;
                }
            }

            gatewayOtaExtraLog = sink;
            if (!await StartGatewayOtaAsync())
            {
                gatewayOtaExtraLog = null;
            }
        }
    }
}
