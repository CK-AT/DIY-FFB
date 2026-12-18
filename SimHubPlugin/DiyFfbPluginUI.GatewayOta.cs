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
        private static readonly TimeSpan GatewayOtaVersionWait = TimeSpan.FromSeconds(3);
        private static readonly TimeSpan GatewayReconnectWait = TimeSpan.FromSeconds(30);
        private static readonly TimeSpan AxesOnlineWait = TimeSpan.FromSeconds(10);

        private readonly ObservableCollection<GatewayOtaAxisEntry> gatewayOtaAxes = new ObservableCollection<GatewayOtaAxisEntry>();
        private GatewayOtaCoordinator gatewayOta;
        private DateTime gatewayOtaStartUtc;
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

        private GatewayOtaCoordinator GatewayOta
        {
            get
            {
                if (gatewayOta == null)
                {
                    gatewayOta = new GatewayOtaCoordinator(SendGatewayOtaRequest, SendGatewayOtaStop, SendAxisDeviceInfoRequest,
                        (text, isError) => LogGatewayOta(text, isError));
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

        private void SendGatewayOtaRequest(AxisID axisId, bool allowDowngrades, bool force)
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
                }
            });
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
                gatewayOta?.OnDeviceInfo(info.AxisId, info.FwVersion, info.UptimeS, info.RolledBack, now);
            }
            else if (info.SourceCase == DeviceInfo.SourceOneofCase.GatewayId)
            {
                gatewayInfoVersion = info.FwVersion;
                gatewayInfoCapabilities = info.Capabilities;
                gatewayInfoUptimeS = info.UptimeS;
                gatewayInfoUtc = now;
                // A gateway that booted after the run started has lost the
                // session (brown-out, watchdog, ...). A USB-only reconnect keeps
                // its uptime but closes the port, which TickGatewayOta catches.
                if (gatewayOta != null && gatewayOta.IsRunning && TimeSpan.FromSeconds(info.UptimeS) < now - gatewayOtaStartUtc)
                {
                    gatewayOta.OnGatewayDisconnected(now, $"The gateway rebooted during the update (reset reason {info.ResetReason}).");
                }
            }
            RefreshGatewayOtaHint();
        }

        // Ask a freshly seen axis for its DeviceInfo once, so the button can be
        // highlighted when versions differ without opening any dialog.
        private void OnGatewayStateForOta(GatewayState state)
        {
            for (AxisID axisId = AxisID._1; axisId <= AxisID._8; axisId++)
            {
                bool present = (state.AxesPresent & (1u << ((int)axisId - 1))) != 0;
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
                gatewayOta.OnGatewayDisconnected(now, null);
                return;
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
                  "USB-flash the gateway first (USB Flash...), or use Begin OTA Update (household WiFi).";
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
                SendGatewayOtaStop();  // also ends a session started from the UART0 console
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
                // Fresh versions: the gateway is the source of truth, and an axis
                // may have been updated another way since its last DeviceInfo.
                List<AxisID> online = axes.Values.Where(a => a.IsOnline).Select(a => a.ID).ToList();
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
                if (online.Count == 0)
                {
                    LogGatewayOta("No axis is online on CAN.", true);
                    return false;
                }

                string target = gatewayInfoVersion;
                bool force = Checkbox_GatewayOtaForce?.IsChecked == true;
                var lines = new StringBuilder();
                var entries = new List<GatewayOtaAxisEntry>();
                int toUpdate = 0;
                foreach (AxisID axisId in online)
                {
                    string from = ota_axis_versions.TryGetValue(axisId, out string v) ? v : "-";
                    bool equal = GatewayOtaCoordinator.VersionsEqual(from, target);
                    bool downgrade = GatewayOtaCoordinator.CompareVersions(from, target) > 0;
                    string note = equal ? (force ? " (reinstall)" : " (up to date, skipped)")
                                : downgrade ? "  DOWNGRADE"
                                : from == "-" ? " (version unknown)" : string.Empty;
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

                string text =
                    $"Update {toUpdate} axis/axes from the gateway to v{target}?\n\n{lines}\n" +
                    "Axes stop force feedback, reboot and re-home one after another. " +
                    "Keep hands and feet off the controls.\n\n" +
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
                if (Plugin != null) Plugin.SuppressFfbForOta = true;
                btn_gateway_ota_stop.IsEnabled = true;
                btn_start_ota.IsEnabled = false;
                TextBlock_GatewayOtaHint.Text = string.Empty;
                Border_GatewayOtaHighlight.BorderBrush = Brushes.Transparent;
                coordinator.Start(entries, target, force, gatewayOtaStartUtc);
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

            Say($"Gateway runs v{gatewayInfoVersion}. Waiting for the axes on CAN...");
            deadline = DateTime.UtcNow + AxesOnlineWait;
            while (!axes.Values.Any(a => a.IsOnline) && DateTime.UtcNow < deadline)
            {
                await Task.Delay(200);
            }
            // The rest of the axes re-register within a few CAN pings.
            await Task.Delay(TimeSpan.FromSeconds(3));
            if (!axes.Values.Any(a => a.IsOnline))
            {
                Say("No axis came online on CAN.");
                return;
            }

            gatewayOtaExtraLog = sink;
            if (!await StartGatewayOtaAsync())
            {
                gatewayOtaExtraLog = null;
            }
        }
    }
}
