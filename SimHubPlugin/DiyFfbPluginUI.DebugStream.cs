using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Windows;
using System.Windows.Media;

namespace DiyFfb
{
    // Plan 32 phase 3: debug stream of one axis (per-loop load cell samples,
    // relayed by the gateway as DebugSampleBatch) recorded to CSV.
    // Threads: batches go from the serial reader thread straight into
    // DebugStreamRecorder (counters + queue, writer thread does the disk I/O);
    // the lease is renewed by a System.Threading.Timer so a busy UI can't let it
    // lapse (WriteMessage is serialised by AsyncSerial's write lock); everything
    // else runs on the UI thread (buttons, stateUiTimer).
    public partial class DiyFfbPluginUI
    {
        private const uint DebugStreamLeaseMs = 5000;
        private const int DebugStreamRenewMs = 2000;
        private static readonly TimeSpan DebugStreamNoDataWarn = TimeSpan.FromSeconds(3);
        private static readonly TimeSpan DebugStreamUiInterval = TimeSpan.FromMilliseconds(250);

        private sealed class DebugStreamState
        {
            public AxisID Axis;
            public bool FullRate;
            public bool Raw;
        }

        private readonly DebugStreamRecorder debugStreamRecorder = new DebugStreamRecorder();
        private readonly Dictionary<AxisID, uint> axisInfoCapabilities = new Dictionary<AxisID, uint>();
        private volatile DebugStreamState debugStreamActive;
        private System.Threading.Timer debugStreamLeaseTimer;
        private DateTime debugStreamStartUtc;
        private DateTime debugStreamUiUtc;
        private long debugStreamSamplesPrev;
        private DateTime debugStreamRateUtc;
        private double debugStreamRate;
        private bool debugStreamNoDataShown;

        private void InitDebugStreamUi()
        {
            ComboBox_DebugStreamAxis.Items.Clear();
            for (AxisID id = AxisID._1; id <= AxisID._8; id++)
            {
                ComboBox_DebugStreamAxis.Items.Add("Axis " + (int)id);
            }
            ComboBox_DebugStreamAxis.SelectedIndex = 0;
        }

        // DeviceInfo of an axis (UI thread, HandleMessage).
        private void OnAxisCapabilities(AxisID axisId, uint capabilities)
        {
            axisInfoCapabilities[axisId] = capabilities;
        }

        private void btn_debug_stream_start_Click(object sender, RoutedEventArgs e)
        {
            if (debugStreamActive != null)
            {
                StopDebugStream("stopped");
            }
            else
            {
                StartDebugStream();
            }
        }

        private void btn_debug_stream_folder_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                Directory.CreateDirectory(DebugStreamRecorder.Folder);
                System.Diagnostics.Process.Start("explorer.exe", "\"" + DebugStreamRecorder.Folder + "\"");
            }
            catch (Exception ex)
            {
                SetDebugOutput("Debug stream: cannot open the folder: " + ex.Message, UiLogLevel.Warning);
            }
        }

        private void StartDebugStream()
        {
            if (!GatewayPortOpen)
            {
                SetDebugOutput("Debug stream: connect the gateway first.", UiLogLevel.Warning);
                return;
            }
            bool fullRate = Toggle_DebugStreamFullRate.IsChecked == true;
            bool raw = Toggle_DebugStreamRaw.IsChecked == true;
            if (!fullRate && !raw)
            {
                SetDebugOutput("Debug stream: select Full rate and/or Raw load cell.", UiLogLevel.Warning);
                return;
            }
            AxisID axisId = (AxisID)(ComboBox_DebugStreamAxis.SelectedIndex + 1);
            if (axisId < AxisID._1 || axisId > AxisID._8)
            {
                return;
            }

            // Capability gate (DeviceCapability.DebugStream, firmware 0.4.22+): refuse
            // when a device is known to lack it; unknown (no DeviceInfo yet) is tried.
            uint cap = (uint)DeviceCapability.DebugStream;
            if (gatewayInfoUtc != DateTime.MinValue && (gatewayInfoCapabilities & cap) == 0)
            {
                SetDebugOutput($"Debug stream: the gateway firmware ({gatewayInfoVersion}) has no debug streaming, 0.4.22 or newer needed.", UiLogLevel.Warning);
                return;
            }
            if (axisInfoCapabilities.TryGetValue(axisId, out uint axisCaps))
            {
                if ((axisCaps & cap) == 0)
                {
                    SetDebugOutput($"Debug stream: axis {(int)axisId} firmware has no debug streaming, 0.4.22 or newer needed.", UiLogLevel.Warning);
                    return;
                }
            }
            else
            {
                SendAxisDeviceInfoRequest(axisId);  // for next time; try anyway
            }

            var state = new DebugStreamState { Axis = axisId, FullRate = fullRate, Raw = raw };
            try
            {
                debugStreamRecorder.Start(axisId, BuildDebugStreamHeader(state));
            }
            catch (Exception ex)
            {
                SetDebugOutput("Debug stream: cannot create the CSV file: " + ex.Message, UiLogLevel.Error);
                return;
            }

            debugStreamActive = state;
            debugStreamStartUtc = DateTime.UtcNow;
            debugStreamRateUtc = debugStreamStartUtc;
            debugStreamSamplesPrev = 0;
            debugStreamRate = 0;
            debugStreamNoDataShown = false;
            SendDebugStreamRequest(state, stop: false);
            debugStreamLeaseTimer = new System.Threading.Timer(_ => RenewDebugStreamLease(), null, DebugStreamRenewMs, DebugStreamRenewMs);

            btn_debug_stream_start.Content = "Stop";
            ComboBox_DebugStreamAxis.IsEnabled = false;
            Toggle_DebugStreamFullRate.IsEnabled = false;
            Toggle_DebugStreamRaw.IsEnabled = false;
            TextBlock_DebugStream.Text = $"axis {(int)axisId}: waiting for data";
            TextBlock_DebugStream.ClearValue(System.Windows.Controls.TextBlock.ForegroundProperty);
            SetDebugOutput($"Debug stream: axis {(int)axisId} requested (full rate {(fullRate ? 1 : 0)}, raw {(raw ? 1 : 0)}), recording to {debugStreamRecorder.FilePath}");
        }

        private void StopDebugStream(string reason, UiLogLevel level = UiLogLevel.Info)
        {
            DebugStreamState state = debugStreamActive;
            if (state == null)
            {
                return;
            }
            debugStreamActive = null;
            debugStreamLeaseTimer?.Dispose();
            debugStreamLeaseTimer = null;
            if (GatewayPortOpen)
            {
                SendDebugStreamRequest(state, stop: true);
            }
            debugStreamRecorder.Stop();

            btn_debug_stream_start.Content = "Start";
            ComboBox_DebugStreamAxis.IsEnabled = true;
            Toggle_DebugStreamFullRate.IsEnabled = true;
            Toggle_DebugStreamRaw.IsEnabled = true;
            string summary = string.Format(CultureInfo.InvariantCulture,
                "axis {0} {1}: {2} rows, {3} gaps, lost {4}, dropped {5}",
                (int)state.Axis, reason, debugStreamRecorder.RowsWritten, debugStreamRecorder.Gaps,
                debugStreamRecorder.LostSamples, debugStreamRecorder.DroppedBatches);
            TextBlock_DebugStream.Text = summary + "\n" + Path.GetFileName(debugStreamRecorder.FilePath ?? "");
            TextBlock_DebugStream.Foreground = Brushes.Gray;
            string error = debugStreamRecorder.WriterError;
            SetDebugOutput("Debug stream: " + summary + ", file " + debugStreamRecorder.FilePath +
                           (error != null ? " (write error: " + error + ")" : ""), error != null ? UiLogLevel.Error : level);
        }

        // Lease timer thread.
        private void RenewDebugStreamLease()
        {
            DebugStreamState state = debugStreamActive;
            if (state == null || !GatewayPortOpen)
            {
                return;
            }
            SendDebugStreamRequest(state, stop: false);
        }

        private void SendDebugStreamRequest(DebugStreamState state, bool stop)
        {
            var msg = new Message
            {
                AxisAction = new AxisAction
                {
                    AxisId = state.Axis,
                    DebugStream = new DebugStreamRequest
                    {
                        FullRate = !stop && state.FullRate,
                        RawLoadCell = !stop && state.Raw,
                        LeaseMs = DebugStreamLeaseMs,
                    },
                },
            };
            try
            {
                Plugin?.ESPsync_serialPort?.WriteMessage(msg);
            }
            catch (Exception)
            {
                // port closing; the axis lease expires by itself
            }
        }

        private List<string> BuildDebugStreamHeader(DebugStreamState state)
        {
            var inv = CultureInfo.InvariantCulture;
            var lines = new List<string>
            {
                "DIY FFB debug stream (Plan 32), recorded " + DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss", inv),
                "axis " + (int)state.Axis + ", full_rate " + (state.FullRate ? 1 : 0) + ", raw_load_cell " + (state.Raw ? 1 : 0),
                "gateway firmware " + (gatewayInfoVersion ?? "unknown"),
                "nominal sample period 960 us (ADS1256 1041 SPS); t_s = (seq - first seq) * sample_period_us",
            };
            if (axes.TryGetValue(state.Axis, out Axis axis) && axis.HasAxisConfig && axis.Config != null)
            {
                AxisConfig c = axis.Config;
                string filter;
                switch (c.LoadCellFilterConfigCase)
                {
                    case AxisConfig.LoadCellFilterConfigOneofCase.KfConstVel:
                        filter = c.KfConstVel.BandwidthHz > 0f
                            ? "kalman bandwidth " + c.KfConstVel.BandwidthHz.ToString("0.0", System.Globalization.CultureInfo.InvariantCulture) + " Hz"
                            : "kalman bandwidth default (10 Hz)";
                        break;
                    case AxisConfig.LoadCellFilterConfigOneofCase.FilterNone:
                        filter = "none";
                        break;
                    default:
                        filter = "not set (firmware: kalman default 10 Hz)";
                        break;
                }
                lines.Add("load cell filter " + filter + ", f_max_loadcell " + c.FMaxLoadcell + " N, inverted " + (c.BLoadcellInverted ? 1 : 0));
            }
            else
            {
                lines.Add("axis config not received yet (filter settings unknown)");
            }
            lines.Add("load cell variance estimate: not reported by the firmware (see the axis boot log 'variance est.')");
            lines.Add("raw_kg = before spike rejection and median-of-3, kalman_kg = filter output, 0.1 g resolution; empty when raw_valid = 0");
            lines.Add("gap_before = samples missing before this row; fp_fresh = 1 if a new force/position frame arrived for this loop;");
            lines.Add("raw_valid: 1, 0 (full rate only), sat (saturated at +-838.8 kg); loop_us = previous loop runtime (4 us steps);");
            lines.Add("gw_time_us = gateway clock when the batch's first sample arrived");
            return lines;
        }

        // stateUiTimer (UI thread).
        private void UpdateDebugStreamUi()
        {
            DebugStreamState state = debugStreamActive;
            if (state == null)
            {
                return;
            }
            DateTime now = DateTime.UtcNow;
            if (!GatewayPortOpen)
            {
                StopDebugStream("stopped, gateway disconnected", UiLogLevel.Warning);
                return;
            }
            if (now - debugStreamUiUtc < DebugStreamUiInterval)
            {
                return;
            }
            debugStreamUiUtc = now;

            long samples = debugStreamRecorder.SamplesTotal;
            double dt = (now - debugStreamRateUtc).TotalSeconds;
            if (dt >= 1.0)
            {
                debugStreamRate = (samples - debugStreamSamplesPrev) / dt;
                debugStreamSamplesPrev = samples;
                debugStreamRateUtc = now;
            }

            DateTime last = debugStreamRecorder.LastBatchUtc;
            bool noData = samples == 0 ? now - debugStreamStartUtc > DebugStreamNoDataWarn
                                       : now - last > DebugStreamNoDataWarn;
            if (noData)
            {
                TextBlock_DebugStream.Text = $"axis {(int)state.Axis}: no data (refused, offline, or firmware < 0.4.22? see the log)";
                TextBlock_DebugStream.Foreground = Brushes.Orange;
                if (!debugStreamNoDataShown)
                {
                    debugStreamNoDataShown = true;
                    SetDebugOutput($"Debug stream: no samples from axis {(int)state.Axis} for {(int)DebugStreamNoDataWarn.TotalSeconds} s.", UiLogLevel.Warning);
                }
                return;
            }
            debugStreamNoDataShown = false;
            long lost = debugStreamRecorder.LostSamples;
            long dropped = debugStreamRecorder.DroppedBatches;
            TextBlock_DebugStream.Text = string.Format(CultureInfo.InvariantCulture,
                "axis {0}: {1:0}/s, lost {2}, dropped {3}\n{4} rows, {5} s\n{6}",
                (int)state.Axis, debugStreamRate, lost, dropped, debugStreamRecorder.RowsWritten,
                (int)(now - debugStreamStartUtc).TotalSeconds, Path.GetFileName(debugStreamRecorder.FilePath ?? ""));
            if (lost > 0 || dropped > 0 || debugStreamRecorder.WriterError != null)
            {
                TextBlock_DebugStream.Foreground = Brushes.Orange;
            }
            else
            {
                TextBlock_DebugStream.ClearValue(System.Windows.Controls.TextBlock.ForegroundProperty);
            }
        }

        // UpdateCanBusStatsUi (UI thread): the gateway refused our request.
        private void OnCanBusStatsForDebugStream(CanBusStats stats)
        {
            DebugStreamState state = debugStreamActive;
            if (state == null)
            {
                return;
            }
            uint bit = 1u << ((int)state.Axis - 1);
            if ((stats.DebugRefusedAxes & bit) != 0)
            {
                StopDebugStream("refused by the gateway (reason in the gateway log)", UiLogLevel.Warning);
            }
        }
    }
}
