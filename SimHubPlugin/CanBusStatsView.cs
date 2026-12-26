using System;
using System.Globalization;
using System.Linq;
using System.Text;

namespace DiyFfb
{
    // Text for the gateway's 1 Hz CanBusStats (Plan 32 phase 0). Pure functions
    // plus a small session aggregate, so the UI code only moves strings around.
    // Frame counts arrive per interval; everything shown is per second.
    internal sealed class CanBusStatsView
    {
        // Plan 32 §4.3 / §5: worst-case bus-load ceiling for admission control.
        public const uint LoadCeilingPermille = 700;

        private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

        public CanBusStats Latest { get; private set; }
        public DateTime LatestUtc { get; private set; }
        public CanBusStats Peak { get; private set; }   // highest worst-case load this session
        public int Samples { get; private set; }
        public ulong TotalRxMissed { get; private set; }
        public ulong TotalRxOverrun { get; private set; }
        public ulong TotalTxDropped { get; private set; }
        public ulong TotalTxFailed { get; private set; }
        public ulong TotalBusErrors { get; private set; }
        public ulong TotalUsbDropped { get; private set; }
        public DateTime SessionStartUtc { get; private set; }

        // A gap this long (gateway reboot, reconnect) starts a new session.
        private static readonly TimeSpan SessionGap = TimeSpan.FromSeconds(5);

        public void Add(CanBusStats s, DateTime nowUtc)
        {
            if (Latest == null || nowUtc - LatestUtc > SessionGap)
            {
                Peak = null;
                Samples = 0;
                TotalRxMissed = TotalRxOverrun = TotalTxDropped = TotalTxFailed = TotalBusErrors = TotalUsbDropped = 0;
                SessionStartUtc = nowUtc;
            }
            Latest = s;
            LatestUtc = nowUtc;
            Samples++;
            TotalRxMissed += s.RxMissed;
            TotalRxOverrun += s.RxOverrun;
            TotalTxDropped += s.TxDropped;
            TotalTxFailed += s.TxFailed;
            TotalBusErrors += s.BusErrors;
            TotalUsbDropped += s.UsbDroppedFrames;
            if (Peak == null || s.LoadWorstPermille > Peak.LoadWorstPermille)
            {
                Peak = s;
            }
        }

        public static bool HasLoss(CanBusStats s) =>
            s.RxMissed > 0 || s.RxOverrun > 0 || s.TxDropped > 0 || s.TxFailed > 0 || s.UsbDroppedFrames > 0;

        public static bool HasProblem(CanBusStats s) =>
            HasLoss(s) || s.BusErrors > 0 || s.LoadWorstPermille > LoadCeilingPermille;

        public static double PerSecond(CanBusStats s, uint count) =>
            s.IntervalMs == 0 ? 0.0 : count * 1000.0 / s.IntervalMs;

        public static uint TotalFrames(CanBusStats s) =>
            s.HsAxisFrames + s.FfbFrames + s.LsAxisFrames + s.IsotpFrames + s.DebugFrames + s.DdsFrames + s.PingFrames + s.OtherFrames;

        private static string Rate(CanBusStats s, uint count) => PerSecond(s, count).ToString("0", Inv);

        private static string Pct(uint permille) => (permille / 10.0).ToString("0.0", Inv) + " %";

        // Short lines for the 160 px gateway column.
        public static string FormatCompact(CanBusStats s)
        {
            var sb = new StringBuilder();
            sb.Append("Load ").Append(Pct(s.LoadWorstPermille)).Append(" worst (").Append(Pct(s.LoadNominalPermille)).Append(" nom)\n");
            sb.Append(Rate(s, TotalFrames(s))).Append(" frames/s, own tx ").Append(Rate(s, s.OwnTxFrames)).Append('\n');
            sb.Append("HS ").Append(Rate(s, s.HsAxisFrames)).Append("  FFB ").Append(Rate(s, s.FfbFrames)).Append("  LS ").Append(Rate(s, s.LsAxisFrames)).Append('\n');
            sb.Append("DDS ").Append(Rate(s, s.DdsFrames)).Append("  ping ").Append(Rate(s, s.PingFrames)).Append("  ISO-TP ").Append(Rate(s, s.IsotpFrames)).Append('\n');
            if (s.DebugFrames > 0 || s.OtherFrames > 0)
            {
                sb.Append("debug ").Append(Rate(s, s.DebugFrames)).Append("  other ").Append(Rate(s, s.OtherFrames)).Append('\n');
            }
            string perAxis = FormatPerAxis(s);
            if (perAxis.Length > 0)
            {
                sb.Append("HS/axis ").Append(perAxis).Append('\n');
            }
            sb.Append("poll gap max ").Append((s.RxPollGapMaxUs / 1000.0).ToString("0.0", Inv)).Append(" ms, drain max ").Append(s.RxDrainMax);
            return sb.ToString();
        }

        // Only the non-zero problem counters; empty when the bus is clean.
        public static string FormatProblems(CanBusStats s)
        {
            var parts = new System.Collections.Generic.List<string>();
            if (s.LoadWorstPermille > LoadCeilingPermille) parts.Add("load > " + Pct(LoadCeilingPermille));
            if (s.RxMissed > 0) parts.Add("RX missed " + s.RxMissed);
            if (s.RxOverrun > 0) parts.Add("RX overrun " + s.RxOverrun);
            if (s.TxDropped > 0) parts.Add("TX dropped " + s.TxDropped);
            if (s.TxFailed > 0) parts.Add("TX failed " + s.TxFailed);
            if (s.BusErrors > 0) parts.Add("bus errors " + s.BusErrors);
            if (s.UsbDroppedFrames > 0) parts.Add("USB dropped " + s.UsbDroppedFrames);
            if (s.Tec > 0 || s.Rec > 0) parts.Add("TEC " + s.Tec + " REC " + s.Rec);
            return string.Join(", ", parts);
        }

        // "1:1000 2:1000 4:100", non-zero axes only (axis numbers are 1-based).
        public static string FormatPerAxis(CanBusStats s)
        {
            return string.Join(" ", s.HsFramesPerAxis
                .Select((count, idx) => new { count, idx })
                .Where(x => x.count > 0)
                .Select(x => (x.idx + 1).ToString(Inv) + ":" + Rate(s, x.count)));
        }

        // One line for the log.
        public static string FormatLogLine(CanBusStats s)
        {
            string problems = FormatProblems(s);
            return "CAN: load " + Pct(s.LoadWorstPermille) + " worst, " + Rate(s, TotalFrames(s)) + " frames/s (HS " + Rate(s, s.HsAxisFrames)
                + ", FFB " + Rate(s, s.FfbFrames) + ", ISO-TP " + Rate(s, s.IsotpFrames) + ")" + (problems.Length > 0 ? "; " + problems : "");
        }

        // Every field, for pasting into a report: the latest interval, the
        // highest-load interval of the session, and the session totals.
        public string FormatFull(DateTime nowUtc)
        {
            var sb = new StringBuilder();
            sb.Append("CAN bus stats (gateway ").Append(Latest != null ? ((int)Latest.GatewayId).ToString(Inv) : "?").Append("), ")
              .Append(nowUtc.ToLocalTime().ToString("yyyy-MM-dd HH:mm:ss", Inv)).Append('\n');
            if (Latest == null)
            {
                sb.Append("no CanBusStats received (gateway firmware >= 0.4.16 needed)\n");
                return sb.ToString();
            }
            sb.Append("session: ").Append(Samples).Append(" intervals since ").Append(SessionStartUtc.ToLocalTime().ToString("HH:mm:ss", Inv)).Append('\n');
            sb.Append("totals: rx_missed ").Append(TotalRxMissed).Append(", rx_overrun ").Append(TotalRxOverrun)
              .Append(", tx_dropped ").Append(TotalTxDropped).Append(", tx_failed ").Append(TotalTxFailed)
              .Append(", bus_errors ").Append(TotalBusErrors).Append(", usb_dropped ").Append(TotalUsbDropped).Append('\n');
            sb.Append("\n[latest]\n").Append(FormatFields(Latest));
            if (Peak != null && !ReferenceEquals(Peak, Latest))
            {
                sb.Append("\n[peak worst-case load this session]\n").Append(FormatFields(Peak));
            }
            return sb.ToString();
        }

        public static string FormatFields(CanBusStats s)
        {
            var sb = new StringBuilder();
            sb.Append("interval_ms ").Append(s.IntervalMs).Append('\n');
            sb.Append("load worst ").Append(Pct(s.LoadWorstPermille)).Append(", nominal ").Append(Pct(s.LoadNominalPermille)).Append('\n');
            sb.Append("frames/s: total ").Append(Rate(s, TotalFrames(s)))
              .Append(", hs ").Append(Rate(s, s.HsAxisFrames))
              .Append(", ffb ").Append(Rate(s, s.FfbFrames))
              .Append(", ls ").Append(Rate(s, s.LsAxisFrames))
              .Append(", isotp ").Append(Rate(s, s.IsotpFrames)).Append(" (own tx ").Append(Rate(s, s.IsotpTxFrames)).Append(')')
              .Append(", dds ").Append(Rate(s, s.DdsFrames))
              .Append(", ping ").Append(Rate(s, s.PingFrames))
              .Append(", debug ").Append(Rate(s, s.DebugFrames))
              .Append(", other ").Append(Rate(s, s.OtherFrames))
              .Append(", own tx ").Append(Rate(s, s.OwnTxFrames)).Append('\n');
            sb.Append("hs frames/s per axis: ").Append(string.Join(" ", s.HsFramesPerAxis.Select((c, i) => (i + 1).ToString(Inv) + ":" + Rate(s, c)))).Append('\n');
            sb.Append("rx_missed ").Append(s.RxMissed).Append(", rx_overrun ").Append(s.RxOverrun)
              .Append(", tx_dropped ").Append(s.TxDropped).Append(", tx_failed ").Append(s.TxFailed)
              .Append(", arb_lost ").Append(s.ArbLost).Append(", bus_errors ").Append(s.BusErrors)
              .Append(", tec ").Append(s.Tec).Append(", rec ").Append(s.Rec)
              .Append(", usb_dropped ").Append(s.UsbDroppedFrames).Append('\n');
            sb.Append("rx_poll_gap_max_us ").Append(s.RxPollGapMaxUs).Append(", rx_drain_max ").Append(s.RxDrainMax)
              .Append(", debug_axes 0x").Append(s.DebugAxes.ToString("X", Inv)).Append(", debug_refused 0x").Append(s.DebugRefusedAxes.ToString("X", Inv)).Append('\n');
            return sb.ToString();
        }
    }
}
