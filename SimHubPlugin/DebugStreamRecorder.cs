using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using System.Threading;

namespace DiyFfb
{
    // Debug stream recorder (Plan 32 phase 3). DebugSampleBatch messages arrive
    // on the serial reader thread (OnBatch): only counters are updated there and
    // the batch is queued. One writer thread decodes and writes the CSV, so disk
    // I/O never blocks the reader. The UI reads the counters from its timer.
    internal sealed class DebugStreamRecorder : IDisposable
    {
        public const int RecordSize = 16;
        public const int RecordFormat = 1;
        public const float LsbPerKg = 10000.0f;  // 0.1 g per LSB
        public const int Int24Max = 0x7FFFFF;

        public const byte FlagRawValid = 0x01;
        public const byte FlagFpFresh = 0x02;
        public const byte FlagSeqSynthetic = 0x04;
        public const byte FlagRawSaturated = 0x08;

        public const string CsvColumns =
            "t_s,seq,gap_before,raw_kg,kalman_kg,f_contact_N,x_contact_mm,fp_fresh,raw_valid,loop_us,gw_time_us";

        public struct Sample
        {
            public uint Seq;
            public int Raw;       // int24, 0.1 g/LSB
            public int Kalman;
            public byte LoopUnits; // 4 us units, 255 = >= 1020 us
            public byte Flags;
            public float Force;   // N
            public float Position; // mm
        }

        public static string Folder =>
            Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "DiyFfbPlugin", "debug_streams");

        // Little-endian int24, sign-extended. Golden vectors: firmware test_debug_stream_native.
        public static int DecodeInt24(byte[] b, int offset)
        {
            int u = b[offset] | (b[offset + 1] << 8) | (b[offset + 2] << 16);
            if ((u & 0x800000) != 0) u |= unchecked((int)0xFF000000);
            return u;
        }

        // Pure decode of one batch (format 1); records with seq first_seq + i.
        public static List<Sample> Decode(DebugSampleBatch batch)
        {
            var list = new List<Sample>();
            if (batch == null || batch.Format != RecordFormat || batch.Samples == null) return list;
            byte[] data = batch.Samples.ToByteArray();
            int n = data.Length / RecordSize;
            for (int i = 0; i < n; i++)
            {
                int o = i * RecordSize;
                list.Add(new Sample
                {
                    Seq = batch.FirstSeq + (uint)i,
                    Raw = DecodeInt24(data, o),
                    Kalman = DecodeInt24(data, o + 3),
                    LoopUnits = data[o + 6],
                    Flags = data[o + 7],
                    Force = BitConverter.ToSingle(data, o + 8),
                    Position = BitConverter.ToSingle(data, o + 12),
                });
            }
            return list;
        }

        // --- counters (reader thread writes, UI reads) ---------------------------
        private long samplesTotal;
        private long batchesTotal;
        private long lastLost;
        private long lastDropped;
        private long lastBatchTicksUtc;
        private long rowsWritten;
        private long gapsSeen;

        public long SamplesTotal => Interlocked.Read(ref samplesTotal);
        public long LostSamples => Interlocked.Read(ref lastLost);
        public long DroppedBatches => Interlocked.Read(ref lastDropped);
        public long RowsWritten => Interlocked.Read(ref rowsWritten);
        public long Gaps => Interlocked.Read(ref gapsSeen);
        public DateTime LastBatchUtc => new DateTime(Interlocked.Read(ref lastBatchTicksUtc), DateTimeKind.Utc);

        // --- recording session -----------------------------------------------------
        private readonly object sessionLock = new object();
        private BlockingCollection<DebugSampleBatch> queue;
        private Thread writer;
        private volatile int recordingAxis;  // AxisID value, 0 = none
        public string FilePath { get; private set; }
        public string WriterError { get; private set; }
        public bool Recording => recordingAxis != 0;

        // UI thread. Opens the CSV and starts the writer thread.
        public void Start(AxisID axis, IEnumerable<string> headerLines)
        {
            Stop();
            Directory.CreateDirectory(Folder);
            string path = Path.Combine(Folder, $"axis{(int)axis}_{DateTime.Now:yyyyMMdd_HHmmss}.csv");
            var stream = new StreamWriter(path, false, new UTF8Encoding(false), 65536);
            foreach (var line in headerLines)
            {
                stream.WriteLine("# " + line);
            }
            stream.WriteLine(CsvColumns);
            lock (sessionLock)
            {
                Interlocked.Exchange(ref samplesTotal, 0);
                Interlocked.Exchange(ref batchesTotal, 0);
                Interlocked.Exchange(ref lastLost, 0);
                Interlocked.Exchange(ref lastDropped, 0);
                Interlocked.Exchange(ref rowsWritten, 0);
                Interlocked.Exchange(ref gapsSeen, 0);
                WriterError = null;
                FilePath = path;
                var q = new BlockingCollection<DebugSampleBatch>(new ConcurrentQueue<DebugSampleBatch>(), 4096);
                queue = q;
                writer = new Thread(() => WriterLoop(q, stream)) { IsBackground = true, Name = "DebugStreamWriter" };
                writer.Start();
                recordingAxis = (int)axis;
            }
        }

        // UI thread. Writes what is queued, closes the file.
        public void Stop()
        {
            Thread t;
            lock (sessionLock)
            {
                recordingAxis = 0;
                queue?.CompleteAdding();
                queue = null;
                t = writer;
                writer = null;
            }
            t?.Join(3000);
        }

        // Serial reader thread: counters + queue, never blocks.
        public void OnBatch(DebugSampleBatch batch)
        {
            int count = batch.Samples != null ? batch.Samples.Length / RecordSize : 0;
            Interlocked.Add(ref samplesTotal, count);
            Interlocked.Increment(ref batchesTotal);
            Interlocked.Exchange(ref lastLost, batch.LostSamples);
            Interlocked.Exchange(ref lastDropped, batch.DroppedBatches);
            Interlocked.Exchange(ref lastBatchTicksUtc, DateTime.UtcNow.Ticks);
            if ((int)batch.AxisId != recordingAxis) return;
            BlockingCollection<DebugSampleBatch> q;
            lock (sessionLock) q = queue;
            try
            {
                q?.TryAdd(batch);
            }
            catch (InvalidOperationException) { }  // completed by Stop meanwhile
        }

        private void WriterLoop(BlockingCollection<DebugSampleBatch> q, StreamWriter stream)
        {
            var inv = CultureInfo.InvariantCulture;
            bool haveSeq0 = false;
            uint seq0 = 0;
            uint expected = 0;
            var lastFlush = DateTime.UtcNow;
            var sb = new StringBuilder(128);
            try
            {
                while (!q.IsCompleted)
                {
                    DebugSampleBatch batch;
                    if (!q.TryTake(out batch, 200))
                    {
                        if (DateTime.UtcNow - lastFlush > TimeSpan.FromSeconds(1)) { stream.Flush(); lastFlush = DateTime.UtcNow; }
                        continue;
                    }
                    double period = batch.SamplePeriodUs > 0 ? batch.SamplePeriodUs : 960;
                    foreach (var s in Decode(batch))
                    {
                        if (!haveSeq0)
                        {
                            haveSeq0 = true;
                            seq0 = s.Seq;
                            expected = s.Seq;
                        }
                        long gap = (long)s.Seq - expected;
                        if (gap < 0) gap = 0;  // stream restarted with a new seq base: not a gap
                        if (gap > 0) Interlocked.Increment(ref gapsSeen);
                        expected = s.Seq + 1;
                        bool rawValid = (s.Flags & FlagRawValid) != 0;
                        sb.Clear();
                        sb.Append(((s.Seq - seq0) * period / 1e6).ToString("0.000000", inv)).Append(',');
                        sb.Append(s.Seq).Append(',');
                        sb.Append(gap).Append(',');
                        if (rawValid)
                        {
                            sb.Append((s.Raw / LsbPerKg).ToString("0.0000", inv)).Append(',');
                            sb.Append((s.Kalman / LsbPerKg).ToString("0.0000", inv)).Append(',');
                        }
                        else
                        {
                            sb.Append(",,");
                        }
                        sb.Append(s.Force.ToString("0.###", inv)).Append(',');
                        sb.Append(s.Position.ToString("0.####", inv)).Append(',');
                        sb.Append((s.Flags & FlagFpFresh) != 0 ? '1' : '0').Append(',');
                        sb.Append(rawValid ? ((s.Flags & FlagRawSaturated) != 0 ? "sat" : "1") : "0").Append(',');
                        if (rawValid) sb.Append(s.LoopUnits >= 255 ? ">=1020" : (s.LoopUnits * 4).ToString(inv));
                        sb.Append(',');
                        sb.Append(batch.GatewayTimeUs);
                        stream.WriteLine(sb.ToString());
                        Interlocked.Increment(ref rowsWritten);
                    }
                    if (DateTime.UtcNow - lastFlush > TimeSpan.FromSeconds(1)) { stream.Flush(); lastFlush = DateTime.UtcNow; }
                }
            }
            catch (Exception ex)
            {
                WriterError = ex.Message;
            }
            finally
            {
                try { stream.Dispose(); } catch (Exception) { }
            }
        }

        public void Dispose()
        {
            Stop();
        }
    }
}
