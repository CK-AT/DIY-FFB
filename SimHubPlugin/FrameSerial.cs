using System;
using System.IO;
using System.Threading;
using System.Threading.Tasks;
using System.Threading.Tasks.Dataflow;
using NullFX.CRC;

namespace ProtbufTest
{
    /// <summary>
    /// Splits a byte stream on a delimiter, COBS-decodes each frame and checks the
    /// trailing CRC16-Modbus (little endian). Works on whole read chunks; frames may
    /// span chunks and a chunk may carry many frames. Not thread-safe: one caller.
    /// </summary>
    public class CobsFrameDecoder
    {
        private readonly byte _delimiter;
        private readonly byte[] _accum;   // encoded bytes of the frame in progress
        private readonly byte[] _decoded; // scratch for COBS output
        private int _accum_len;
        private bool _overflow;           // current frame exceeded the limit; skip to next delimiter

        public long FramesOk { get; private set; }
        public long CrcErrors { get; private set; }
        public long DecodeErrors { get; private set; }
        public long OversizeFrames { get; private set; }

        public CobsFrameDecoder(int max_encoded_size, byte delimiter = 0x00)
        {
            _delimiter = delimiter;
            _accum = new byte[max_encoded_size];
            _decoded = new byte[max_encoded_size];
        }

        /// <summary>Drops any partially received frame.</summary>
        public void Reset()
        {
            _accum_len = 0;
            _overflow = false;
        }

        /// <summary>Feeds a chunk; calls on_frame with each valid payload (CRC stripped).</summary>
        public void Push(byte[] buffer, int offset, int count, Action<byte[]> on_frame)
        {
            int pos = offset;
            int end = offset + count;
            while (pos < end)
            {
                int idx = Array.IndexOf(buffer, _delimiter, pos, end - pos);
                int seg_end = idx < 0 ? end : idx;
                int seg_len = seg_end - pos;
                if (!_overflow && seg_len > 0)
                {
                    if (_accum_len + seg_len > _accum.Length)
                    {
                        _overflow = true;
                    }
                    else
                    {
                        Buffer.BlockCopy(buffer, pos, _accum, _accum_len, seg_len);
                        _accum_len += seg_len;
                    }
                }
                if (idx < 0)
                {
                    break;
                }
                if (_overflow)
                {
                    OversizeFrames++;
                }
                else if (_accum_len > 0)
                {
                    var payload = ProcessFrame(_accum_len);
                    if (payload != null)
                    {
                        on_frame(payload);
                    }
                }
                _accum_len = 0;
                _overflow = false;
                pos = idx + 1;
            }
        }

        private byte[] ProcessFrame(int len)
        {
            int decoded_len = CobsDecode(_accum, len, _decoded);
            if (decoded_len < 0)
            {
                DecodeErrors++;
                return null;
            }
            // Need at least one payload byte plus the 2 CRC bytes.
            if (decoded_len < 3)
            {
                DecodeErrors++;
                return null;
            }
            int payload_len = decoded_len - 2;
            ushort crc = Crc16.ComputeChecksum(Crc16Algorithm.Modbus, _decoded, 0, payload_len);
            ushort rx_crc = (ushort)(_decoded[payload_len] | (_decoded[payload_len + 1] << 8));
            if (crc != rx_crc)
            {
                CrcErrors++;
                return null;
            }
            FramesOk++;
            var payload = new byte[payload_len];
            Buffer.BlockCopy(_decoded, 0, payload, 0, payload_len);
            return payload;
        }

        // Standard COBS decode of src[0..len) (no delimiter) into dst. Returns the
        // decoded length, or -1 if the frame is malformed.
        private static int CobsDecode(byte[] src, int len, byte[] dst)
        {
            int i = 0;
            int o = 0;
            while (i < len)
            {
                int code = src[i++];
                if (code == 0)
                {
                    return -1;
                }
                int run = code - 1;
                if (i + run > len)
                {
                    return -1;
                }
                Buffer.BlockCopy(src, i, dst, o, run);
                i += run;
                o += run;
                if (code != 0xFF && i < len)
                {
                    dst[o++] = 0;
                }
            }
            return o;
        }
    }

    public class FrameSerial : AsyncSerial
    {
        // Largest encoded frame accepted between delimiters. The gateway's own RX
        // buffer is 1024 bytes and CAN ISO-TP payloads cap at 512; anything longer is
        // garbage or a lost delimiter and is skipped up to the next delimiter.
        public const int MaxEncodedFrameSize = 2048;
        // Decoded frames waiting for ReceiveFrame; beyond this the oldest are dropped.
        private const int FrameQueueCapacity = 512;

        private byte _break_char;
        private readonly object _decode_lock = new object();
        private readonly CobsFrameDecoder _decoder;
        private readonly BufferBlock<byte[]> _frames = new BufferBlock<byte[]>();
        private readonly Action<byte[]> _enqueue_frame;
        private int _queued_frames;
        private long _dropped_frames;

        /// <param name="max_encoded_frame_size">Frame limit for this port. The gateway default
        /// fits its 1024-byte RX buffer; the InputController's largest config is ~4.9 KB
        /// (nanopb InputControllerMessage_size), so its connection passes more.</param>
        public FrameSerial(string port_name, Int32 baud_rate, byte break_char = 0x00,
                           int max_encoded_frame_size = MaxEncodedFrameSize) : base(port_name, baud_rate) {
            _break_char = break_char;
            _decoder = new CobsFrameDecoder(max_encoded_frame_size, break_char);
            _enqueue_frame = EnqueueFrame;
        }

        /// <summary>Frames dropped because the consumer fell behind the queue limit.</summary>
        public long DroppedFrames { get { return Interlocked.Read(ref _dropped_frames); } }
        public long CrcErrors { get { lock (_decode_lock) return _decoder.CrcErrors + _decoder.DecodeErrors; } }
        public long FramesOk { get { lock (_decode_lock) return _decoder.FramesOk; } }
        public long OversizeFrames { get { lock (_decode_lock) return _decoder.OversizeFrames; } }

        protected override void OnPortOpened()
        {
            lock (_decode_lock)
            {
                _decoder.Reset();
            }
        }

        // Frames are decoded straight from the read chunks; the raw ReceiveData /
        // ReceiveDataTill path of AsyncSerial is not fed for framed ports.
        protected override void OnDataReceived(byte[] buffer, int count)
        {
            lock (_decode_lock)
            {
                _decoder.Push(buffer, 0, count, _enqueue_frame);
            }
        }

        private void EnqueueFrame(byte[] payload)
        {
            _frames.Post(payload);
            if (Interlocked.Increment(ref _queued_frames) > FrameQueueCapacity && _frames.TryReceive(out _))
            {
                Interlocked.Decrement(ref _queued_frames);
                Interlocked.Increment(ref _dropped_frames);
            }
        }

        /// <summary>
        /// Next CRC-valid frame payload. Invalid frames are discarded by the decoder,
        /// so this only returns real frames. max_size is kept for API compatibility;
        /// the limit is MaxEncodedFrameSize.
        /// </summary>
        public async Task<byte[]> ReceiveFrame(int max_size = 500, CancellationToken token = new CancellationToken())
        {
            EnsureOpenForReceive();
            var frame = await _frames.ReceiveAsync(token);
            Interlocked.Decrement(ref _queued_frames);
            return frame;
        }

        public bool WriteFrame(byte[] data)
        {
            MemoryStream ms = new MemoryStream();
            ms.Write(data, 0, data.Length);
            ms.Write(BitConverter.GetBytes(Crc16.ComputeChecksum(Crc16Algorithm.Modbus, data)), 0, 2);
            return WriteData(CobsEncode(ms.ToArray()));
        }

        /// <summary>
        /// Standard COBS encode plus the trailing 0x00 delimiter, matching the
        /// firmware's PacketSerial COBS::decode. Replaces COBS.NET.COBS.Encode, which
        /// emits invalid frames once the input reaches 255 bytes (stray 0x00 /
        /// wrong length codes after a 254-byte non-zero run).
        /// </summary>
        internal static byte[] CobsEncode(byte[] src)
        {
            // Worst case: one overhead byte per 254 data bytes, plus first code and delimiter.
            var dst = new byte[src.Length + src.Length / 254 + 2];
            int code_idx = 0;
            int w = 1;
            byte code = 1;
            foreach (byte b in src)
            {
                if (b == 0)
                {
                    dst[code_idx] = code;
                    code = 1;
                    code_idx = w++;
                }
                else
                {
                    dst[w++] = b;
                    code++;
                    if (code == 0xFF)
                    {
                        dst[code_idx] = code;
                        code = 1;
                        code_idx = w++;
                    }
                }
            }
            dst[code_idx] = code;
            dst[w++] = 0x00;
            Array.Resize(ref dst, w);
            return dst;
        }
    }
}
