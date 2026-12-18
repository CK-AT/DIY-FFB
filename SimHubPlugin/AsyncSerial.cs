using System;
using System.IO;
using System.IO.Ports;
using System.Threading;
using System.Threading.Tasks;
using System.Threading.Tasks.Dataflow;

namespace ProtbufTest
{
    public class AsyncSerial
    {
        // Size of the single reusable read buffer the RX task reads into.
        private const int ReadChunkSize = 4096;
        // Upper bound on raw bytes held for ReceiveData/ReceiveDataTill. If nobody
        // drains them the oldest chunks are dropped instead of growing forever.
        private const int RawRxCapacity = 64 * 1024;

        SerialPort port;
        // Raw receive path: whole read chunks, not single bytes. Subclasses that
        // override OnDataReceived (FrameSerial) never feed it.
        BufferBlock<byte[]> rx_fifo = new BufferBlock<byte[]>();
        int rx_fifo_bytes = 0;
        // Partially consumed chunk; only touched by the (single) raw consumer.
        byte[] rx_pending;
        int rx_pending_offset;
        CancellationTokenSource cts = new CancellationTokenSource();
        bool _auto_reconnect = false;
        private readonly object _write_lock = new object();

        public bool IsOpen { get { return port.IsOpen; } }

        public string PortName {
            get { return port.PortName; }
            set { port.PortName = value; }
        }

        public bool RtsEnable { set {  port.RtsEnable = value; } }
        public bool DtrEnable { set { port.DtrEnable = value; } }

        public AsyncSerial(string port_name, Int32 baud_rate)
        {
            port = new SerialPort(port_name, baud_rate);
        }

        public bool Open(bool auto_reconnect=false)
        {
            _auto_reconnect=auto_reconnect;
            try
            {
                // DTR must be asserted for the native-USB build. The firmware's
                // USBCDC::write bails out on !tud_cdc_n_connected(), and TinyUSB
                // derives "connected" from the DTR line alone -- so with .NET's
                // default DtrEnable=false the device silently discards every byte
                // and the port looks dead. Irrelevant over the old CH343 UART
                // bridge, which is why this was never needed before.
                //
                // Set before Open() so it is applied as part of the open, leaving
                // no window where the device considers the host absent.
                //
                // RTS is deliberately NOT touched. USBCDC::_onLineState runs the
                // esptool reset state machine over DTR/RTS transitions --
                // (!dtr,rts) -> (dtr,rts) -> (dtr,!rts) -> (!dtr,!rts) reboots the
                // chip into the bootloader. Raising DTR alone cannot walk that
                // sequence; raising both would sit one transition away from it.
                // Firmware must therefore detect the host by DTR alone
                // (DiyUsb::host_connected), never by USBCDC's operator bool, which
                // needs DTR AND RTS. Only InputControllerConnection sets RtsEnable
                // (for grips <= 0.2.4, whose reboot trigger is off); see there.
                port.DtrEnable = true;
                port.Open();
                cts.Cancel();
                cts = new CancellationTokenSource();
                OnPortOpened();
                Task.Run(async () => await RxTask(cts.Token));
            }
            catch (FileNotFoundException)
            {
                return false;
            }
            catch (UnauthorizedAccessException)
            {
                return false;
            }
            return true;
        }

        /// <summary>Called after the port opened, before the RX task starts.</summary>
        protected virtual void OnPortOpened() { }

        /// <summary>
        /// Called on the RX task for every chunk read from the port. The buffer is
        /// reused for the next read, so copy what must be kept. The default feeds
        /// the raw ReceiveData/ReceiveDataTill path.
        /// </summary>
        protected virtual void OnDataReceived(byte[] buffer, int count)
        {
            var chunk = new byte[count];
            Buffer.BlockCopy(buffer, 0, chunk, 0, count);
            rx_fifo.Post(chunk);
            if (Interlocked.Add(ref rx_fifo_bytes, count) > RawRxCapacity)
            {
                // Nobody is keeping up: drop the oldest chunks.
                while (Volatile.Read(ref rx_fifo_bytes) > RawRxCapacity && rx_fifo.TryReceive(out var old))
                {
                    Interlocked.Add(ref rx_fifo_bytes, -old.Length);
                }
            }
        }

        /// <summary>Reopens the port if it dropped and auto-reconnect was requested.</summary>
        protected void EnsureOpenForReceive()
        {
            if (!port.IsOpen && _auto_reconnect)
            {
                Open(true);
            }
        }

        private async Task RxTask(CancellationToken token)
        {
            var chunk = new byte[ReadChunkSize];
            while (!token.IsCancellationRequested)
            {
                int num_bytes;
                try
                {
                    num_bytes = await port.BaseStream.ReadAsync(chunk, 0, chunk.Length, token);
                }
                catch (Exception)
                {
                    // Port closed or device gone: back off instead of spinning on the exception.
                    try { await Task.Delay(50, token); } catch (OperationCanceledException) { }
                    continue;
                }
                if (token.IsCancellationRequested) break;
                if (num_bytes <= 0) continue;
                try
                {
                    OnDataReceived(chunk, num_bytes);
                }
                catch (Exception) { }
            }
        }

        // Next raw byte, or -1 on timeout. Awaits only when the current chunk is used up.
        private async Task<int> ReadRawByteAsync(TimeSpan timeout, CancellationToken token)
        {
            if (rx_pending == null || rx_pending_offset >= rx_pending.Length)
            {
                byte[] next;
                try
                {
                    next = await rx_fifo.ReceiveAsync(timeout, token);
                }
                catch (TimeoutException)
                {
                    return -1;
                }
                Interlocked.Add(ref rx_fifo_bytes, -next.Length);
                rx_pending = next;
                rx_pending_offset = 0;
            }
            return rx_pending[rx_pending_offset++];
        }

        public async Task<byte[]> ReceiveData(int max_size=500, int timeout=30)
        {
            EnsureOpenForReceive();
            var ms = new MemoryStream();
            int num_bytes = 0;
            // use timeout for the first byte but reduce to 3ms for successive bytes
            TimeSpan curr_timeout = TimeSpan.FromMilliseconds(timeout);
            while (num_bytes < max_size)
            {
                int item = await ReadRawByteAsync(curr_timeout, CancellationToken.None);
                if (item < 0) break;
                ms.WriteByte((byte)item);
                num_bytes++;
                curr_timeout = TimeSpan.FromMilliseconds(3);
            }
            return ms.ToArray();
        }

        public async Task<byte[]> ReceiveDataTill(byte break_char = 0x00, int max_size = 500, CancellationToken token = new CancellationToken())
        {
            EnsureOpenForReceive();
            var ms = new MemoryStream();
            int num_bytes = 0;
            bool data_received = false;
            while (num_bytes < max_size)
            {
                int item = await ReadRawByteAsync(Timeout.InfiniteTimeSpan, token);
                if (item < 0) break;
                if (item != break_char)
                {
                    ms.WriteByte((byte)item);
                    num_bytes++;
                    data_received = true;
                }
                else if (data_received)
                {
                    ms.WriteByte((byte)item);
                    break;
                }
            }
            return ms.ToArray();
        }

        public bool WriteData(byte[] data)
        {
            if (!port.IsOpen && _auto_reconnect)
            {
                if (!Open(true)) return false;
            }
            if (port.IsOpen)
            {
                lock (_write_lock)
                {
                    port.Write(data, 0, data.Length);
                }
                return true;
            }
            return false;
        }

        public void Close()
        {
            _auto_reconnect = false;
            cts.Cancel();
            port.Close();
        }
    }
}
