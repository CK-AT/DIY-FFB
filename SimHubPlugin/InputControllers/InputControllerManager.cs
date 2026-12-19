using System;
using System.Collections.Generic;
using System.IO.Ports;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using DiyFfb.InputControllerProtocol;

namespace DiyFfb.InputControllers
{
    /// <summary>
    /// Finds InputControllers on USB and keeps one <see cref="InputControllerConnection"/>
    /// per board (Plan 30 §8), independent of the gateway connection.
    ///
    /// Boards are tracked by USB serial number: an identity change makes the board
    /// restart as a new USB device (new PID, new COM port), and the connection
    /// object, with everything the UI knows about it, follows it there. A
    /// connection is never dropped from the list, only marked offline.
    /// </summary>
    public sealed class InputControllerManager : IDisposable
    {
        private const int TickMs = 1000;
        // A WMI scan costs tens to hundreds of ms. Between forced scans, only scan
        // when the registry's COM list changed or a known board is waiting for its
        // port (the same 2 s rhythm as the gateway's auto-reconnect).
        private const int ScanEveryTicks = 2;
        private const int ForcedScanMs = 10000;

        private readonly object sync = new object();
        private readonly List<InputControllerConnection> connections = new List<InputControllerConnection>();
        private readonly InputControllerBackupStore backups;
        private Timer timer;
        private int tickBusy;
        // The device scan runs on its own task, NOT inside Tick(): a WMI scan can
        // take seconds on a slow PC, and while it ran inside Tick() every following
        // tick was skipped (tickBusy) -- no Service(), so no stream keep-alive. A
        // scan longer than the firmware's 5 s keep-alive timeout would stop the
        // stream. (Suspected for the 2026-12-19 live-view gaps, but those turned out
        // to be a millis() wrap in the firmware, fixed in 0.2.8; this stays as
        // robustness: keep-alives never wait for device discovery.)
        private int scanBusy;
        private const int SlowScanLogMs = 1500;
        private int suspendCount;
        private long tickCount;
        private string lastPortNames;
        private DateTime lastScanUtc = DateTime.MinValue;
        private int listVersion;
        private bool retryPending;
        private volatile bool disposed;

        public InputControllerManager(InputControllerBackupStore backups)
        {
            this.backups = backups;
        }

        public InputControllerBackupStore Backups => backups;

        /// <summary>Bumped when a connection is added or removed.</summary>
        public int ListVersion => Volatile.Read(ref listVersion);

        public IReadOnlyList<InputControllerConnection> Connections
        {
            get { lock (sync) return connections.ToArray(); }
        }

        public InputControllerConnection Find(string serial)
        {
            if (string.IsNullOrEmpty(serial)) return null;
            lock (sync) return connections.FirstOrDefault(c => c.Serial == serial);
        }

        public void Start()
        {
            if (timer == null)
            {
                timer = new Timer(_ => Tick(), null, 500, TickMs);
            }
        }

        public void Dispose()
        {
            disposed = true;
            timer?.Dispose();
            timer = null;
            SpinWait.SpinUntil(() => Volatile.Read(ref tickBusy) == 0 && Volatile.Read(ref scanBusy) == 0, 3000);
            foreach (var c in Connections)
            {
                c.StopStream();
                c.Close(InputControllerLinkState.Offline, "Plugin stopped");
            }
        }

        /// <summary>
        /// Releases every controller port for a USB flash, the same way the gateway
        /// yields (Plan 29 §4.5): closes them and keeps the reconnect away until the
        /// handle is disposed, including the board's re-enumeration after the flash.
        /// All controllers, not only the target: the flasher finds the board again
        /// by role and may touch any app port, and a board in the ROM or behind a
        /// CH343 can't be tied to a connection. Controllers keep working as HID
        /// meanwhile; only the protocol link pauses.
        /// </summary>
        public IDisposable Suspend()
        {
            Interlocked.Increment(ref suspendCount);
            // A tick already past its suspend check finishes (and maybe opens) first.
            SpinWait.SpinUntil(() => Volatile.Read(ref tickBusy) == 0 && Volatile.Read(ref scanBusy) == 0, 5000);
            foreach (var c in Connections)
            {
                c.Close(InputControllerLinkState.Suspended, "Port released for the USB flasher");
            }
            return new Suspension(this);
        }

        private sealed class Suspension : IDisposable
        {
            private InputControllerManager manager;

            public Suspension(InputControllerManager manager)
            {
                this.manager = manager;
            }

            public void Dispose()
            {
                InputControllerManager m = Interlocked.Exchange(ref manager, null);
                if (m == null) return;
                m.lastPortNames = null;  // scan on the next tick
                Interlocked.Decrement(ref m.suspendCount);
            }
        }

        // ---------------------------------------------------------- timer

        private void Tick()
        {
            if (Interlocked.Exchange(ref tickBusy, 1) == 1) return;
            try
            {
                if (Volatile.Read(ref suspendCount) > 0) return;

                if (disposed) return;

                foreach (var c in Connections)
                {
                    bool wasOpen = c.IsOpen;
                    c.Service();
                    // Link lost or a restart is due: the port may come back under the
                    // same COM name, which the name check below can't see.
                    if (wasOpen && !c.IsOpen) retryPending = true;
                }

                if (++tickCount % ScanEveryTicks == 0 && Volatile.Read(ref scanBusy) == 0 && ScanNeeded())
                {
                    // One scan at a time, off the tick thread (see scanBusy). Set the
                    // flag before the suspend re-check: Suspend() waits for it, so
                    // either it sees us busy and waits, or we see it here and back off.
                    if (Interlocked.Exchange(ref scanBusy, 1) == 1) return;
                    if (Volatile.Read(ref suspendCount) > 0 || disposed)
                    {
                        Interlocked.Exchange(ref scanBusy, 0);
                        return;
                    }
                    Task.Run(() =>
                    {
                        var sw = System.Diagnostics.Stopwatch.StartNew();
                        try
                        {
                            if (Volatile.Read(ref suspendCount) == 0 && !disposed) Scan();
                        }
                        catch (Exception)
                        {
                            // Never let a scan error escape the task.
                        }
                        finally
                        {
                            Interlocked.Exchange(ref scanBusy, 0);
                        }
                        if (sw.ElapsedMilliseconds > SlowScanLogMs)
                        {
                            foreach (var c in Connections)
                            {
                                if (c.IsOpen) c.Note($"device scan took {sw.ElapsedMilliseconds} ms (runs in the background, the live stream keeps going)");
                            }
                        }
                    });
                }
            }
            catch (Exception)
            {
                // Never let a scan error kill the timer thread.
            }
            finally
            {
                Interlocked.Exchange(ref tickBusy, 0);
            }
        }

        private bool ScanNeeded()
        {
            string names;
            try
            {
                names = string.Join(",", SerialPort.GetPortNames().OrderBy(n => n, StringComparer.OrdinalIgnoreCase));
            }
            catch (Exception)
            {
                names = null;
            }

            bool changed = names == null || names != lastPortNames;
            lastPortNames = names;
            return changed || retryPending || (DateTime.UtcNow - lastScanUtc).TotalMilliseconds >= ForcedScanMs;
        }

        private void Scan()
        {
            lastScanUtc = DateTime.UtcNow;
            List<UsbPort> ports = UsbDeviceScanner.GetPorts(forceRefresh: true)
                .Where(p => p.Role == UsbPortRole.InputController)
                .ToList();

            lock (sync)
            {
                // Ports that disappeared: release them. A restarting board keeps
                // saying so until it's back.
                foreach (var c in connections)
                {
                    if (c.IsOpen && !ports.Any(p => SamePort(p, c)))
                    {
                        bool restarting = c.LinkState == InputControllerLinkState.Restarting;
                        c.Close(restarting ? InputControllerLinkState.Restarting : InputControllerLinkState.Offline,
                                restarting ? "Restarting; waiting for it to re-enumerate" : "Disconnected");
                    }
                }

                bool retry = false;
                foreach (UsbPort p in ports)
                {
                    InputControllerConnection c = Match(p);
                    if (c == null)
                    {
                        c = new InputControllerConnection(p, OnConfigReceived, OnSerialLearned);
                        connections.Add(c);
                        Interlocked.Increment(ref listVersion);
                    }
                    if (!c.IsOpen)
                    {
                        // Present but busy (another program, or the dying instance
                        // right after a restart): try again on the next scan tick.
                        if (!c.Open(p)) retry = true;
                    }
                    else
                    {
                        c.UpdateUsb(p);
                    }
                }
                // Released for a flash and not back (yet): say so plainly.
                foreach (var c in connections)
                {
                    if (!c.IsOpen && c.LinkState == InputControllerLinkState.Suspended)
                    {
                        c.Close(InputControllerLinkState.Offline, "Not connected");
                    }
                    else if (!c.IsOpen && c.RestartOverdue)
                    {
                        // E.g. ENTER_BOOTLOADER, or a board that crashes on the way up.
                        c.Close(InputControllerLinkState.Offline, "Didn't come back after the restart");
                    }
                }
                // A restarting board isn't listed for a moment; keep looking for it.
                retryPending = retry || connections.Any(c => c.LinkState == InputControllerLinkState.Restarting);
            }
        }

        /// <summary>The port is the one this connection has open (and still the same board, if both serials are known).</summary>
        private static bool SamePort(UsbPort p, InputControllerConnection c)
        {
            if (!string.Equals(p.Com, c.Com, StringComparison.OrdinalIgnoreCase)) return false;
            return p.UsbSerial == null || c.Serial == null || p.UsbSerial == c.Serial;
        }

        /// <summary>
        /// The connection for a port: by serial if Windows exposes it, else the one
        /// that last used this COM port and isn't connected elsewhere.
        /// </summary>
        private InputControllerConnection Match(UsbPort p)
        {
            if (p.UsbSerial != null)
            {
                var bySerial = connections.FirstOrDefault(c => c.Serial == p.UsbSerial);
                if (bySerial != null) return bySerial;
            }
            return connections.FirstOrDefault(c =>
                string.Equals(c.Com, p.Com, StringComparison.OrdinalIgnoreCase)
                && (c.Serial == null || p.UsbSerial == null)
                && (!c.IsOpen || SamePort(p, c)));
        }

        // Reader thread of a connection.
        private void OnConfigReceived(InputControllerConnection c, InputControllerConfig config)
        {
            backups?.Record(c.Serial, config, c.Info);
        }

        // Reader thread. Without a USB serial from Windows, a board that came back on
        // another COM port got a fresh connection; once its info names the serial,
        // drop the stale offline twin so the list shows the board once.
        private void OnSerialLearned(InputControllerConnection c)
        {
            lock (sync)
            {
                int removed = connections.RemoveAll(other => !ReferenceEquals(other, c) && other.Serial == c.Serial && !other.IsOpen);
                if (removed > 0) Interlocked.Increment(ref listVersion);
            }
        }
    }
}
