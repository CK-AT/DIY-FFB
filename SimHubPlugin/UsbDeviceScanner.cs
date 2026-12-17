using System;
using System.Collections.Generic;
using System.IO.Ports;
using System.Linq;
using System.Management;
using System.Runtime.InteropServices;
using System.Text;
using System.Text.RegularExpressions;

namespace DiyFfb
{
    public enum UsbPortRole
    {
        Unknown,
        Gateway,
        Axis,
        InputController,
        EspRom,
        UsbUart,
    }

    /// <summary>
    /// A COM port that is present right now, classified by its USB VID/PID.
    /// Identities are assigned by the firmware at runtime
    /// (CommManager::setup_joystick): gateway N = 303B:8210+N, axis N = 303B:8220+N.
    /// InputControllers (Plan 30) pick their own PID from 303B:8230..823F.
    /// </summary>
    public sealed class UsbPort
    {
        public const int InputControllerPidMin = 0x8230;
        public const int InputControllerPidMax = 0x823F;

        public string Com { get; }
        public int Vid { get; }
        public int Pid { get; }
        public UsbPortRole Role { get; }

        /// <summary>
        /// Gateway/axis index taken from the PID; for an InputController its offset
        /// in the 0x8230 block; -1 for other roles.
        /// </summary>
        public int Index { get; }

        /// <summary>
        /// USB serial number (iSerialNumber) of the device the port belongs to, read
        /// from the composite parent's instance id; null if Windows didn't use it as
        /// the instance id or it wasn't looked up. Only resolved for InputControllers.
        /// Our firmware reports the lowercase-hex eFuse MAC; this is lowercased too.
        /// </summary>
        public string UsbSerial { get; }

        /// <summary>USB product string (iProduct) as Windows read it at enumeration; may be null.</summary>
        public string ProductName { get; }

        public string Label { get; }

        public int ComNumber
        {
            get
            {
                int n;
                return Com.StartsWith("COM", StringComparison.OrdinalIgnoreCase)
                    && int.TryParse(Com.Substring(3), out n) ? n : int.MaxValue;
            }
        }

        public UsbPort(string com, int vid = -1, int pid = -1, string usbSerial = null, string productName = null)
        {
            Com = com;
            Vid = vid;
            Pid = pid;
            UsbSerial = usbSerial;
            ProductName = productName;

            int index;
            Role = Classify(vid, pid, out index);
            Index = index;
            Label = BuildLabel(com, Role, index, vid, productName);
        }

        public override string ToString() => Label;

        public static bool IsInputControllerPid(int pid)
        {
            return pid >= InputControllerPidMin && pid <= InputControllerPidMax;
        }

        private static UsbPortRole Classify(int vid, int pid, out int index)
        {
            index = -1;
            if (vid == 0x303B)
            {
                if (pid > 0x8210 && pid < 0x8220) { index = pid - 0x8210; return UsbPortRole.Gateway; }
                if (pid > 0x8220 && pid < 0x8230) { index = pid - 0x8220; return UsbPortRole.Axis; }
                // The whole block, not just 0x8230: the PID is part of a controller's
                // config (Plan 30 §5.1) and the firmware only accepts this range.
                if (IsInputControllerPid(pid)) { index = pid - InputControllerPidMin; return UsbPortRole.InputController; }
                return UsbPortRole.Unknown;
            }
            if (vid == 0x303A)
            {
                // 1001 = S3 USB-Serial/JTAG (ROM download mode), 0009 = S3 ROM over USB-OTG.
                // Any other 303A PID is a stock Espressif app, not ours.
                return pid == 0x1001 || pid == 0x0009 ? UsbPortRole.EspRom : UsbPortRole.Unknown;
            }
            // WCH (CH34x), Silicon Labs (CP210x), FTDI. On PCB 13 the CH343 is the
            // UART0 console; on older boards a bridge like this is the protocol port.
            if (vid == 0x1A86 || vid == 0x10C4 || vid == 0x0403)
            {
                return UsbPortRole.UsbUart;
            }
            return UsbPortRole.Unknown;
        }

        private static string BuildLabel(string com, UsbPortRole role, int index, int vid, string productName)
        {
            switch (role)
            {
                case UsbPortRole.Gateway: return $"{com}  Gateway {index}";
                case UsbPortRole.Axis: return $"{com}  Axis {index}";
                case UsbPortRole.InputController:
                    return string.IsNullOrWhiteSpace(productName) ? $"{com}  Input controller" : $"{com}  {productName}";
                case UsbPortRole.EspRom: return $"{com}  ESP bootloader";
                case UsbPortRole.UsbUart:
                    return vid == 0x1A86 ? $"{com}  CH34x" : vid == 0x10C4 ? $"{com}  CP210x" : $"{com}  FTDI";
                default: return com;
            }
        }
    }

    /// <summary>
    /// Enumerates present COM ports via WMI (Win32_PnPEntity). Unlike
    /// SerialPort.GetPortNames(), which reads the registry, this does not
    /// return ghost ports of unplugged devices.
    /// </summary>
    public static class UsbDeviceScanner
    {
        private const int CacheMs = 1000;

        private static readonly Regex ComRegex = new Regex(@"\((COM\d+)\)", RegexOptions.Compiled | RegexOptions.IgnoreCase);
        private static readonly Regex VidRegex = new Regex(@"VID_([0-9A-F]{4})", RegexOptions.Compiled | RegexOptions.IgnoreCase);
        private static readonly Regex PidRegex = new Regex(@"PID_([0-9A-F]{4})", RegexOptions.Compiled | RegexOptions.IgnoreCase);

        private static readonly object CacheLock = new object();
        private static List<UsbPort> cachedPorts = new List<UsbPort>();
        private static DateTime cachedAt = DateTime.MinValue;

        /// <summary>Present ports, gateways first, then by COM number.</summary>
        public static IReadOnlyList<UsbPort> GetPorts(bool forceRefresh = false)
        {
            lock (CacheLock)
            {
                if (!forceRefresh && (DateTime.UtcNow - cachedAt).TotalMilliseconds < CacheMs)
                {
                    return cachedPorts;
                }

                cachedPorts = Scan()
                    .OrderBy(p => p.Role == UsbPortRole.Gateway ? 0 : 1)
                    .ThenBy(p => p.ComNumber)
                    .ToList();
                cachedAt = DateTime.UtcNow;
                return cachedPorts;
            }
        }

        public static bool IsPresent(string com)
        {
            return GetPorts().Any(p => string.Equals(p.Com, com, StringComparison.OrdinalIgnoreCase));
        }

        public static UsbPort FindGateway(int index)
        {
            return GetPorts().FirstOrDefault(p => p.Role == UsbPortRole.Gateway && p.Index == index);
        }

        private static List<UsbPort> Scan()
        {
            try
            {
                var ports = new Dictionary<string, UsbPort>(StringComparer.OrdinalIgnoreCase);
                using (var searcher = new ManagementObjectSearcher(
                    "SELECT Name, DeviceID FROM Win32_PnPEntity WHERE Name LIKE '%(COM%'"))
                using (ManagementObjectCollection results = searcher.Get())
                {
                    foreach (ManagementBaseObject device in results)
                    {
                        using (device)
                        {
                            Match com = ComRegex.Match(device["Name"] as string ?? string.Empty);
                            if (!com.Success)
                            {
                                continue;
                            }

                            string deviceId = device["DeviceID"] as string ?? string.Empty;
                            string name = com.Groups[1].Value.ToUpperInvariant();
                            int vid = ParseHex(VidRegex, deviceId);
                            int pid = ParseHex(PidRegex, deviceId);

                            // Serial + product only for controllers: they're tracked by
                            // serial (their PID and COM change with the identity), and
                            // the extra CfgMgr calls stay off every other port.
                            string serial = null;
                            string product = null;
                            if (vid == 0x303B && UsbPort.IsInputControllerPid(pid))
                            {
                                UsbDeviceNode.Lookup(deviceId, out serial, out product);
                            }
                            ports[name] = new UsbPort(name, vid, pid, serial, product);
                        }
                    }
                }
                return ports.Values.ToList();
            }
            catch (Exception)
            {
                // WMI unavailable (service stopped, broken repository): fall back
                // to the registry list, unclassified and possibly with ghosts.
                return SerialPort.GetPortNames()
                    .Distinct(StringComparer.OrdinalIgnoreCase)
                    .Select(name => new UsbPort(name))
                    .ToList();
            }
        }

        private static int ParseHex(Regex regex, string text)
        {
            Match m = regex.Match(text);
            return m.Success ? Convert.ToInt32(m.Groups[1].Value, 16) : -1;
        }
    }

    /// <summary>
    /// Reads the USB serial number and product string of the USB device a COM port
    /// belongs to, via CfgMgr32 (Plan 29 §2). The COM port of a composite device
    /// (HID + CDC) is the interface child <c>USB\VID_x&amp;PID_y&amp;MI_nn\...</c>, which
    /// carries no serial; its parent <c>USB\VID_x&amp;PID_y\&lt;serial&gt;</c> does, and its
    /// bus-reported description is the iProduct string.
    /// </summary>
    internal static class UsbDeviceNode
    {
        private const int CR_SUCCESS = 0;
        private const uint CM_LOCATE_DEVNODE_NORMAL = 0;
        private const uint DEVPROP_TYPE_STRING = 0x12;

        [StructLayout(LayoutKind.Sequential)]
        private struct DEVPROPKEY
        {
            public Guid fmtid;
            public uint pid;
        }

        // DEVPKEY_Device_BusReportedDeviceDesc (devpkey.h).
        private static readonly DEVPROPKEY BusReportedDeviceDesc = new DEVPROPKEY
        {
            fmtid = new Guid("540b947e-8b40-45bc-a8a2-6a0b894cbda2"),
            pid = 4,
        };

        [DllImport("cfgmgr32.dll", CharSet = CharSet.Unicode)]
        private static extern int CM_Locate_DevNodeW(out uint pdnDevInst, string pDeviceID, uint ulFlags);

        [DllImport("cfgmgr32.dll")]
        private static extern int CM_Get_Parent(out uint pdnDevInst, uint dnDevInst, uint ulFlags);

        [DllImport("cfgmgr32.dll", CharSet = CharSet.Unicode)]
        private static extern int CM_Get_Device_IDW(uint dnDevInst, StringBuilder buffer, int bufferLen, uint ulFlags);

        [DllImport("cfgmgr32.dll", CharSet = CharSet.Unicode)]
        private static extern int CM_Get_DevNode_PropertyW(uint dnDevInst, ref DEVPROPKEY propertyKey, out uint propertyType,
                                                           byte[] propertyBuffer, ref uint propertyBufferSize, uint ulFlags);

        /// <summary>Never throws; leaves what it can't find null.</summary>
        public static void Lookup(string comDeviceId, out string serial, out string product)
        {
            serial = null;
            product = null;
            try
            {
                if (CM_Locate_DevNodeW(out uint node, comDeviceId, CM_LOCATE_DEVNODE_NORMAL) != CR_SUCCESS)
                {
                    return;
                }

                // A non-composite CDC device is itself the USB device node.
                uint usbNode = node;
                string usbId = comDeviceId;
                if (comDeviceId.IndexOf("&MI_", StringComparison.OrdinalIgnoreCase) >= 0)
                {
                    if (CM_Get_Parent(out usbNode, node, 0) != CR_SUCCESS)
                    {
                        return;
                    }
                    var sb = new StringBuilder(512);
                    if (CM_Get_Device_IDW(usbNode, sb, sb.Capacity, 0) != CR_SUCCESS)
                    {
                        return;
                    }
                    usbId = sb.ToString();
                }

                serial = SerialFromInstanceId(usbId);
                product = ReadString(usbNode, BusReportedDeviceDesc);
            }
            catch (Exception)
            {
                // cfgmgr32 missing or the node vanished mid-lookup: no serial this scan.
            }
        }

        /// <summary>
        /// The last segment of <c>USB\VID_x&amp;PID_y\&lt;serial&gt;</c>. Windows uses the
        /// device's serial there only if it has one it accepts; otherwise it makes
        /// up a location-based id containing '&amp;' (e.g. <c>5&amp;1a2b3c&amp;0&amp;2</c>),
        /// which identifies the USB socket, not the board.
        /// </summary>
        private static string SerialFromInstanceId(string instanceId)
        {
            if (instanceId == null || !instanceId.StartsWith(@"USB\", StringComparison.OrdinalIgnoreCase))
            {
                return null;
            }
            int slash = instanceId.LastIndexOf('\\');
            if (slash < 0 || slash == instanceId.Length - 1)
            {
                return null;
            }
            string last = instanceId.Substring(slash + 1);
            return last.IndexOf('&') >= 0 ? null : last.ToLowerInvariant();
        }

        private static string ReadString(uint node, DEVPROPKEY key)
        {
            uint size = 0;
            CM_Get_DevNode_PropertyW(node, ref key, out uint type, null, ref size, 0);
            if (size == 0 || size > 4096)
            {
                return null;
            }
            var buffer = new byte[size];
            if (CM_Get_DevNode_PropertyW(node, ref key, out type, buffer, ref size, 0) != CR_SUCCESS
                || type != DEVPROP_TYPE_STRING)
            {
                return null;
            }
            string text = Encoding.Unicode.GetString(buffer, 0, (int)size).TrimEnd('\0');
            return string.IsNullOrWhiteSpace(text) ? null : text;
        }
    }
}
