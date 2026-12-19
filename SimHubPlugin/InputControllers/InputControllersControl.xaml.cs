using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.ComponentModel;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;
using System.Windows.Media;
using System.Windows.Threading;
using DiyFfb.InputControllerProtocol;
using Google.Protobuf;

namespace DiyFfb.InputControllers
{
    /// <summary>
    /// "Input Controllers" tab (Plan 30 §8, phases 3-4): device list, info,
    /// JSON import/export, backup restore, calibration commands, a live view and
    /// the element editor (<see cref="InputElementEditor"/>, which also holds the
    /// USB identity: it is part of the config).
    ///
    /// Threading: nothing here is called from serial threads. One DispatcherTimer
    /// (Input priority) runs only while the tab is visible; it polls the
    /// connections' version counters, drains their log and takes the latest state
    /// sample. The stream is requested by renewing a lease from that same tick, so
    /// it stops by itself when the tab is hidden or SimHub goes away.
    /// </summary>
    public partial class InputControllersControl : UserControl
    {
        private const int RefreshMs = 50;
        // Diagnostics for "the live view froze": a tick gap above this is a UI-thread
        // stall (logged to the controller's log); no state frame for longer than the
        // stale limit while streaming is shown in the live status line.
        private const int UiStallLogMs = 500;
        private const int LiveStaleMs = 400;
        private DateTime lastTickUtc = DateTime.MinValue;
        private DateTime lastStateUtc = DateTime.MinValue;
        // Link counters when the current gap started; logged with the counters at its
        // end so the log shows whether frames arrived damaged or not at all.
        private string gapStartStats;
        private const int MaxLogItems = 300;
        private static readonly string[] AxisNames = { "X", "Y", "Z", "Rx", "Ry", "Rz", "Rudder", "Throttle" };

        private static readonly Brush OnBrush = Freeze(new SolidColorBrush(Color.FromRgb(0x41, 0xE8, 0x13)));
        private static readonly Brush WireBrush = Freeze(new SolidColorBrush(Color.FromRgb(0x3A, 0x9A, 0xF0)));
        private static readonly Brush OffBrush = Freeze(new SolidColorBrush(Color.FromArgb(0x60, 0x80, 0x80, 0x80)));
        private static readonly Brush OkBrush = Freeze(new SolidColorBrush(Color.FromRgb(0x7C, 0xE0, 0x7C)));
        private static readonly Brush ErrorBrush = Freeze(new SolidColorBrush(Color.FromRgb(0xFF, 0x70, 0x70)));
        private static readonly Brush NeutralBrush = Freeze(new SolidColorBrush(Color.FromRgb(0xE0, 0xE0, 0xE0)));
        private static readonly Brush OnlineBrush = Freeze(new SolidColorBrush(Color.FromRgb(0x41, 0xE8, 0x13)));
        private static readonly Brush BusyBrush = Freeze(new SolidColorBrush(Color.FromRgb(0xFF, 0xB0, 0x40)));
        private static readonly Brush OfflineBrush = Freeze(new SolidColorBrush(Color.FromRgb(0x80, 0x80, 0x80)));

        // Exported JSON lists every field, zeros included, so a file is a complete,
        // editable template; the parser accepts both forms.
        private static readonly JsonFormatter Formatter =
            new JsonFormatter(JsonFormatter.Settings.Default.WithFormatDefaultValues(true).WithIndentation());

        private DiyFfbPlugin plugin;
        private readonly DispatcherTimer timer;
        private readonly ObservableCollection<DeviceItem> devices = new ObservableCollection<DeviceItem>();
        private readonly ObservableCollection<string> logItems = new ObservableCollection<string>();

        private InputControllerConnection selected;
        private int seenVersion = -1;
        private long logSeq;
        private string liveLayoutKey;
        private InputControllerConfig comboConfig;

        private readonly Border[] buttonCells = new Border[128];
        private readonly bool[] buttonOn = new bool[128];
        private readonly List<Border[]> chainWireCells = new List<Border[]>();
        private readonly List<Border[]> chainBitCells = new List<Border[]>();
        private readonly ProgressBar[] axisBars = new ProgressBar[8];
        private readonly TextBlock[] axisTexts = new TextBlock[8];

        public InputControllersControl()
        {
            InitializeComponent();
            List_Devices.ItemsSource = devices;
            List_Log.ItemsSource = logItems;
            BuildButtonGrid();
            BuildAxes();
            Editor.ApplyRequested += config => SendConfig(config, "Apply edited config");

            timer = new DispatcherTimer(DispatcherPriority.Input) { Interval = TimeSpan.FromMilliseconds(RefreshMs) };
            timer.Tick += (s, e) => OnTick();
            UpdateDetail();
        }

        public void Attach(DiyFfbPlugin plugin)
        {
            this.plugin = plugin;
        }

        private InputControllerManager Manager => plugin?.InputControllers;

        private static Brush Freeze(SolidColorBrush b)
        {
            b.Freeze();
            return b;
        }

        // ---------------------------------------------------------- refresh loop

        private void OnIsVisibleChanged(object sender, DependencyPropertyChangedEventArgs e)
        {
            if (IsVisible)
            {
                // Time spent hidden is not a UI stall, and old frames aren't "stale".
                lastTickUtc = DateTime.MinValue;
                lastStateUtc = DateTime.MinValue;
                seenVersion = -1;
                timer.Start();
                OnTick();
            }
            else
            {
                timer.Stop();
                // Don't wait for the lease to run out: nobody is looking.
                selected?.StopStream();
            }
        }

        private void Btn_copy_log_Click(object sender, RoutedEventArgs e)
        {
            if (logItems.Count == 0) return;
            try
            {
                Clipboard.SetText(string.Join(Environment.NewLine, logItems));
            }
            catch (Exception)
            {
                // Clipboard busy (another app holds it): nothing to do, the user retries.
            }
        }

        private void OnTick()
        {
            DateTime nowUtc = DateTime.UtcNow;
            if (lastTickUtc != DateTime.MinValue)
            {
                double gapMs = (nowUtc - lastTickUtc).TotalMilliseconds;
                if (gapMs > UiStallLogMs)
                {
                    selected?.Note($"UI stalled {gapMs:0} ms (live view not refreshed meanwhile)");
                }
            }
            lastTickUtc = nowUtc;

            InputControllerManager m = Manager;
            if (m == null)
            {
                Text_Status.Text = "Input controller support isn't running (plugin not initialised).";
                return;
            }

            RefreshDeviceList(m);

            if (selected == null)
            {
                return;
            }

            if (selected.Version != seenVersion)
            {
                seenVersion = selected.Version;
                UpdateDetail();
            }

            DrainLog();

            if (Check_Live.IsChecked == true && selected.LinkState == InputControllerLinkState.Online)
            {
                selected.RenewStreamLease();
                InputControllerState state = selected.TakeState();
                if (state != null)
                {
                    if (gapStartStats != null)
                    {
                        selected.Note($"live stream gap of {(nowUtc - lastStateUtc).TotalSeconds:0.0} s ended. " +
                                      $"At start: {gapStartStats}. Now: {selected.LinkStats()}");
                        gapStartStats = null;
                    }
                    lastStateUtc = nowUtc;
                    ApplyState(state);
                }
                else if (lastStateUtc != DateTime.MinValue && (nowUtc - lastStateUtc).TotalMilliseconds > LiveStaleMs)
                {
                    // Make a frozen view visible instead of showing stale "pressed" buttons
                    // as if they were current.
                    if (gapStartStats == null) gapStartStats = selected.LinkStats() ?? "(no port)";
                    Text_LiveStatus.Text = $"no data for {(nowUtc - lastStateUtc).TotalSeconds:0.0} s (values shown are stale)";
                }
            }
            else if (selected.IsStreaming)
            {
                selected.StopStream();
            }
        }

        private void RefreshDeviceList(InputControllerManager m)
        {
            IReadOnlyList<InputControllerConnection> conns = m.Connections;

            for (int i = devices.Count - 1; i >= 0; i--)
            {
                if (!conns.Contains(devices[i].Connection))
                {
                    devices.RemoveAt(i);
                }
            }
            foreach (InputControllerConnection c in conns)
            {
                DeviceItem item = devices.FirstOrDefault(d => ReferenceEquals(d.Connection, c));
                if (item == null)
                {
                    item = new DeviceItem(c);
                    devices.Add(item);
                }
                item.Refresh();
            }

            if (List_Devices.SelectedItem == null && devices.Count > 0)
            {
                List_Devices.SelectedItem = devices.FirstOrDefault(d => d.Connection.LinkState == InputControllerLinkState.Online) ?? devices[0];
            }
            else if (selected != null && !conns.Contains(selected))
            {
                // Removed as a stale twin of a board found again: follow it by serial.
                InputControllerConnection same = m.Find(selected.Serial);
                List_Devices.SelectedItem = devices.FirstOrDefault(d => ReferenceEquals(d.Connection, same));
            }
        }

        private bool revertingSelection;

        private void List_Devices_SelectionChanged(object sender, SelectionChangedEventArgs e)
        {
            var next = (List_Devices.SelectedItem as DeviceItem)?.Connection;
            if (ReferenceEquals(next, selected) || revertingSelection)
            {
                return;
            }
            // Another board (not the same board found again under a new
            // connection): its config would replace the editor's working copy.
            bool otherBoard = selected != null && next != null && (selected.Serial == null || selected.Serial != next.Serial);
            if (otherBoard && !Editor.ConfirmDiscard($"Switching to {next.DisplayName}"))
            {
                revertingSelection = true;
                try
                {
                    List_Devices.SelectedItem = devices.FirstOrDefault(d => ReferenceEquals(d.Connection, selected));
                }
                finally
                {
                    revertingSelection = false;
                }
                return;
            }
            selected?.StopStream();
            selected = next;
            lastStateUtc = DateTime.MinValue;  // no frame from the new device yet
            seenVersion = -1;
            logSeq = 0;
            logItems.Clear();
            liveLayoutKey = null;
            comboConfig = null;
            ClearLive();
            UpdateDetail();
            if (selected != null)
            {
                seenVersion = selected.Version;
            }
        }

        private void DrainLog()
        {
            List<string> lines = selected.GetLogSince(ref logSeq);
            if (lines.Count == 0)
            {
                return;
            }
            // Batched: one pass per tick, capped, then one scroll.
            foreach (string line in lines)
            {
                logItems.Add(line);
            }
            while (logItems.Count > MaxLogItems)
            {
                logItems.RemoveAt(0);
            }
            List_Log.ScrollIntoView(logItems[logItems.Count - 1]);
        }

        // ------------------------------------------------------------- details

        private void UpdateDetail()
        {
            InputControllerConnection c = selected;
            bool online = c != null && c.LinkState == InputControllerLinkState.Online;

            Editor.ShowDevice(c);
            btn_export_json.IsEnabled = Editor.WorkingCopy != null || c?.Config != null;
            btn_import_json.IsEnabled = c != null;
            btn_restore_backup.IsEnabled = online && Manager?.Backups?.Get(c.Serial) != null;
            btn_reload.IsEnabled = online;
            btn_clear_config.IsEnabled = online;
            btn_reboot.IsEnabled = online;
            btn_reset_calibration.IsEnabled = online && Combo_AxisProc.Items.Count > 0;
            btn_save_calibration.IsEnabled = online;

            if (c == null)
            {
                Text_Status.Text = "No input controller found yet. Plug one in; it shows up here within a few seconds.";
                Text_Info.Text = "";
                Border_SafeMode.Visibility = Visibility.Collapsed;
                Text_Backup.Text = "";
                Text_Result.Text = "";
                Combo_AxisProc.ItemsSource = null;
                return;
            }

            Text_Status.Text = $"{c.DisplayName}  —  {c.StatusText}";

            InputControllerInfo info = c.Info;
            InputControllerConfig config = c.Config;

            if (info != null && info.SafeMode)
            {
                Border_SafeMode.Visibility = Visibility.Visible;
                Text_SafeMode.Text =
                    $"SAFE MODE: {SafeModeText(info.SafeModeReason)}" +
                    (string.IsNullOrEmpty(info.SafeModeDetail) ? "" : $" ({info.SafeModeDetail})") +
                    ". No configured inputs are running and the controller uses its default identity. " +
                    "Fix the config in the editor below (or Import JSON / Restore backup) and Apply, or Clear config to leave safe mode.";
            }
            else
            {
                Border_SafeMode.Visibility = Visibility.Collapsed;
            }

            Text_Info.Text = BuildInfoText(c, info);
            UpdateAxisProcCombo(config);
            btn_reset_calibration.IsEnabled = online && Combo_AxisProc.Items.Count > 0;

            InputControllerBackup backup = Manager?.Backups?.Get(c.Serial);
            Text_Backup.Text = backup == null
                ? "No backup of this board's config yet (one is kept automatically once it runs a stored config)."
                : $"Backup: \"{backup.ProductName}\" PID 0x{backup.Pid:X4}, read {backup.SavedUtc.ToLocalTime():yyyy-MM-dd HH:mm}" +
                  (string.IsNullOrEmpty(backup.FirmwareVersion) ? "" : $" from firmware {backup.FirmwareVersion}") + ".";

            InputControllerApplyResult r = c.LastResult;
            if (r != null)
            {
                Text_Result.Foreground = r.Ok ? OkBrush : ErrorBrush;
                Text_Result.Text = r.Ok
                    ? $"{c.LastResultOperation}: OK" + (string.IsNullOrEmpty(r.Reason) ? "" : $" — {r.Reason}")
                    : $"{c.LastResultOperation} rejected by the device: {InputControllerConnection.DescribeError(r)}. The previous config is still active.";
            }
        }

        private static string BuildInfoText(InputControllerConnection c, InputControllerInfo info)
        {
            var sb = new StringBuilder();
            sb.AppendLine($"Serial      {c.Serial ?? "(unknown until connected)"}");
            sb.AppendLine($"USB         {c.Com}, PID 0x{c.Pid:X4}" + (string.IsNullOrEmpty(c.UsbProductName) ? "" : $", \"{c.UsbProductName}\""));
            if (info == null)
            {
                sb.Append("Info        (not received yet)");
                return sb.ToString();
            }
            sb.AppendLine($"Firmware    {info.FirmwareVersion}  ({info.Board})");
            if (info.ActiveIdentity != null)
            {
                sb.AppendLine($"Running as  \"{info.ActiveIdentity.ProductName}\", PID 0x{info.ActiveIdentity.Pid:X4}");
            }
            sb.AppendLine($"Config      {ConfigSourceText(info.ConfigSource)}");
            string schema = info.SchemaVersion == (uint)InputControllerSchema.Current
                ? $"{info.SchemaVersion}"
                : $"{info.SchemaVersion} (the plugin knows {(uint)InputControllerSchema.Current}: update the plugin or firmware)";
            sb.AppendLine($"Schema      {schema}");
            if (info.BootCount > 0)
            {
                sb.AppendLine($"Crashed boots in a row: {info.BootCount}");
            }
            InputControllerLimits l = info.Limits;
            if (l != null)
            {
                sb.AppendLine($"Limits      {l.MaxDigitalPins} pins, {l.MaxAs5600} AS5600, {l.MaxShiftChains} shift chains, " +
                              $"{l.MaxAxisProcs} axis procs, {l.MaxThresholdButtons} thresholds, {l.MaxButtonMaps} button maps, {l.MaxHatMaps} hat maps");
                sb.AppendLine($"HID         {l.ButtonCount} buttons, {l.AxisCount} axes, {l.HatCount} hats");
                sb.Append($"GPIOs       {string.Join(" ", l.AllowedPins)}");
            }
            return sb.ToString().TrimEnd();
        }

        private void UpdateAxisProcCombo(InputControllerConfig config)
        {
            // Only on a new config: re-setting ItemsSource on every info refresh
            // would close an open dropdown under the user's mouse.
            if (ReferenceEquals(config, comboConfig) && Combo_AxisProc.ItemsSource != null)
            {
                return;
            }
            comboConfig = config;
            uint? keep = (Combo_AxisProc.SelectedItem as AxisProcItem)?.Id;
            var items = new List<AxisProcItem>();
            if (config != null)
            {
                foreach (InputControllerAxisProc a in config.AxisProcs)
                {
                    items.Add(new AxisProcItem(a));
                }
            }
            Combo_AxisProc.ItemsSource = items;
            Combo_AxisProc.SelectedItem = items.FirstOrDefault(i => i.Id == keep) ?? items.FirstOrDefault();
        }

        private sealed class AxisProcItem
        {
            public AxisProcItem(InputControllerAxisProc a)
            {
                Id = a.Id;
                Text = $"AxisProc #{a.Id} → {AxisName(a.OutputAxis)} " +
                       (a.Calibration == InputControllerCalibrationMode.InputControllerCalibrationStored ? "(stored)" : "(auto)");
            }

            public uint Id { get; }
            public string Text { get; }
            public override string ToString() => Text;
        }

        // ------------------------------------------------------------ actions

        private Window OwnerWindow => Window.GetWindow(this);

        private bool Confirm(string message, string title = "Input controller")
        {
            return MessageBox.Show(OwnerWindow, message, title, MessageBoxButton.YesNo, MessageBoxImage.Warning) == MessageBoxResult.Yes;
        }

        private void Notice(string message, bool error = false)
        {
            Text_Result.Foreground = error ? ErrorBrush : NeutralBrush;
            Text_Result.Text = message;
        }

        private const string ReenumerationWarning =
            "The controller saves it and restarts as a new USB device: new COM port, new joystick instance, " +
            "and games lose their bindings for it. The plugin finds it again by its serial number.";

        /// <summary>Sends a whole config after a confirmation that names an identity change.</summary>
        private void SendConfig(InputControllerConfig config, string operation)
        {
            InputControllerConnection c = selected;
            if (c == null)
            {
                return;
            }
            InputControllerIdentity running = c.Info?.ActiveIdentity;
            InputControllerIdentity next = config.Identity;
            bool identityChanges = running != null && next != null
                && (running.ProductName != next.ProductName || running.Pid != next.Pid);

            string message = $"{operation} on {c.DisplayName} ({c.Com})?";
            if (identityChanges)
            {
                message += $"\n\nThis changes the USB identity from \"{running.ProductName}\" PID 0x{running.Pid:X4} " +
                           $"to \"{next.ProductName}\" PID 0x{next.Pid:X4}.\n{ReenumerationWarning}";
            }
            if (!Confirm(message))
            {
                return;
            }
            if (c.ApplyConfig(config, operation))
            {
                Notice($"{operation}: sent, waiting for the device ...");
            }
            else
            {
                Notice($"{operation}: not sent, the controller isn't connected.", error: true);
            }
        }

        private void btn_export_json_Click(object sender, RoutedEventArgs e)
        {
            InputControllerConnection c = selected;
            // The editor's copy: equal to the device's config unless there are
            // edits, which can then be saved as a draft.
            InputControllerConfig config = Editor.WorkingCopy ?? c?.Config;
            if (config == null)
            {
                return;
            }
            var dialog = new Microsoft.Win32.SaveFileDialog
            {
                Filter = "Input controller config (*.json)|*.json",
                DefaultExt = "json",
                FileName = SafeFileName($"{c.DisplayName}_{c.Serial}") + ".json",
            };
            if (dialog.ShowDialog(OwnerWindow) != true)
            {
                return;
            }
            try
            {
                File.WriteAllText(dialog.FileName, Formatter.Format(config));
                Notice($"Exported to {dialog.FileName}.");
            }
            catch (Exception ex) when (ex is IOException || ex is UnauthorizedAccessException)
            {
                Notice($"Export failed: {ex.Message}", error: true);
            }
        }

        private void btn_import_json_Click(object sender, RoutedEventArgs e)
        {
            if (!Editor.ConfirmDiscard("Importing a file"))
            {
                return;
            }
            var dialog = new Microsoft.Win32.OpenFileDialog
            {
                Filter = "Input controller config (*.json)|*.json|All files (*.*)|*.*",
                DefaultExt = "json",
            };
            if (dialog.ShowDialog(OwnerWindow) != true)
            {
                return;
            }
            InputControllerConfig config;
            try
            {
                config = JsonParser.Default.Parse<InputControllerConfig>(File.ReadAllText(dialog.FileName));
            }
            catch (Exception ex)
            {
                // JSON syntax, unknown field names and wrong types all land here;
                // nothing has been sent.
                Notice($"Can't read {Path.GetFileName(dialog.FileName)}: {ex.Message}", error: true);
                return;
            }
            // Into the editor, not straight to the device: the file is checked
            // against the board's rules there and sent with Apply.
            Editor.LoadIntoEditor(config);
            Notice($"{Path.GetFileName(dialog.FileName)} loaded into the element editor: check it there, then Apply.");
        }

        private void btn_restore_backup_Click(object sender, RoutedEventArgs e)
        {
            InputControllerBackup backup = Manager?.Backups?.Get(selected?.Serial);
            if (backup == null)
            {
                return;
            }
            InputControllerConfig config;
            try
            {
                config = backup.DecodeConfig();
            }
            catch (Exception ex)
            {
                Notice($"The backup can't be decoded: {ex.Message}", error: true);
                return;
            }
            SendConfig(config, $"Restore backup from {backup.SavedUtc.ToLocalTime():yyyy-MM-dd HH:mm}");
        }

        private void btn_reload_Click(object sender, RoutedEventArgs e)
        {
            selected?.RequestInfo();
            selected?.RequestConfig();
        }

        private void btn_clear_config_Click(object sender, RoutedEventArgs e)
        {
            InputControllerConnection c = selected;
            if (c == null)
            {
                return;
            }
            string message =
                $"Clear the stored config on {c.DisplayName}?\n\n" +
                "The controller then runs its built-in default with the default USB identity and leaves safe mode. " +
                "The old grip calibration is erased too. If the identity changes, " + ReenumerationWarning +
                "\n\nThe plugin's backup is kept: Restore backup brings the config back.";
            if (Confirm(message) && !c.ClearConfig())
            {
                Notice("Not sent, the controller isn't connected.", error: true);
            }
        }

        private void btn_reboot_Click(object sender, RoutedEventArgs e)
        {
            if (selected != null && !selected.Reboot())
            {
                Notice("Not sent, the controller isn't connected.", error: true);
            }
        }

        private void btn_reset_calibration_Click(object sender, RoutedEventArgs e)
        {
            if (Combo_AxisProc.SelectedItem is AxisProcItem item && selected != null)
            {
                selected.ResetCalibration(item.Id);
                Notice($"Auto-calibration of AxisProc #{item.Id} restarted (not saved). Sweep the axis end to end.");
            }
        }

        private void btn_save_calibration_Click(object sender, RoutedEventArgs e)
        {
            selected?.SaveCalibration();
        }

        private static string SafeFileName(string name)
        {
            foreach (char ch in Path.GetInvalidFileNameChars())
            {
                name = name.Replace(ch, '_');
            }
            return name.Replace(' ', '_');
        }

        // ----------------------------------------------------------- live view

        private void BuildButtonGrid()
        {
            for (int i = 0; i < buttonCells.Length; i++)
            {
                var cell = new Border
                {
                    Width = 26,
                    Height = 16,
                    Margin = new Thickness(1),
                    CornerRadius = new CornerRadius(2),
                    Background = OffBrush,
                    ToolTip = $"Button {i + 1} (output_button {i})",
                    Child = new TextBlock
                    {
                        Text = (i + 1).ToString(CultureInfo.InvariantCulture),
                        FontSize = 8,
                        HorizontalAlignment = HorizontalAlignment.Center,
                        VerticalAlignment = VerticalAlignment.Center,
                        Foreground = Brushes.White,
                    },
                };
                buttonCells[i] = cell;
                Grid_Buttons.Children.Add(cell);
            }
        }

        private void BuildAxes()
        {
            for (int i = 0; i < axisBars.Length; i++)
            {
                var row = new StackPanel { Orientation = Orientation.Horizontal, Margin = new Thickness(0, 1, 0, 1) };
                row.Children.Add(new TextBlock { Text = AxisNames[i], Width = 60, VerticalAlignment = VerticalAlignment.Center });
                axisBars[i] = new ProgressBar { Width = 260, Height = 10, Minimum = 0, Maximum = 65535, VerticalAlignment = VerticalAlignment.Center };
                row.Children.Add(axisBars[i]);
                axisTexts[i] = new TextBlock { Width = 60, Margin = new Thickness(8, 0, 0, 0), FontFamily = new FontFamily("Consolas"), VerticalAlignment = VerticalAlignment.Center };
                row.Children.Add(axisTexts[i]);
                Panel_Axes.Children.Add(row);
            }
        }

        private void ClearLive()
        {
            Text_LiveElements.Text = "";
            Text_LiveStatus.Text = "";
            Text_Hats.Text = "";
            Editor.ClearLive();
            for (int i = 0; i < buttonCells.Length; i++)
            {
                buttonOn[i] = false;
                buttonCells[i].Background = OffBrush;
            }
            for (int i = 0; i < axisBars.Length; i++)
            {
                axisBars[i].Value = 0;
                axisTexts[i].Text = "";
            }
            Panel_ShiftChains.Children.Clear();
            chainWireCells.Clear();
            chainBitCells.Clear();
        }

        /// <summary>Rebuilds the shift-chain bit grids when the config's chain layout changes.</summary>
        private void EnsureChainLayout(InputControllerConfig config)
        {
            string key = config == null ? "" : string.Join(",", config.ShiftChains.Select(s => $"{s.Id}:{s.Bytes}"));
            if (key == liveLayoutKey)
            {
                return;
            }
            liveLayoutKey = key;
            Panel_ShiftChains.Children.Clear();
            chainWireCells.Clear();
            chainBitCells.Clear();
            Label_ShiftChains.Visibility = config != null && config.ShiftChains.Count > 0 ? Visibility.Visible : Visibility.Collapsed;
            if (config == null)
            {
                return;
            }
            foreach (InputControllerShiftRegChain chain in config.ShiftChains)
            {
                int bits = (int)Math.Min(32, Math.Max(1, chain.Bytes) * 8);
                var wire = new Border[bits];
                var pressed = new Border[bits];
                var grid = new Grid { Margin = new Thickness(0, 0, 0, 4), HorizontalAlignment = HorizontalAlignment.Left };
                grid.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(90) });
                for (int b = 0; b < bits; b++)
                {
                    grid.ColumnDefinitions.Add(new ColumnDefinition { Width = GridLength.Auto });
                }
                grid.RowDefinitions.Add(new RowDefinition());
                grid.RowDefinitions.Add(new RowDefinition());
                var label = new TextBlock { Text = $"Chain #{chain.Id}", VerticalAlignment = VerticalAlignment.Center };
                Grid.SetRowSpan(label, 2);
                grid.Children.Add(label);
                for (int b = 0; b < bits; b++)
                {
                    wire[b] = BitCell($"Chain #{chain.Id} bit {b}: wire level", null);
                    pressed[b] = BitCell($"Chain #{chain.Id} bit {b}: pressed (debounced)", b.ToString(CultureInfo.InvariantCulture));
                    Grid.SetColumn(wire[b], b + 1);
                    Grid.SetColumn(pressed[b], b + 1);
                    Grid.SetRow(pressed[b], 1);
                    grid.Children.Add(wire[b]);
                    grid.Children.Add(pressed[b]);
                }
                chainWireCells.Add(wire);
                chainBitCells.Add(pressed);
                Panel_ShiftChains.Children.Add(grid);
            }
        }

        private static Border BitCell(string tooltip, string text)
        {
            var cell = new Border
            {
                Width = 15,
                Height = text == null ? 7 : 14,
                Margin = new Thickness(1),
                CornerRadius = new CornerRadius(2),
                Background = OffBrush,
                ToolTip = tooltip,
            };
            if (text != null)
            {
                cell.Child = new TextBlock
                {
                    Text = text,
                    FontSize = 7,
                    HorizontalAlignment = HorizontalAlignment.Center,
                    VerticalAlignment = VerticalAlignment.Center,
                    Foreground = Brushes.White,
                };
            }
            return cell;
        }

        private static void SetCell(Border cell, bool on, Brush onBrush)
        {
            Brush want = on ? onBrush : OffBrush;
            if (!ReferenceEquals(cell.Background, want))
            {
                cell.Background = want;
            }
        }

        private void ApplyState(InputControllerState st)
        {
            InputControllerConfig config = selected?.Config;
            EnsureChainLayout(config);

            Text_LiveStatus.Text = $"uptime {st.UptimeMs / 1000} s" + (st.TickOverruns > 0 ? $", {st.TickOverruns} tick overruns" : "");
            Text_LiveElements.Text = config == null ? "(no config read yet)" : BuildElementsText(config, st);
            Editor.ShowState(st, config);

            for (int i = 0; i < chainBitCells.Count; i++)
            {
                uint bits = i < st.ShiftChainBits.Count ? st.ShiftChainBits[i] : 0;
                uint wire = i < st.ShiftChainRaw.Count ? st.ShiftChainRaw[i] : 0;
                for (int b = 0; b < chainBitCells[i].Length; b++)
                {
                    SetCell(chainBitCells[i][b], ((bits >> b) & 1) != 0, OnBrush);
                    SetCell(chainWireCells[i][b], ((wire >> b) & 1) != 0, WireBrush);
                }
            }

            byte[] buttons = st.Buttons.ToByteArray();
            for (int n = 0; n < buttonCells.Length; n++)
            {
                bool on = n / 8 < buttons.Length && ((buttons[n / 8] >> (n % 8)) & 1) != 0;
                if (on != buttonOn[n])
                {
                    buttonOn[n] = on;
                    buttonCells[n].Background = on ? OnBrush : OffBrush;
                }
            }

            for (int i = 0; i < axisBars.Length; i++)
            {
                uint v = i < st.Axes.Count ? st.Axes[i] : 0;
                axisBars[i].Value = v;
                axisTexts[i].Text = v.ToString(CultureInfo.InvariantCulture);
            }

            var hats = new StringBuilder();
            for (int i = 0; i < st.Hats.Count; i++)
            {
                if (i > 0) hats.Append("    ");
                hats.Append($"Hat {i}: ").Append(st.Hats[i] < 0 ? "centred" : $"{st.Hats[i]}°");
            }
            Text_Hats.Text = hats.ToString();
        }

        private static string BuildElementsText(InputControllerConfig config, InputControllerState st)
        {
            var sb = new StringBuilder();
            for (int i = 0; i < config.DigitalPins.Count; i++)
            {
                InputControllerDigitalPin p = config.DigitalPins[i];
                sb.AppendLine($"Pin    #{p.Id,-3} GPIO {p.Pin,-2}  raw {Bit(st.DigitalRaw, i)}  stable {Bit(st.DigitalStable, i)}");
            }
            for (int i = 0; i < config.As5600.Count; i++)
            {
                InputControllerAs5600 a = config.As5600[i];
                if (i < st.As5600.Count)
                {
                    InputControllerAs5600State s = st.As5600[i];
                    sb.AppendLine($"AS5600 #{a.Id,-3} bus {a.Bus}  angle {s.RawAngle,4}  AGC {s.Agc,3}  " +
                                  $"status 0x{s.Status:X2} {MagnetText(s.Status)}  {(s.ReadOk ? "read ok" : "READ FAILED")}");
                }
                else
                {
                    sb.AppendLine($"AS5600 #{a.Id,-3} bus {a.Bus}  (no state)");
                }
            }
            for (int i = 0; i < config.AxisProcs.Count; i++)
            {
                InputControllerAxisProc a = config.AxisProcs[i];
                if (i < st.AxisProcs.Count)
                {
                    InputControllerAxisProcState s = st.AxisProcs[i];
                    string cal = s.AutoCalibrating ? "auto" : "stored";
                    if (!s.Calibrated) cal += ", not calibrated";
                    sb.AppendLine($"Axis   #{a.Id,-3} #{a.Source} → {AxisName(a.OutputAxis),-8} travel {s.Travel:0.000}  " +
                                  $"pos {s.Position,6}  range {s.RangeMin}..{s.RangeMax} ({cal})");
                }
                else
                {
                    sb.AppendLine($"Axis   #{a.Id,-3} #{a.Source} → {AxisName(a.OutputAxis)}  (no state)");
                }
            }
            for (int i = 0; i < config.ThresholdButtons.Count; i++)
            {
                InputControllerThresholdButton t = config.ThresholdButtons[i];
                sb.AppendLine($"Thresh [{i}] axis #{t.Source} on {t.On:0.00} off {t.Off:0.00} → button {t.OutputButton + 1}  " +
                              (Bit(st.ThresholdButtons, i) == 1 ? "ON" : "off"));
            }
            return sb.ToString().TrimEnd();
        }

        private static int Bit(uint mask, int i) => i < 32 && ((mask >> i) & 1) != 0 ? 1 : 0;

        private static string MagnetText(uint status)
        {
            // AS5600 STATUS: MD 0x20 magnet detected, ML 0x10 too weak, MH 0x08 too strong.
            if ((status & 0x20) == 0) return "no magnet";
            if ((status & 0x10) != 0) return "magnet too weak";
            if ((status & 0x08) != 0) return "magnet too strong";
            return "magnet ok";
        }

        private static string AxisName(uint axis) => axis < AxisNames.Length ? AxisNames[axis] : $"axis {axis}";

        private static string SafeModeText(InputControllerSafeModeReason reason)
        {
            switch (reason)
            {
                case InputControllerSafeModeReason.InputControllerSafeModeBootLoop: return "it crashed on the last boots in a row";
                case InputControllerSafeModeReason.InputControllerSafeModeConfigInvalid: return "the stored config doesn't decode or validate";
                case InputControllerSafeModeReason.InputControllerSafeModeSchemaMismatch: return "the stored config is from another schema version";
                default: return "unknown reason";
            }
        }

        private static string ConfigSourceText(InputControllerConfigSource source)
        {
            switch (source)
            {
                case InputControllerConfigSource.Stored: return "stored";
                case InputControllerConfigSource.Default: return "built-in default (nothing stored)";
                case InputControllerConfigSource.DefaultMigrated: return "built-in default + calibration from the old grip firmware";
                case InputControllerConfigSource.None: return "none (safe mode)";
                default: return source.ToString();
            }
        }

        // ------------------------------------------------------------ list item

        private sealed class DeviceItem : INotifyPropertyChanged
        {
            private int seen = -1;

            public DeviceItem(InputControllerConnection connection)
            {
                Connection = connection;
            }

            public InputControllerConnection Connection { get; }
            public string Name { get; private set; }
            public string Detail { get; private set; }
            public Visibility SafeModeVisibility { get; private set; } = Visibility.Collapsed;
            public Brush StateBrush { get; private set; } = OfflineBrush;

            public event PropertyChangedEventHandler PropertyChanged;

            public void Refresh()
            {
                int v = Connection.Version;
                if (v == seen)
                {
                    return;
                }
                seen = v;
                InputControllerConnection c = Connection;
                InputControllerInfo info = c.Info;
                Name = c.DisplayName;
                string fw = info == null ? "" : $" · fw {info.FirmwareVersion}";
                Detail = $"PID 0x{c.Pid:X4}{fw} · {StateText(c.LinkState)}";
                SafeModeVisibility = info != null && info.SafeMode && c.LinkState == InputControllerLinkState.Online
                    ? Visibility.Visible : Visibility.Collapsed;
                StateBrush = c.LinkState == InputControllerLinkState.Online ? OnlineBrush
                    : c.LinkState == InputControllerLinkState.Offline ? OfflineBrush : BusyBrush;
                PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(string.Empty));
            }

            private static string StateText(InputControllerLinkState s)
            {
                switch (s)
                {
                    case InputControllerLinkState.Online: return "online";
                    case InputControllerLinkState.Connecting: return "connecting";
                    case InputControllerLinkState.Restarting: return "restarting";
                    case InputControllerLinkState.Suspended: return "flashing";
                    default: return "offline";
                }
            }

        }
    }
}
