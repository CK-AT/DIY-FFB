using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Linq;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using DiyFfb.Flasher;

namespace DiyFfb
{
    /// <summary>
    /// Flashes one board over USB with the pure-C# ROM flasher (Plan 29 phase 5).
    /// Firmware is a board's published .ffbota or a local one; the plugin
    /// releases the gateway port for the duration.
    /// </summary>
    public partial class UsbFlashDialog : Window
    {
        private readonly DiyFfbPlugin plugin;
        private readonly string infoUrl;
        private readonly string reportedBoard;
        private bool busy;
        private FirmwarePackage localPackage;
        private int lastProgress = -1;
        private string recoveryHintShownFor;
        // Plan 31 §2.1: (flashed version, flash start time, log) -> wait for the
        // gateway, confirm, update the axes from it. Null hides the option.
        private readonly Func<string, DateTime, Action<string>, Task> updateAxesFromGateway;

        /// <param name="reportedBoard">Board name the connected devices report, to preselect; may be null.</param>
        /// <param name="updateAxesFromGateway">Runs after a successful gateway flash when
        /// "Then update the axes from the gateway" is ticked; may be null.</param>
        public UsbFlashDialog(DiyFfbPlugin plugin, string infoUrl, string reportedBoard, string localPath,
                              Func<string, DateTime, Action<string>, Task> updateAxesFromGateway = null)
        {
            this.plugin = plugin;
            this.infoUrl = infoUrl;
            this.reportedBoard = reportedBoard;
            this.updateAxesFromGateway = updateAxesFromGateway;
            InitializeComponent();

            RefreshDevices();
            if (!string.IsNullOrWhiteSpace(localPath) && System.IO.File.Exists(localPath))
            {
                LoadLocal(localPath, select: false);
            }
            LoadPublished();
        }

        // ------------------------------------------------------------ devices

        private void RefreshDevices()
        {
            string selected = (ComboBox_Device.SelectedItem as UsbPort)?.Com;
            List<UsbPort> ports = UsbDeviceScanner.GetPorts(forceRefresh: true).ToList();
            ComboBox_Device.ItemsSource = ports;

            // After a flash attempt the board may have re-enumerated (new COM, or in
            // the ROM). Stay with THAT board -- never fall back to another device:
            // a failed controller flash used to jump to "Gateway 1" with "then update
            // the axes" ticked, one click away from flashing the wrong board.
            if (lastTarget != null && !ports.Any(p => p.Com == selected))
            {
                UsbPort same =
                    ports.FirstOrDefault(p => lastTarget.UsbSerial != null && p.UsbSerial == lastTarget.UsbSerial)
                    ?? ports.FirstOrDefault(p => p.Role == UsbPortRole.EspRom);
                ComboBox_Device.SelectedItem = same;
                if (same == null)
                {
                    Log($"{lastTarget.Label} isn't connected now. Unplug and replug its USB, then pick it again.");
                }
                return;
            }

            // Keep the user's pick; otherwise prefer the gateway, then any DIY-FFB
            // device, then a board already sitting in the bootloader.
            UsbPort pick =
                ports.FirstOrDefault(p => p.Com == selected)
                ?? ports.FirstOrDefault(p => p.Role == UsbPortRole.Gateway)
                ?? ports.FirstOrDefault(p => p.Role == UsbPortRole.Axis)
                ?? ports.FirstOrDefault(p => p.Role == UsbPortRole.EspRom);

            // Nothing on native USB: a board whose image dies before USB.begin()
            // only shows its CH343. Offer that for recovery (Plan 29 §4.4).
            if (pick == null)
            {
                pick = FindRecoveryPort(ports);
                if (pick != null && pick.Com != recoveryHintShownFor)
                {
                    recoveryHintShownFor = pick.Com;
                    Log($"No DIY-FFB device on USB. Selected {pick.Label} to recover the board through its UART.");
                }
            }
            ComboBox_Device.SelectedItem = pick;
        }

        /// <summary>
        /// The CH343 (WCH, VID 1A86) to fall back to, if there is exactly one.
        /// Nothing on the bus ties a CH343 to a particular board, so with several
        /// the user picks.
        /// </summary>
        private static UsbPort FindRecoveryPort(IEnumerable<UsbPort> ports)
        {
            List<UsbPort> wch = ports.Where(p => p.Role == UsbPortRole.UsbUart && p.Vid == 0x1A86).ToList();
            return wch.Count == 1 ? wch[0] : null;
        }

        private static bool IsAppPort(UsbPort port)
        {
            return port.Role == UsbPortRole.Gateway || port.Role == UsbPortRole.Axis || port.Role == UsbPortRole.InputController;
        }

        private void ComboBox_Device_DropDownOpened(object sender, EventArgs e)
        {
            if (!busy)
            {
                RefreshDevices();
            }
        }

        // Only a gateway serves the axes; for any other target the option is hidden.
        private void ComboBox_Device_SelectionChanged(object sender, SelectionChangedEventArgs e)
        {
            if (CheckBox_ThenAxes == null)
            {
                return;  // during InitializeComponent
            }
            bool gateway = (ComboBox_Device.SelectedItem as UsbPort)?.Role == UsbPortRole.Gateway;
            CheckBox_ThenAxes.Visibility = gateway && updateAxesFromGateway != null ? Visibility.Visible : Visibility.Collapsed;
            PreselectPublished();
        }

        /// <summary>
        /// Board whose published package fits the selected device: for an input
        /// controller the board it reports itself (S3-Zero, DevKitC, ...), else the
        /// board the FFB devices report. Null when unknown.
        /// </summary>
        private string PreferredBoard(UsbPort port)
        {
            if (port?.Role == UsbPortRole.InputController)
            {
                string running = RunningControllerBoard(port);
                // The legacy grip name is published under the InputController name.
                return running != null && string.Equals(running, LegacyGripBoard, StringComparison.OrdinalIgnoreCase)
                    ? ControllerBoardPrefix + "S3-Zero" : running;
            }
            return reportedBoard;
        }

        /// <summary>Selects the published package matching the selected device's board, if listed.</summary>
        private void PreselectPublished()
        {
            if (publishedBoards == null || ComboBox_Published == null) return;
            string board = PreferredBoard(ComboBox_Device.SelectedItem as UsbPort);
            PublishedFirmware match = board == null ? null
                : publishedBoards.FirstOrDefault(b => SameControllerBoard(b.Board, board));
            if (match != null)
            {
                ComboBox_Published.SelectedItem = match;
            }
            else if (ComboBox_Published.SelectedItem == null && publishedBoards.Count == 1)
            {
                ComboBox_Published.SelectedItem = publishedBoards[0];
            }
            UpdatePackageText();
        }

        // ----------------------------------------------------------- firmware

        private async void LoadPublished()
        {
            ComboBox_Published.IsEnabled = false;
            TextBlock_Package.Text = $"Loading published firmware from {infoUrl} ...";
            try
            {
                IReadOnlyList<PublishedFirmware> boards = await Task.Run(() => PublishedFirmware.List(infoUrl));
                // Say where the list came from: the OTA panel's custom URL also applies
                // here, and an unexpected list was otherwise hard to explain (2026-12-19).
                Log($"Published firmware list: {infoUrl} ({boards.Count} image(s)).");
                publishedBoards = boards;
                ComboBox_Published.ItemsSource = boards;
                ComboBox_Published.IsEnabled = boards.Count > 0;
                // update_info.json now lists FFB and input controller images: pick the
                // one for the selected device (again on every device change).
                PreselectPublished();
            }
            catch (Exception ex)
            {
                TextBlock_Package.Text = $"Couldn't load the published list: {ex.Message}";
                if (localPackage != null)
                {
                    Radio_Local.IsChecked = true;
                }
            }
        }

        private void LoadLocal(string path, bool select)
        {
            try
            {
                localPackage = FirmwarePackage.Load(path);
                TextBox_LocalPath.Text = path;
                if (select)
                {
                    Radio_Local.IsChecked = true;
                }
            }
            catch (Exception ex) when (ex is System.IO.IOException || ex is System.IO.InvalidDataException
                                       || ex is UnauthorizedAccessException || ex is System.Runtime.Serialization.SerializationException)
            {
                localPackage = null;
                TextBox_LocalPath.Text = path;
                Log($"Can't use {System.IO.Path.GetFileName(path)}: {ex.Message}");
            }
            UpdatePackageText();
        }

        private void btn_browse_Click(object sender, RoutedEventArgs e)
        {
            var dialog = new Microsoft.Win32.OpenFileDialog
            {
                Filter = "FFB firmware package (*.ffbota)|*.ffbota",
                DefaultExt = "ffbota",
            };
            if (dialog.ShowDialog(this) == true)
            {
                LoadLocal(dialog.FileName, select: true);
            }
        }

        private void Radio_Source_Checked(object sender, RoutedEventArgs e) => UpdatePackageText();

        private void ComboBox_Published_SelectionChanged(object sender, SelectionChangedEventArgs e) => UpdatePackageText();

        private void UpdatePackageText()
        {
            if (TextBlock_Package == null)
            {
                return;  // during InitializeComponent
            }

            if (Radio_Local.IsChecked == true)
            {
                TextBlock_Package.Text = localPackage != null
                    ? $"{localPackage.Board} v{localPackage.Version} ({localPackage.BuildEnv})"
                    : "Pick a .ffbota built by pio run.";
            }
            else
            {
                var fw = ComboBox_Published.SelectedItem as PublishedFirmware;
                TextBlock_Package.Text = fw != null
                    ? $"{fw} — downloaded when you flash"
                    : ComboBox_Published.Items.Count > 0 ? "Pick the board to flash." : TextBlock_Package.Text;
            }
        }

        // -------------------------------------------------------------- flash

        private async void btn_flash_Click(object sender, RoutedEventArgs e)
        {
            var port = ComboBox_Device.SelectedItem as UsbPort;
            if (port == null || port.Com == "NA")
            {
                Log("Pick the device to flash.");
                return;
            }

            bool useLocal = Radio_Local.IsChecked == true;
            var published = ComboBox_Published.SelectedItem as PublishedFirmware;
            if (useLocal ? localPackage == null : published == null)
            {
                Log(useLocal ? "Pick a valid local .ffbota." : "Pick the published board to flash.");
                return;
            }

            string board = useLocal ? localPackage.Board : published.Board;
            boardCheckNote = null;  // a previous, cancelled attempt's note
            lastTarget = port;
            string mismatch = BoardMismatch(port, board);
            if (mismatch != null && !Confirm(mismatch + "\n\nFlash it anyway?"))
            {
                return;
            }

            bool eraseNvs = Radio_FactoryReset.IsChecked == true;
            if (eraseNvs && !Confirm($"Factory reset erases the stored configuration on {port.Label}.\n\nContinue?"))
            {
                return;
            }

            // Decided before flashing: the port's role is gone once it re-enumerates.
            // Never after controller firmware: a gateway port being converted into
            // an input controller has no axes to update afterwards.
            bool thenAxes = port.Role == UsbPortRole.Gateway && updateAxesFromGateway != null
                            && CheckBox_ThenAxes.IsChecked == true && !IsControllerFirmware(board);
            bool flashed = false;
            // Any gateway DeviceInfo after this instant comes from the new image:
            // the plugin's port is released for the whole flash.
            DateTime flashStartUtc = DateTime.UtcNow;

            SetBusy(true);
            TextBox_Log.Clear();
            if (boardCheckNote != null)
            {
                Log(boardCheckNote);
                boardCheckNote = null;
            }
            FirmwarePackage package = null;
            UsbPort recovery = null;
            try
            {
                package = useLocal ? localPackage : await Task.Run(() => DownloadPublished(published));
                await Task.Run(() => Flash(port, package, eraseNvs));
                Log("Done.");
                flashed = true;
            }
            catch (EspRomConnectionException ex) when (package != null && IsAppPort(port)
                && (recovery = FindRecoveryPort(UsbDeviceScanner.GetPorts(forceRefresh: true))) != null)
            {
                // Native USB gave up (e.g. the new image crashes before USB comes
                // up). The CH343's auto-program wiring doesn't depend on the app.
                Log($"FAILED: {ex.Message}");
                if (Confirm($"Flashing over the board's USB failed.\n\nTry again through {recovery.Label}? " +
                            "That uses the board's UART and works even if its firmware doesn't start."))
                {
                    try
                    {
                        await Task.Run(() => Flash(recovery, package, eraseNvs));
                        Log("Done.");
                        flashed = true;
                    }
                    catch (Exception ex2)
                    {
                        Log($"FAILED: {ex2.Message}");
                    }
                }
            }
            catch (Exception ex)
            {
                Log($"FAILED: {ex.Message}");
            }
            finally
            {
                SetBusy(false);
                RefreshDevices();
            }

            if (flashed && thenAxes)
            {
                try
                {
                    await updateAxesFromGateway(package.Version, flashStartUtc, Log);
                }
                catch (Exception ex)
                {
                    Log($"Updating the axes failed: {ex.Message}");
                }
            }
        }

        /// <summary>
        /// .ffbota board names of input-controller firmware (Plan 30 §8): every
        /// InputController build is "DIY-FFB-InputController-&lt;board&gt;" (S3-Zero,
        /// S3-DevKitC, ...), so a new board needs no change here; plus the old
        /// GripController build, which may still go onto a controller port during
        /// the transition.
        /// </summary>
        private const string ControllerBoardPrefix = "DIY-FFB-InputController-";
        private const string LegacyGripBoard = "DIY-FFB-Grip-S3-Zero";
        private string boardCheckNote;
        // The device the last Flash() targeted, to stay with it across re-enumeration.
        private UsbPort lastTarget;
        private IReadOnlyList<PublishedFirmware> publishedBoards;

        /// <summary>
        /// Board name the running input controller on <paramref name="port"/> reported
        /// (InputControllerInfo.board), matched by USB serial or COM name; null when the
        /// plugin has no info from it.
        /// </summary>
        private string RunningControllerBoard(UsbPort port)
        {
            var manager = plugin?.InputControllers;
            if (manager == null) return null;
            foreach (var c in manager.Connections)
            {
                bool same = (port.UsbSerial != null && c.Serial != null && string.Equals(port.UsbSerial, c.Serial, StringComparison.OrdinalIgnoreCase))
                            || string.Equals(port.Com, c.Com, StringComparison.OrdinalIgnoreCase);
                if (same && !string.IsNullOrWhiteSpace(c.Info?.Board)) return c.Info.Board;
            }
            return null;
        }

        /// <summary>The legacy grip package name is the S3-Zero InputController board.</summary>
        private static bool SameControllerBoard(string a, string b)
        {
            string Norm(string x) => string.Equals(x, LegacyGripBoard, StringComparison.OrdinalIgnoreCase)
                ? ControllerBoardPrefix + "S3-Zero" : x;
            return string.Equals(Norm(a), Norm(b), StringComparison.OrdinalIgnoreCase);
        }

        private static bool IsControllerFirmware(string board)
        {
            return board != null
                && (board.StartsWith(ControllerBoardPrefix, StringComparison.OrdinalIgnoreCase)
                    || string.Equals(board, LegacyGripBoard, StringComparison.OrdinalIgnoreCase));
        }

        /// <summary>
        /// Why <paramref name="board"/> looks wrong for <paramref name="port"/>, or
        /// null. Controller firmware (GripController / InputController, see
        /// <see cref="IsControllerFirmware"/>) is its own image; FFB boards are
        /// checked against what the connected devices report.
        /// </summary>
        private string BoardMismatch(UsbPort port, string board)
        {
            bool controllerFirmware = IsControllerFirmware(board);
            if (port.Role == UsbPortRole.InputController)
            {
                if (!controllerFirmware)
                {
                    return $"{port.Label} is an input controller, but this firmware is for {board}.";
                }
                // Controller firmware is per board (S3-Zero, DevKitC, ...): pin rules,
                // built-in default config and flash layout differ. Compare with the
                // board the running controller reports in its Info.
                string running = RunningControllerBoard(port);
                if (running == null)
                {
                    // Logged after the dialog clears its log for the flash run.
                    boardCheckNote = $"Note: can't check the board, {port.Label} hasn't reported its info " +
                                     $"(not connected in the Input Controllers tab?). Make sure this firmware ({board}) is for it.";
                    return null;
                }
                if (!SameControllerBoard(running, board))
                {
                    return $"{port.Label} reports board {running}, but this firmware is for {board}.\n\n" +
                           "Controller firmware is board specific (allowed pins, built-in default config, flash size). " +
                           "Only continue if you know this board really is a " + board.Substring(Math.Min(board.Length, ControllerBoardPrefix.Length)) + ".";
                }
                return null;
            }
            if (controllerFirmware)
            {
                // Deliberate on a board that is being repurposed (e.g. the HOTAS
                // gateway's DevKitC becoming an InputController), so a confirm,
                // not a block: say what the board turns into.
                return port.Role == UsbPortRole.Gateway || port.Role == UsbPortRole.Axis
                    ? $"{port.Label} is running FFB firmware, but this is input controller firmware ({board}).\n\n" +
                      "Only continue if you are converting this board into an input controller: it then stops " +
                      "being an FFB device and comes back as a new USB joystick (new COM port, game bindings for it must be redone)."
                    : $"This is input controller firmware ({board}); make sure {port.Label} is the controller.";
            }
            if (!string.IsNullOrWhiteSpace(reportedBoard)
                && !string.Equals(board, reportedBoard, StringComparison.OrdinalIgnoreCase))
            {
                return $"This firmware is for {board}, but the connected devices report {reportedBoard}.";
            }
            return null;
        }

        private FirmwarePackage DownloadPublished(PublishedFirmware published)
        {
            Log($"Downloading {published} ...");
            return published.Download();
        }

        private void Flash(UsbPort port, FirmwarePackage package, bool eraseNvs)
        {
            Log($"Flashing {package.Board} v{package.Version} to {port.Label}.");
            // Release the gateway and the input controller links for the whole
            // flash, including re-enumeration; disposing lets the plugin reconnect.
            using (plugin?.SuspendGateway())
            using (plugin?.SuspendInputControllers())
            {
                var flasher = new Esp32S3Flasher(Log) { Progress = OnProgress };
                flasher.Flash(port.Com, package.Image, new FlashOptions { EraseNvs = eraseNvs });
            }
        }

        // ------------------------------------------------------------ helpers

        private void SetBusy(bool value)
        {
            busy = value;
            ComboBox_Device.IsEnabled = !value;
            ComboBox_Published.IsEnabled = !value && ComboBox_Published.Items.Count > 0;
            Radio_Published.IsEnabled = !value;
            Radio_Local.IsEnabled = !value;
            btn_browse.IsEnabled = !value;
            Radio_Update.IsEnabled = !value;
            Radio_FactoryReset.IsEnabled = !value;
            CheckBox_ThenAxes.IsEnabled = !value;
            btn_flash.IsEnabled = !value;
            btn_close.IsEnabled = !value;
            if (value)
            {
                lastProgress = -1;
                ProgressBar_Flash.Value = 0;
            }
        }

        private bool Confirm(string message)
        {
            return MessageBox.Show(this, message, "USB Flash", MessageBoxButton.YesNo, MessageBoxImage.Warning) == MessageBoxResult.Yes;
        }

        private void OnProgress(long done, long total)
        {
            int permille = (int)(1000 * done / Math.Max(1, total));
            if (permille == lastProgress)
            {
                return;
            }
            lastProgress = permille;
            Dispatcher.BeginInvoke(new Action(() => ProgressBar_Flash.Value = permille));
        }

        private void Log(string line)
        {
            if (!Dispatcher.CheckAccess())
            {
                Dispatcher.BeginInvoke(new Action(() => Log(line)));
                return;
            }
            TextBox_Log.AppendText(line + Environment.NewLine);
            TextBox_Log.ScrollToEnd();
        }

        private void btn_close_Click(object sender, RoutedEventArgs e) => Close();

        private void Window_Closing(object sender, CancelEventArgs e)
        {
            if (busy)
            {
                e.Cancel = true;
                Log("Wait for the flash to finish.");
            }
        }

        private void Window_MouseDown(object sender, MouseButtonEventArgs e)
        {
            if (e.ChangedButton == MouseButton.Left)
            {
                DragMove();
            }
        }
    }
}
