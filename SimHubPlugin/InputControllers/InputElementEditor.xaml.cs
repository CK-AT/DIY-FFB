using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Threading;
using DiyFfb.InputControllerProtocol;
using Google.Protobuf;

namespace DiyFfb.InputControllers
{
    /// <summary>
    /// Element editor of the Input Controllers tab (Plan 30 §8, phase 4).
    ///
    /// Works on a <b>working copy</b> of the selected controller's config: every
    /// edit goes straight into that protobuf object and is re-validated with
    /// <see cref="InputControllerConfigValidator"/> (the firmware's rules), so
    /// conflicts show inline before anything is sent. "Apply" hands the copy to the
    /// tab, which sends it through its confirmation flow; the device's
    /// ApplyResult stays the final say.
    ///
    /// Dirty = the working copy differs from the config the device reported
    /// (protobuf value equality). That one rule also covers "Apply succeeded": the
    /// connection re-reads the config, it equals the copy, and the editor is clean.
    ///
    /// UI updates never rebuild controls on a value edit (that would steal focus
    /// mid-typing): only add/remove/template/revert/device switch rebuild the rows;
    /// a value edit runs <see cref="Commit"/>, which re-validates and refreshes
    /// pickers, highlights and texts in place. Everything runs on the UI thread,
    /// driven by the tab's timer (no Dispatcher.Invoke from serial threads).
    /// </summary>
    public partial class InputElementEditor : UserControl
    {
        private static readonly Brush ErrorBrush = Freeze(new SolidColorBrush(Color.FromRgb(0xFF, 0x70, 0x70)));
        private static readonly Brush OkBrush = Freeze(new SolidColorBrush(Color.FromRgb(0x7C, 0xE0, 0x7C)));
        private static readonly Brush WarnBrush = Freeze(new SolidColorBrush(Color.FromRgb(0xFF, 0xB0, 0x40)));
        private static readonly Brush HintBrush = Freeze(new SolidColorBrush(Color.FromRgb(0xAA, 0xAA, 0xAA)));
        private static readonly Brush NormalBrush = Freeze(new SolidColorBrush(Color.FromRgb(0xE0, 0xE0, 0xE0)));
        private static readonly Brush LiveBrush = Freeze(new SolidColorBrush(Color.FromRgb(0x41, 0xE8, 0x13)));
        private static readonly Brush RowBrush = Freeze(new SolidColorBrush(Color.FromArgb(0x40, 0x30, 0x30, 0x30)));

        private InputControllerConnection connection;
        private string serial;
        private InputControllerConfig working;
        /// <summary>The device's config the copy is compared with (null: none read yet).</summary>
        private InputControllerConfig baseline;
        /// <summary>The Config object last taken from the connection, to notice a new one.</summary>
        private InputControllerConfig seenDeviceConfig;
        private InputControllerApplyResult seenResult;
        private InputBoardRules rules = new InputBoardRules();
        private string rulesKey;
        private List<InputConfigIssue> issues = new List<InputConfigIssue>();
        private bool online;

        private bool building;
        private bool syncing;

        private TabControl hostTabs;
        private TabItem hostTab;

        public InputElementEditor()
        {
            InitializeComponent();
            InitOptionLists();
            Rebuild();
        }

        /// <summary>Raised by Apply with a clone of the working copy; the tab confirms and sends it.</summary>
        public event Action<InputControllerConfig> ApplyRequested;

        public bool IsDirty => working != null && (baseline == null || !working.Equals(baseline));

        /// <summary>What Export saves: the edits if there are any, else the device's config.</summary>
        public InputControllerConfig WorkingCopy => working;

        private static Brush Freeze(SolidColorBrush b)
        {
            b.Freeze();
            return b;
        }

        // ----------------------------------------------------------- host API

        /// <summary>
        /// Called by the tab on selection and whenever the connection's version
        /// changes. Loads a new device config into the editor unless there are
        /// edits; with edits it keeps them and says the device changed underneath.
        /// </summary>
        public void ShowDevice(InputControllerConnection c)
        {
            bool sameBoard = c != null && (ReferenceEquals(c, connection) || (c.Serial != null && c.Serial == serial));
            connection = c;
            online = c != null && c.LinkState == InputControllerLinkState.Online;

            if (!sameBoard)
            {
                serial = c?.Serial;
                working = null;
                baseline = null;
                seenDeviceConfig = null;
                seenResult = c?.LastResult;
                HideNotice();
                rulesKey = null;
            }
            else if (serial == null)
            {
                serial = c?.Serial;
            }

            bool rebuild = !sameBoard;

            // Board rules come with the info; a new set changes the pickers.
            InputBoardRules next = InputBoardRules.FromLimits(c?.Info?.Limits);
            string key = c?.Info?.Limits?.ToString() ?? "";
            if (key != rulesKey)
            {
                rulesKey = key;
                rules = next;
                rebuild = true;
            }

            InputControllerConfig deviceConfig = c?.Config;
            if (deviceConfig != null && !ReferenceEquals(deviceConfig, seenDeviceConfig))
            {
                seenDeviceConfig = deviceConfig;
                if (working == null || !IsDirty)
                {
                    LoadWorking(deviceConfig.Clone());
                    rebuild = true;
                    HideNotice();
                }
                else if (working.Equals(deviceConfig))
                {
                    // Our own Apply came back as the device's config.
                    HideNotice();
                }
                else
                {
                    ShowNotice("The controller's config changed while you were editing (calibration saved, applied elsewhere or reloaded). " +
                               "Your edits are kept; Revert loads the controller's config.");
                }
                baseline = deviceConfig;
            }

            if (c != null && !ReferenceEquals(c.LastResult, seenResult))
            {
                seenResult = c.LastResult;
                if (c.LastResult != null && !c.LastResult.Ok && IsDirty)
                {
                    ShowNotice($"The controller rejected the config: {InputControllerConnection.DescribeError(c.LastResult)}. " +
                               "Your edits are still here.");
                }
            }

            if (rebuild)
            {
                Rebuild();
            }
            else
            {
                UpdateStatus();
            }
        }

        /// <summary>
        /// Puts a config (JSON import, template) into the working copy. The caller
        /// has already asked about discarding edits.
        /// </summary>
        public void LoadIntoEditor(InputControllerConfig config)
        {
            LoadWorking(config.Clone());
            HideNotice();
            Rebuild();
        }

        /// <summary>Asks before edits are thrown away. True = go ahead.</summary>
        public bool ConfirmDiscard(string action)
        {
            if (!IsDirty)
            {
                return true;
            }
            return MessageBox.Show(Window.GetWindow(this),
                       $"The element editor has changes that are not applied to the controller.\n\n{action} discards them. Continue?",
                       "Input controller", MessageBoxButton.YesNo, MessageBoxImage.Warning) == MessageBoxResult.Yes;
        }

        private void LoadWorking(InputControllerConfig config)
        {
            working = config;
            foreach (Control box in parseErrors.ToList())
            {
                box.ClearValue(ForegroundProperty);
            }
            parseErrors.Clear();
        }

        private void ShowNotice(string text)
        {
            Text_EditorNotice.Text = text;
            Text_EditorNotice.Visibility = Visibility.Visible;
        }

        private void HideNotice()
        {
            Text_EditorNotice.Visibility = Visibility.Collapsed;
        }

        // ------------------------------------------------- tab-leave warning

        private void OnLoaded(object sender, RoutedEventArgs e)
        {
            // Find the plugin's main TabControl and our TabItem, to warn when the
            // user leaves the Input tab with unapplied edits. The edits survive
            // (they live in this control), so this is a reminder, not a gate.
            // Logical parents first: a TabItem's content is displayed by the
            // TabControl's content presenter, so the TabItem is only a logical
            // ancestor, never a visual one.
            DependencyObject node = this;
            while (node != null && hostTab == null)
            {
                node = LogicalTreeHelper.GetParent(node) ?? VisualTreeHelper.GetParent(node);
                hostTab = node as TabItem;
            }
            hostTabs = hostTab == null ? null : ItemsControl.ItemsControlFromItemContainer(hostTab) as TabControl;
            if (hostTabs != null)
            {
                hostTabs.SelectionChanged -= HostTabs_SelectionChanged;
                hostTabs.SelectionChanged += HostTabs_SelectionChanged;
            }
        }

        private void OnUnloaded(object sender, RoutedEventArgs e)
        {
            if (hostTabs != null)
            {
                hostTabs.SelectionChanged -= HostTabs_SelectionChanged;
            }
            hostTabs = null;
            hostTab = null;
        }

        private void HostTabs_SelectionChanged(object sender, SelectionChangedEventArgs e)
        {
            // SelectionChanged bubbles from every ComboBox/ListBox/TabControl inside;
            // only the host TabControl losing our tab counts.
            if (!ReferenceEquals(e.OriginalSource, hostTabs) || !e.RemovedItems.Contains(hostTab) || !IsDirty)
            {
                return;
            }
            string name = connection?.DisplayName ?? "the controller";
            // Captured: leaving the tab unloads this control, which drops hostTab.
            TabItem tab = hostTab;
            // After the selection change has finished: a modal box inside the
            // TabControl's own event would re-enter its selection logic.
            Dispatcher.BeginInvoke(DispatcherPriority.Background, new Action(() =>
            {
                MessageBoxResult r = MessageBox.Show(Window.GetWindow(this),
                    $"The element editor has changes for {name} that are not applied yet.\n\n" +
                    "They stay in the editor until you Apply or Revert them (closing SimHub discards them).\n\n" +
                    "Go back to the Input Controllers tab?",
                    "Input controller", MessageBoxButton.YesNo, MessageBoxImage.Warning);
                if (r == MessageBoxResult.Yes)
                {
                    tab.IsSelected = true;
                }
            }));
        }

        // ------------------------------------------------------------ toolbar

        private void btn_apply_Click(object sender, RoutedEventArgs e)
        {
            Commit();
            if (working == null || !CanApply())
            {
                return;
            }
            ApplyRequested?.Invoke(working.Clone());
        }

        private void btn_revert_Click(object sender, RoutedEventArgs e)
        {
            if (!ConfirmDiscard("Revert"))
            {
                return;
            }
            InputControllerConfig device = connection?.Config;
            seenDeviceConfig = device;
            baseline = device;
            working = null;
            if (device != null)
            {
                LoadWorking(device.Clone());
            }
            HideNotice();
            Rebuild();
        }

        private void btn_template_md500_Click(object sender, RoutedEventArgs e)
        {
            LoadTemplate(InputControllerTemplates.Md500Collective(), "the MD500 example");
        }

        private void btn_template_warthog_Click(object sender, RoutedEventArgs e)
        {
            LoadTemplate(InputControllerTemplates.WarthogGrip(), "the Warthog example");
        }

        private void btn_template_warthog_devkitc_Click(object sender, RoutedEventArgs e)
        {
            LoadTemplate(InputControllerTemplates.WarthogDevkitc(), "the Warthog (DevKitC) example");
        }

        private void btn_template_empty_Click(object sender, RoutedEventArgs e)
        {
            if (!ConfirmDiscard("Starting empty"))
            {
                return;
            }
            var empty = new InputControllerConfig { Identity = working?.Identity?.Clone() ?? connection?.Info?.ActiveIdentity?.Clone() };
            LoadIntoEditor(empty);
        }

        private void LoadTemplate(InputControllerConfig template, string name)
        {
            if (!ConfirmDiscard($"Loading {name}"))
            {
                return;
            }
            // The examples carry their own USB identity. Taking it means the board
            // re-enumerates on Apply, which isn't always wanted (e.g. trying a
            // layout on an already-bound board), so ask.
            InputControllerIdentity current = working?.Identity ?? connection?.Info?.ActiveIdentity;
            if (current != null && template.Identity != null && !current.Equals(template.Identity))
            {
                MessageBoxResult r = MessageBox.Show(Window.GetWindow(this),
                    $"Also use the example's USB identity \"{template.Identity.ProductName}\", PID 0x{template.Identity.Pid:X4}?\n\n" +
                    $"Yes: take it (the controller restarts as a new USB device on Apply).\n" +
                    $"No: keep \"{current.ProductName}\", PID 0x{current.Pid:X4}.",
                    "Input controller", MessageBoxButton.YesNoCancel, MessageBoxImage.Question);
                if (r == MessageBoxResult.Cancel)
                {
                    return;
                }
                if (r == MessageBoxResult.No)
                {
                    template.Identity = current.Clone();
                }
            }
            LoadIntoEditor(template);
        }

        // ------------------------------------------------------------ identity

        private void Identity_TextChanged(object sender, TextChangedEventArgs e)
        {
            if (building || working == null)
            {
                return;
            }
            if (working.Identity == null)
            {
                working.Identity = new InputControllerIdentity();
            }
            if (ReferenceEquals(sender, TextBox_ProductName))
            {
                working.Identity.ProductName = TextBox_ProductName.Text ?? "";
            }
            else
            {
                bool ok = TryParseHex(TextBox_Pid.Text, out uint pid);
                MarkParse(TextBox_Pid, ok, "A hex value, e.g. 0x8230");
                if (ok)
                {
                    working.Identity.Pid = pid;
                }
            }
            Commit();
        }

        private void ShowIdentity()
        {
            InputControllerIdentity id = working?.Identity;
            TextBox_ProductName.Text = id?.ProductName ?? "";
            TextBox_Pid.Text = id == null ? "" : $"0x{id.Pid:X4}";
            TextBox_ProductName.MaxLength = (int)rules.ProductNameMaxLen;
            TextBox_ProductName.IsEnabled = working != null;
            TextBox_Pid.IsEnabled = working != null;
        }

        internal static bool TryParseHex(string text, out uint value)
        {
            text = (text ?? "").Trim();
            if (text.StartsWith("0x", StringComparison.OrdinalIgnoreCase))
            {
                text = text.Substring(2);
            }
            return uint.TryParse(text, NumberStyles.HexNumber, CultureInfo.InvariantCulture, out value);
        }

        // -------------------------------------------------------------- commit

        /// <summary>
        /// After any value edit: re-validate, refresh pickers/highlights/status in
        /// place. Never rebuilds controls.
        /// </summary>
        private void Commit()
        {
            if (building)
            {
                return;
            }
            issues = working == null
                ? new List<InputConfigIssue>()
                : InputControllerConfigValidator.Validate(working, rules);
            syncing = true;
            try
            {
                RefreshOptions();
                foreach (Action refresh in refreshers)
                {
                    refresh();
                }
            }
            finally
            {
                syncing = false;
            }
            ShowIssues();
            UpdateStatus();
        }

        private bool CanApply() =>
            working != null && online && connection?.Info != null && IsDirty && issues.Count == 0 && parseErrors.Count == 0;

        private void UpdateStatus()
        {
            bool dirty = IsDirty;
            btn_apply.IsEnabled = CanApply();
            btn_revert.IsEnabled = dirty;
            bool editable = connection != null;
            btn_template_md500.IsEnabled = editable;
            btn_template_warthog.IsEnabled = editable;
            btn_template_warthog_devkitc.IsEnabled = editable;
            btn_template_empty.IsEnabled = editable;

            if (connection == null)
            {
                SetStatus("No controller selected.", HintBrush);
                return;
            }
            if (working == null)
            {
                SetStatus(online
                    ? "Waiting for the controller's config ... (or load an example to start)"
                    : "No config read from this controller yet.", HintBrush);
                return;
            }

            var parts = new List<string>();
            parts.Add(dirty ? (baseline == null ? "New config, not applied" : "Unapplied changes") : "Same as on the controller");
            int problems = issues.Count + parseErrors.Count;
            if (problems > 0)
            {
                parts.Add($"{problems} problem{(problems == 1 ? "" : "s")} to fix before Apply" +
                          (issues.Count > 0 ? $" (first: {issues[0].Field}: {issues[0].Reason})" : " (a value that isn't a number)"));
            }
            else if (dirty && !online)
            {
                parts.Add("controller not connected");
            }
            else if (dirty && connection.Info == null)
            {
                parts.Add("waiting for the controller's info");
            }
            if (!rules.PinsKnown)
            {
                parts.Add("pin rules unknown until the controller reports its info");
            }
            SetStatus(string.Join("  ·  ", parts), problems > 0 ? ErrorBrush : dirty ? WarnBrush : OkBrush);
        }

        private void SetStatus(string text, Brush brush)
        {
            Text_EditorStatus.Text = text;
            Text_EditorStatus.Foreground = brush;
        }

        // -------------------------------------------------------- issue display

        private readonly Dictionary<string, List<Border>> fieldBorders = new Dictionary<string, List<Border>>();
        private readonly HashSet<Border> highlighted = new HashSet<Border>();
        private readonly Dictionary<string, TextBlock> rowErrors = new Dictionary<string, TextBlock>();
        private readonly Dictionary<string, TextBlock> sectionErrors = new Dictionary<string, TextBlock>();
        private readonly HashSet<Control> parseErrors = new HashSet<Control>();

        private void RegisterField(string field, Border border)
        {
            if (!fieldBorders.TryGetValue(field, out List<Border> list))
            {
                fieldBorders[field] = list = new List<Border>();
            }
            list.Add(border);
        }

        private void ShowIssues()
        {
            var want = new HashSet<Border>();
            var rowText = new Dictionary<string, List<string>>();
            var sectionText = new Dictionary<string, List<string>>();
            var identityText = new List<string>();

            foreach (InputConfigIssue issue in issues)
            {
                if (fieldBorders.TryGetValue(issue.Field, out List<Border> borders))
                {
                    foreach (Border b in borders) want.Add(b);
                }
                if (issue.List == "identity")
                {
                    identityText.Add(issue.Reason);
                }
                else if (issue.Index < 0)
                {
                    Add(sectionText, issue.List, issue.Reason);
                }
                else
                {
                    Add(rowText, $"{issue.List}[{issue.Index}]", (issue.Member == null ? "" : issue.Member + ": ") + issue.Reason);
                }
            }

            foreach (Border b in highlighted.Where(b => !want.Contains(b)).ToList())
            {
                b.BorderBrush = Brushes.Transparent;
                highlighted.Remove(b);
            }
            foreach (Border b in want)
            {
                if (highlighted.Add(b)) b.BorderBrush = ErrorBrush;
            }

            SetErrorText(Text_IdentityError, identityText);
            foreach (KeyValuePair<string, TextBlock> kv in rowErrors)
            {
                SetErrorText(kv.Value, rowText.TryGetValue(kv.Key, out List<string> l) ? l : null);
            }
            foreach (KeyValuePair<string, TextBlock> kv in sectionErrors)
            {
                SetErrorText(kv.Value, sectionText.TryGetValue(kv.Key, out List<string> l) ? l : null);
            }
            UpdateSectionHeaders();
        }

        private static void Add(Dictionary<string, List<string>> map, string key, string text)
        {
            if (!map.TryGetValue(key, out List<string> list))
            {
                map[key] = list = new List<string>();
            }
            list.Add(text);
        }

        private static void SetErrorText(TextBlock block, List<string> lines)
        {
            string text = lines == null || lines.Count == 0 ? "" : string.Join("\n", lines.Distinct());
            if (block.Text != text)
            {
                block.Text = text;
            }
            Visibility v = text.Length == 0 ? Visibility.Collapsed : Visibility.Visible;
            if (block.Visibility != v)
            {
                block.Visibility = v;
            }
        }

        private void MarkParse(Control box, bool ok, string hint)
        {
            if (ok)
            {
                if (parseErrors.Remove(box))
                {
                    box.ClearValue(ForegroundProperty);
                    box.ToolTip = null;
                }
            }
            else if (parseErrors.Add(box))
            {
                box.Foreground = ErrorBrush;
                box.ToolTip = hint;
            }
        }

        // ------------------------------------------------------------ live view

        private readonly List<LiveRow> liveRows = new List<LiveRow>();

        private sealed class LiveRow
        {
            public string List;
            public int Index;
            public TextBlock Text;
        }

        /// <summary>
        /// Live values next to the rows, from the tab's latest state sample. The
        /// state is indexed by the controller's running config, so a row only
        /// shows a value while it is unchanged from the controller's element at the
        /// same index (cheap protobuf equality); edited rows show nothing.
        /// </summary>
        public void ShowState(InputControllerState st, InputControllerConfig device)
        {
            foreach (LiveRow row in liveRows)
            {
                string text = st == null || device == null || working == null ? "" : LiveText(row.List, row.Index, st, device);
                if (row.Text.Text != text)
                {
                    row.Text.Text = text;
                }
            }
        }

        public void ClearLive() => ShowState(null, null);

        private string LiveText(string list, int i, InputControllerState st, InputControllerConfig device)
        {
            switch (list)
            {
                case "digital_pins":
                    if (!Same(working.DigitalPins, device.DigitalPins, i) || i >= 32) return "";
                    bool stable = ((st.DigitalStable >> i) & 1) != 0;
                    bool raw = ((st.DigitalRaw >> i) & 1) != 0;
                    return stable ? "● pressed" : raw ? "◐ bouncing" : "○ released";
                case "as5600":
                    if (!Same(working.As5600, device.As5600, i) || i >= st.As5600.Count) return "";
                    InputControllerAs5600State a = st.As5600[i];
                    return a.ReadOk ? $"angle {a.RawAngle} · {MagnetText(a.Status)}" : "read failed";
                case "shift_chains":
                    if (!Same(working.ShiftChains, device.ShiftChains, i) || i >= st.ShiftChainBits.Count) return "";
                    uint bits = st.ShiftChainBits[i];
                    uint wire = i < st.ShiftChainRaw.Count ? st.ShiftChainRaw[i] : 0;
                    var pressed = Enumerable.Range(0, 32).Where(b => ((bits >> b) & 1) != 0).ToList();
                    return $"wire 0x{wire:X} · pressed " + (pressed.Count == 0 ? "none" : string.Join(",", pressed.Take(8)) + (pressed.Count > 8 ? "…" : ""));
                case "axis_procs":
                    if (!Same(working.AxisProcs, device.AxisProcs, i) || i >= st.AxisProcs.Count) return "";
                    InputControllerAxisProcState s = st.AxisProcs[i];
                    return $"travel {s.Travel:0.000} · range {s.RangeMin}..{s.RangeMax}" + (s.Calibrated ? "" : " (not calibrated)");
                case "threshold_buttons":
                    if (!Same(working.ThresholdButtons, device.ThresholdButtons, i) || i >= 32) return "";
                    return ((st.ThresholdButtons >> i) & 1) != 0 ? "● ON" : "○ off";
                case "button_maps":
                    if (!Same(working.ButtonMaps, device.ButtonMaps, i)) return "";
                    uint n = working.ButtonMaps[i].OutputButton;
                    byte[] buttons = st.Buttons.ToByteArray();
                    bool on = n / 8 < buttons.Length && ((buttons[n / 8] >> (int)(n % 8)) & 1) != 0;
                    return on ? "●" : "○";  // short: 128 rows, one line each
                case "hat_maps":
                    if (!Same(working.HatMaps, device.HatMaps, i)) return "";
                    uint h = working.HatMaps[i].OutputHat;
                    if (h >= st.Hats.Count) return "";
                    return st.Hats[(int)h] < 0 ? "centred" : $"{st.Hats[(int)h]}°";
                default:
                    return "";
            }
        }

        private static bool Same<T>(IList<T> a, IList<T> b, int i) where T : class, IMessage<T>
            => i < a.Count && i < b.Count && a[i].Equals(b[i]);

        internal static string MagnetText(uint status)
        {
            // AS5600 STATUS: MD 0x20 magnet detected, ML 0x10 too weak, MH 0x08 too strong.
            if ((status & 0x20) == 0) return "no magnet";
            if ((status & 0x10) != 0) return "magnet too weak";
            if ((status & 0x08) != 0) return "magnet too strong";
            return "magnet ok";
        }
    }
}
