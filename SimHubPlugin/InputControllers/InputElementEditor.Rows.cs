using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.ComponentModel;
using System.Globalization;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Data;
using System.Windows.Input;
using System.Windows.Media;
using DiyFfb.InputControllerProtocol;
using Google.Protobuf.Collections;

namespace DiyFfb.InputControllers
{
    /// <summary>One entry of a picker. Text/brush change in place so open pickers and selections survive a refresh.</summary>
    internal sealed class PickOption : INotifyPropertyChanged
    {
        private string text;
        private Brush brush;

        public PickOption(long value)
        {
            Value = value;
        }

        public long Value { get; }

        public string Text
        {
            get => text;
            set
            {
                if (text == value) return;
                text = value;
                PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(nameof(Text)));
            }
        }

        /// <summary>Warning/error/hint colour; null = the picker's own foreground (readable in any theme).</summary>
        public Brush Brush
        {
            get => brush;
            set
            {
                if (ReferenceEquals(brush, value)) return;
                brush = value;
                PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(nameof(Brush)));
                PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(nameof(IsColored)));
            }
        }

        public bool IsColored => brush != null;

        public event PropertyChangedEventHandler PropertyChanged;

        public override string ToString() => text;
    }

    internal struct OptionSpec
    {
        public OptionSpec(long value, string text, Brush brush)
        {
            Value = value;
            Text = text;
            Brush = brush;
        }

        public long Value;
        public string Text;
        public Brush Brush;
    }

    public partial class InputElementEditor
    {
        /// <summary>Picker value for "no channel" (an absent ChannelRef).</summary>
        private const long None = -1;

        private static readonly string[] AxisNames = { "X", "Y", "Z", "Rx", "Ry", "Rz", "Rudder", "Throttle" };
        private static readonly DataTemplate OptionTemplate = BuildOptionTemplate();

        // Shared picker lists: one per kind, used by every row's pickers, with the
        // "who uses this" annotation. Synced in place on each Commit.
        private readonly ObservableCollection<PickOption> pinOptions = new ObservableCollection<PickOption>();
        private readonly ObservableCollection<PickOption> buttonOptions = new ObservableCollection<PickOption>();
        private readonly ObservableCollection<PickOption> axisOptions = new ObservableCollection<PickOption>();
        private readonly ObservableCollection<PickOption> hatOptions = new ObservableCollection<PickOption>();
        private readonly ObservableCollection<PickOption> busOptions = new ObservableCollection<PickOption>();
        private readonly ObservableCollection<PickOption> digitalSources = new ObservableCollection<PickOption>();
        private readonly ObservableCollection<PickOption> analogSources = new ObservableCollection<PickOption>();
        private readonly ObservableCollection<PickOption> axisProcSources = new ObservableCollection<PickOption>();
        private readonly ObservableCollection<PickOption> pullOptions = new ObservableCollection<PickOption>();
        private readonly ObservableCollection<PickOption> calibrationOptions = new ObservableCollection<PickOption>();
        private readonly ObservableCollection<PickOption> spiModeOptions = new ObservableCollection<PickOption>();
        private readonly ObservableCollection<PickOption> bytesOptions = new ObservableCollection<PickOption>();

        /// <summary>Per-control refresh actions of the current rows (selection, enabled state, bit lists).</summary>
        private readonly List<Action> refreshers = new List<Action>();
        private readonly Dictionary<string, TextBlock> sectionHeaders = new Dictionary<string, TextBlock>();
        private readonly Dictionary<string, Button> sectionAddButtons = new Dictionary<string, Button>();
        private readonly HashSet<string> collapsedSections = new HashSet<string>();

        private static DataTemplate BuildOptionTemplate()
        {
            // Colour only in the open dropdown (inside a ComboBoxItem): the lists
            // are shared, so a row's own pin/button is "used" too and would always
            // look like a warning in its selection box. Plain entries inherit the
            // ComboBox's foreground, which SimHub's theme picks for its background.
            // A wrong selection is shown by the field's red border instead.
            var style = new Style(typeof(TextBlock));
            var colored = new MultiDataTrigger();
            colored.Conditions.Add(new Condition(new Binding(nameof(PickOption.IsColored)), true));
            colored.Conditions.Add(new Condition(new Binding(nameof(UIElement.IsEnabled))
            {
                RelativeSource = new RelativeSource(RelativeSourceMode.FindAncestor, typeof(ComboBoxItem), 1),
                FallbackValue = false,
            }, true));
            colored.Setters.Add(new Setter(TextBlock.ForegroundProperty, new Binding(nameof(PickOption.Brush))));
            style.Triggers.Add(colored);
            style.Seal();
            var tb = new FrameworkElementFactory(typeof(TextBlock));
            tb.SetBinding(TextBlock.TextProperty, new Binding(nameof(PickOption.Text)));
            tb.SetValue(FrameworkElement.StyleProperty, style);
            var t = new DataTemplate { VisualTree = tb };
            t.Seal();
            return t;
        }

        private void InitOptionLists()
        {
            // Enum pickers: fixed entries, plus any out-of-range value an imported
            // file carries (added by RefreshOptions so it can be seen and fixed).
            RefreshOptions();
        }

        // ------------------------------------------------------------- rebuild

        /// <summary>Recreates every row from the working copy. Only for structural changes.</summary>
        private void Rebuild()
        {
            building = true;
            try
            {
                refreshers.Clear();
                fieldBorders.Clear();
                highlighted.Clear();
                rowErrors.Clear();
                sectionErrors.Clear();
                sectionHeaders.Clear();
                sectionAddButtons.Clear();
                liveRows.Clear();
                foreach (Control box in parseErrors.ToList())
                {
                    box.ClearValue(ForegroundProperty);
                }
                parseErrors.Clear();
                RegisterField("identity.product_name", Border_ProductName);
                RegisterField("identity.pid", Border_Pid);
                RegisterField("identity", Border_ProductName);
                Border_ProductName.BorderBrush = Brushes.Transparent;
                Border_Pid.BorderBrush = Brushes.Transparent;

                ShowIdentity();
                Panel_Sections.Children.Clear();
                if (working != null)
                {
                    BuildSections();
                }
            }
            finally
            {
                building = false;
            }
            Commit();
        }

        private void BuildSections()
        {
            InputControllerConfig c = working;

            Section("i2c_buses", "I2C BUSES", () => c.I2CBuses.Count, () => rules.MaxI2cBuses, AddI2cBus,
                "The S3 has two I2C controllers. AS5600 sensors reference a bus by number. Use 100 kHz without external pull-ups.",
                rows =>
                {
                    for (int i = 0; i < c.I2CBuses.Count; i++)
                    {
                        InputControllerI2cBus b = c.I2CBuses[i];
                        Row r = NewRow(rows, "i2c_buses", i, "I2C bus");
                        r.Add("bus", Combo(busOptions, () => b.Bus, v => b.Bus = (uint)v, 150), r.F("bus"));
                        r.Add("SDA", Combo(pinOptions, () => b.Sda, v => b.Sda = (uint)v, 150), r.F("sda"));
                        r.Add("SCL", Combo(pinOptions, () => b.Scl, v => b.Scl = (uint)v, 150), r.F("scl"));
                        r.Add("Hz", UintBox(b.FreqHz, v => b.FreqHz = v, 64), r.F("freq_hz"), "10000 .. 1000000");
                        r.Add(null, Check("internal pull-ups", b.InternalPullups, v => b.InternalPullups = v), null,
                            "Off when external pull-up resistors are fitted.");
                        Finish(r, () => c.I2CBuses.RemoveAt(IndexOf(c.I2CBuses, b)), false);
                    }
                });

            Section("digital_pins", "DIGITAL PINS", () => c.DigitalPins.Count, () => rules.MaxDigitalPins, AddDigitalPin,
                "One switch per GPIO, one digital channel (bit 0). Active low = pressed reads LOW (switch to GND with pull-up).",
                rows =>
                {
                    for (int i = 0; i < c.DigitalPins.Count; i++)
                    {
                        InputControllerDigitalPin p = c.DigitalPins[i];
                        Row r = NewRow(rows, "digital_pins", i, "Pin");
                        r.Add("id", IdBox(() => p.Id, v => p.Id = v), r.F("id"));
                        r.Add("GPIO", Combo(pinOptions, () => p.Pin, v => p.Pin = (uint)v, 140), r.F("pin"));
                        r.Add("pull", Combo(pullOptions, () => (long)p.Pull, v => p.Pull = (InputControllerPull)(int)v, 56), r.F("pull"));
                        r.Add(null, Check("active low", p.ActiveLow, v => p.ActiveLow = v), r.F("active_low"));
                        r.Add("debounce ms", UintBox(p.DebounceMs, v => p.DebounceMs = v, 40), r.F("debounce_ms"), "0 .. 1000");
                        Finish(r, () => c.DigitalPins.RemoveAt(IndexOf(c.DigitalPins, p)), true);
                    }
                });

            Section("as5600", "AS5600 SENSORS", () => c.As5600.Count, () => rules.MaxAs5600, AddAs5600,
                "Magnetic angle sensor, 12-bit, fixed I2C address: one per bus. Feeds an axis processor.",
                rows =>
                {
                    for (int i = 0; i < c.As5600.Count; i++)
                    {
                        InputControllerAs5600 a = c.As5600[i];
                        Row r = NewRow(rows, "as5600", i, "AS5600");
                        r.Add("id", IdBox(() => a.Id, v => a.Id = v), r.F("id"));
                        r.Add("bus", Combo(busOptions, () => a.Bus, v => a.Bus = (uint)v, 150), r.F("bus"));
                        r.Add(null, Check("invert", a.Invert, v => a.Invert = v), null, "Reverse the counting direction (4095 - raw).");
                        r.Add("max step", UintBox(a.MaxStep, v => a.MaxStep = v, 44), r.F("max_step"),
                            "Largest plausible change per 4 ms tick (1 .. 2047); larger jumps are ignored as glitches. Grip: 512.");
                        Finish(r, () => c.As5600.RemoveAt(IndexOf(c.As5600, a)), true);
                    }
                });

            Section("shift_chains", "SHIFT-REGISTER CHAINS", () => c.ShiftChains.Count, () => rules.MaxShiftChains, AddShiftChain,
                "74HC165 chain over SPI (e.g. the Warthog grip), 8 channels per byte, MSB of the first byte = bit 0. " +
                "The first chain uses SPI controller HSPI, the second FSPI. 0 Hz / 0 polls = the defaults (500 kHz / 3).",
                rows =>
                {
                    for (int i = 0; i < c.ShiftChains.Count; i++)
                    {
                        InputControllerShiftRegChain s = c.ShiftChains[i];
                        Row r = NewRow(rows, "shift_chains", i, i == 0 ? "Chain (HSPI)" : i == 1 ? "Chain (FSPI)" : "Chain");
                        r.Add("id", IdBox(() => s.Id, v => s.Id = v), r.F("id"));
                        r.Add("CS", Combo(pinOptions, () => s.Cs, v => s.Cs = (uint)v, 150), r.F("cs"), "GPIO output, LOW while reading (Warthog: clock enable).");
                        r.Add("SCK", Combo(pinOptions, () => s.Sck, v => s.Sck = (uint)v, 150), r.F("sck"));
                        r.Add("MISO", Combo(pinOptions, () => s.Miso, v => s.Miso = (uint)v, 150), r.F("miso"));
                        r.Add("bytes", Combo(bytesOptions, () => s.Bytes, v => s.Bytes = (uint)v, 90), r.F("bytes"));
                        r.Add("Hz", UintBox(s.FreqHz, v => s.FreqHz = v, 64), r.F("freq_hz"), "0 = 500 kHz, else 100000 .. 4000000");
                        r.Add("SPI mode", Combo(spiModeOptions, () => s.SpiMode, v => s.SpiMode = (uint)v, 44), r.F("spi_mode"));
                        r.Add("debounce polls", UintBox(s.DebouncePolls, v => s.DebouncePolls = v, 36), r.F("debounce_polls"),
                            "Reads in a row (one per 4 ms) before a bit changes. 0 = 3, max 50.");
                        r.Add(null, Check("active low", s.ActiveLow, v => s.ActiveLow = v), null, "Pressed = 0 on the wire (Warthog: on).");
                        r.Add(null, Check("all-zero = unplugged", s.DisconnectOnAllZero, v => s.DisconnectOnAllZero = v), null,
                            "An all-0x00 read releases everything (grip unplugged). Warthog: on.");
                        Finish(r, () => c.ShiftChains.RemoveAt(IndexOf(c.ShiftChains, s)), true);
                    }
                });

            Section("axis_procs", "AXIS PROCESSORS", () => c.AxisProcs.Count, () => rules.MaxAxisProcs, AddAxisProc,
                "AS5600 → HID axis: unwraps the 0/4095 seam, calibrates, inverts, applies deadzones. One writer per axis.",
                rows =>
                {
                    for (int i = 0; i < c.AxisProcs.Count; i++)
                    {
                        InputControllerAxisProc a = c.AxisProcs[i];
                        Row r = NewRow(rows, "axis_procs", i, "Axis");
                        r.Add("id", IdBox(() => a.Id, v => a.Id = v), r.F("id"));
                        r.Add("source", Combo(analogSources, () => a.Source, v => a.Source = (uint)v, 150), r.F("source"));
                        r.Add("→ axis", Combo(axisOptions, () => a.OutputAxis, v => a.OutputAxis = (uint)v, 140), r.F("output_axis"));
                        r.Add("calibration", Combo(calibrationOptions, () => (long)a.Calibration,
                            v => a.Calibration = (InputControllerCalibrationMode)(int)v, 70), r.F("calibration"),
                            "auto: tracks the observed range since boot. stored: fixed range (Save calibration fills it in).");
                        TextBox min = IntBox(a.StoredMin, v => a.StoredMin = v, 44);
                        TextBox span = IntBox(a.StoredSpan, v => a.StoredSpan = v, 44);
                        r.Add("min", min, r.F("stored_min"), "Stored: start of travel, absolute angle 0 .. 4095.");
                        r.Add("span", span, r.F("stored_span"), "Stored: travel length in counts, > 0 (may cross the 0/4095 seam).");
                        refreshers.Add(() =>
                        {
                            bool stored = a.Calibration == InputControllerCalibrationMode.InputControllerCalibrationStored;
                            min.IsEnabled = stored;
                            span.IsEnabled = stored;
                        });
                        r.Add(null, Check("invert", a.Invert, v => a.Invert = v), null, "Reverse the 0..1 travel.");
                        r.Add("deadzone low", FloatBox(a.DeadzoneLow, v => a.DeadzoneLow = v, 40), r.F("deadzone_low"),
                            "Fraction of travel clamped to 0 at the low end. Low + high <= 0.9.");
                        r.Add("high", FloatBox(a.DeadzoneHigh, v => a.DeadzoneHigh = v, 40), r.F("deadzone_low"),
                            "Fraction of travel clamped to 1 at the high end. Low + high <= 0.9.");
                        Finish(r, () => c.AxisProcs.RemoveAt(IndexOf(c.AxisProcs, a)), true);
                    }
                });

            Section("threshold_buttons", "THRESHOLD BUTTONS", () => c.ThresholdButtons.Count, () => rules.MaxThresholdButtons, AddThreshold,
                "A button from an axis' processed 0..1 travel. on ≥ off: on when travel ≥ on, off below off (rising). on < off: the falling mirror.",
                rows =>
                {
                    for (int i = 0; i < c.ThresholdButtons.Count; i++)
                    {
                        InputControllerThresholdButton t = c.ThresholdButtons[i];
                        Row r = NewRow(rows, "threshold_buttons", i, $"Threshold {i + 1}");
                        r.Add("axis", Combo(axisProcSources, () => t.Source, v => t.Source = (uint)v, 150), r.F("source"));
                        r.Add("on", FloatBox(t.On, v => t.On = v, 40), r.F("on"), "0 .. 1");
                        r.Add("off", FloatBox(t.Off, v => t.Off = v, 40), r.F("off"), "0 .. 1");
                        r.Add("→", Combo(buttonOptions, () => t.OutputButton, v => t.OutputButton = (uint)v, 170), r.F("output_button"));
                        Finish(r, () => c.ThresholdButtons.RemoveAt(IndexOf(c.ThresholdButtons, t)), true);
                    }
                });

            Section("button_maps", "BUTTON MAPS", () => c.ButtonMaps.Count, () => rules.MaxButtonMaps, AddButtonMap,
                "Digital channel → HID button (numbered as in joy.cpl). Several maps on one button are OR-ed.",
                rows =>
                {
                    for (int i = 0; i < c.ButtonMaps.Count; i++)
                    {
                        InputControllerButtonMap m = c.ButtonMaps[i];
                        Row r = NewRow(rows, "button_maps", i, $"Map {i + 1}");
                        ChannelPicker(r, null, "source", () => m.Source, v => m.Source = v, 130);
                        r.Add("→", Combo(buttonOptions, () => m.OutputButton, v => m.OutputButton = (uint)v, 140), r.F("output_button"));
                        r.Add(null, Check("invert", m.Invert, v => m.Invert = v), null, "Pressed when the channel is released.");
                        Finish(r, () => c.ButtonMaps.RemoveAt(IndexOf(c.ButtonMaps, m)), true);
                    }
                });

            Section("hat_maps", "HAT MAPS", () => c.HatMaps.Count, () => rules.MaxHatMaps, AddHatMap,
                "Four channels → one 8-way hat. Diagonals from adjacent pairs, opposite pairs cancel. Unused directions may stay \"none\".",
                rows =>
                {
                    for (int i = 0; i < c.HatMaps.Count; i++)
                    {
                        InputControllerHatMap h = c.HatMaps[i];
                        Row r = NewRow(rows, "hat_maps", i, $"Hat map {i + 1}");
                        r.Add("→", Combo(hatOptions, () => h.OutputHat, v => h.OutputHat = (uint)v, 130), r.F("output_hat"));
                        r.Break();
                        ChannelPicker(r, "up", "up", () => h.Up, v => h.Up = v, 130);
                        ChannelPicker(r, "right", "right", () => h.Right, v => h.Right = v, 130);
                        r.Break();
                        ChannelPicker(r, "down", "down", () => h.Down, v => h.Down = v, 130);
                        ChannelPicker(r, "left", "left", () => h.Left, v => h.Left = v, 130);
                        Finish(r, () => c.HatMaps.RemoveAt(IndexOf(c.HatMaps, h)), true);
                    }
                });
        }

        private static int IndexOf<T>(RepeatedField<T> list, T item) where T : class
        {
            for (int i = 0; i < list.Count; i++)
            {
                if (ReferenceEquals(list[i], item)) return i;
            }
            return -1;
        }

        // -------------------------------------------------------------- sections

        private void Section(string list, string title, Func<int> count, Func<uint> max, Action add, string hint, Action<StackPanel> buildRows)
        {
            var root = new StackPanel { Margin = new Thickness(0, 4, 0, 2) };
            var header = new DockPanel { LastChildFill = true };

            var addButton = new Button
            {
                Content = "+ Add",
                Height = 20,
                Padding = new Thickness(8, 0, 8, 0),
                FontSize = 10,
                Margin = new Thickness(8, 0, 0, 0),
                ToolTip = "Add one with free pins/slots and a new id",
            };
            DockPanel.SetDock(addButton, Dock.Right);
            header.Children.Add(addButton);

            var titleBlock = new TextBlock
            {
                FontFamily = new FontFamily("Arial Black"),
                FontSize = 11,
                Foreground = Brushes.White,
                VerticalAlignment = VerticalAlignment.Center,
                Cursor = Cursors.Hand,
                ToolTip = "Click to collapse / expand",
            };
            header.Children.Add(titleBlock);
            sectionHeaders[list] = titleBlock;
            sectionAddButtons[list] = addButton;
            root.Children.Add(header);

            var body = new StackPanel();
            body.Children.Add(new TextBlock { Text = hint, FontSize = 10, Foreground = HintBrush, TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 1, 0, 2) });
            var listError = new TextBlock { Foreground = ErrorBrush, TextWrapping = TextWrapping.Wrap, Visibility = Visibility.Collapsed };
            sectionErrors[list] = listError;
            body.Children.Add(listError);
            var rows = new StackPanel();
            body.Children.Add(rows);
            buildRows(rows);
            root.Children.Add(body);

            void ApplyCollapsed()
            {
                bool collapsed = collapsedSections.Contains(list);
                body.Visibility = collapsed ? Visibility.Collapsed : Visibility.Visible;
                titleBlock.Tag = new Func<string>(() => $"{(collapsed ? "▸" : "▾")} {title}   {count()} / {max()}");
                titleBlock.Text = ((Func<string>)titleBlock.Tag)();
            }
            titleBlock.MouseLeftButtonUp += (s, e) =>
            {
                if (!collapsedSections.Remove(list)) collapsedSections.Add(list);
                ApplyCollapsed();
            };
            ApplyCollapsed();

            addButton.Click += (s, e) =>
            {
                add();
                collapsedSections.Remove(list);
                Rebuild();
            };
            refreshers.Add(() => addButton.IsEnabled = count() < max());

            Panel_Sections.Children.Add(root);
        }

        private void UpdateSectionHeaders()
        {
            foreach (TextBlock t in sectionHeaders.Values)
            {
                if (t.Tag is Func<string> text)
                {
                    string s = text();
                    if (t.Text != s) t.Text = s;
                }
            }
        }

        // ------------------------------------------------------------------ rows

        private sealed class Row
        {
            public string Key;
            public string List;
            public int Index;
            public StackPanel Lines;
            public WrapPanel Fields;
            // First line: [fields ... (wrap)] [x]. The remove button is docked right so
            // it keeps its own column instead of wrapping onto a line of its own.
            public DockPanel Header;
            public InputElementEditor Owner;

            /// <summary>Field path in the firmware's spelling ("digital_pins[2].pin").</summary>
            public string F(string member) => $"{List}[{Index}].{member}";

            public void Add(string label, FrameworkElement control, string field, string tooltip = null)
            {
                var border = new Border
                {
                    BorderThickness = new Thickness(1),
                    BorderBrush = Brushes.Transparent,
                    CornerRadius = new CornerRadius(2),
                    Child = control,
                };
                if (field != null)
                {
                    Owner.RegisterField(field, border);
                }
                var sp = new StackPanel { Orientation = Orientation.Horizontal, Margin = new Thickness(0, 1, 8, 1), ToolTip = tooltip };
                if (label != null)
                {
                    sp.Children.Add(new TextBlock { Text = label, Foreground = HintBrush, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 0, 3, 0) });
                }
                sp.Children.Add(border);
                Fields.Children.Add(sp);
            }

            /// <summary>Starts a new line of fields (hat directions).</summary>
            public void Break()
            {
                Fields = new WrapPanel { Margin = new Thickness(16, 0, 0, 0) };
                Lines.Children.Add(Fields);
            }
        }

        private Row NewRow(StackPanel rows, string list, int index, string title)
        {
            var lines = new StackPanel();
            var header = new DockPanel { LastChildFill = true };
            var fields = new WrapPanel();
            header.Children.Add(fields);
            fields.Children.Add(new TextBlock
            {
                Text = title,
                Width = 74,
                FontWeight = FontWeights.Bold,
                Foreground = Brushes.White,
                VerticalAlignment = VerticalAlignment.Center,
            });
            lines.Children.Add(header);
            rows.Children.Add(new Border
            {
                Background = RowBrush,
                CornerRadius = new CornerRadius(3),
                Padding = new Thickness(4, 2, 4, 2),
                Margin = new Thickness(0, 1, 0, 1),
                Child = lines,
            });
            return new Row { Key = $"{list}[{index}]", List = list, Index = index, Lines = lines, Fields = fields, Header = header, Owner = this };
        }

        private void Finish(Row r, Action remove, bool live)
        {
            if (live)
            {
                var text = new TextBlock { Foreground = LiveBrush, FontFamily = new FontFamily("Consolas"), VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 0, 8, 0) };
                r.Fields.Children.Add(text);
                liveRows.Add(new LiveRow { List = r.List, Index = r.Index, Text = text });
            }
            var removeButton = new Button
            {
                Content = "✕",
                Width = 22,
                Height = 20,
                FontSize = 10,
                Padding = new Thickness(0),
                ToolTip = "Remove. References to it from other elements stay and are shown as errors.",
                VerticalAlignment = VerticalAlignment.Center,
            };
            removeButton.Click += (s, e) =>
            {
                remove();
                Rebuild();
            };
            // Docked right in the first line (must precede the fill child).
            removeButton.Margin = new Thickness(4, 0, 0, 0);
            DockPanel.SetDock(removeButton, Dock.Right);
            r.Header.Children.Insert(0, removeButton);

            var error = new TextBlock { Foreground = ErrorBrush, TextWrapping = TextWrapping.Wrap, Visibility = Visibility.Collapsed, Margin = new Thickness(74, 0, 0, 1) };
            r.Lines.Children.Add(error);
            rowErrors[r.Key] = error;
        }

        // -------------------------------------------------------------- editors

        private ComboBox Combo(ObservableCollection<PickOption> options, Func<long> get, Action<long> set, double width)
        {
            var box = new ComboBox
            {
                ItemsSource = options,
                ItemTemplate = OptionTemplate,
                IsSynchronizedWithCurrentItem = false,
                Width = width,
                Height = 22,
                FontSize = 10,
                VerticalContentAlignment = VerticalAlignment.Center,
            };
            box.SelectionChanged += (s, e) =>
            {
                // Selections set by a refresh (or cleared by a list sync) are not edits.
                if (syncing || building || !(box.SelectedItem is PickOption o) || o.Value == get())
                {
                    return;
                }
                set(o.Value);
                Commit();
            };
            refreshers.Add(() => Select(box, options, get()));
            return box;
        }

        private static void Select(ComboBox box, IEnumerable<PickOption> options, long value)
        {
            PickOption o = options.FirstOrDefault(x => x.Value == value);
            if (!ReferenceEquals(box.SelectedItem, o))
            {
                box.SelectedItem = o;
            }
        }

        private CheckBox Check(string text, bool initial, Action<bool> set)
        {
            var box = new CheckBox { Content = text, IsChecked = initial, Foreground = NormalBrush, VerticalAlignment = VerticalAlignment.Center };
            box.Click += (s, e) =>
            {
                set(box.IsChecked == true);
                Commit();
            };
            return box;
        }

        private TextBox TextField(string initial, Func<string, bool> trySet, double width, string hint)
        {
            var box = new TextBox { Text = initial, Width = width, Height = 22, FontSize = 10, VerticalContentAlignment = VerticalAlignment.Center };
            box.TextChanged += (s, e) =>
            {
                if (building) return;
                // Every keystroke goes into the model so conflicts show while typing;
                // text that doesn't parse leaves the model alone and blocks Apply.
                MarkParse(box, trySet(box.Text), hint);
                Commit();
            };
            return box;
        }

        private TextBox UintBox(uint initial, Action<uint> set, double width) =>
            TextField(initial.ToString(CultureInfo.InvariantCulture), t =>
            {
                if (!uint.TryParse(t.Trim(), NumberStyles.None, CultureInfo.InvariantCulture, out uint v)) return false;
                set(v);
                return true;
            }, width, "A whole number >= 0");

        private TextBox IntBox(int initial, Action<int> set, double width) =>
            TextField(initial.ToString(CultureInfo.InvariantCulture), t =>
            {
                if (!int.TryParse(t.Trim(), NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out int v)) return false;
                set(v);
                return true;
            }, width, "A whole number");

        private TextBox FloatBox(float initial, Action<float> set, double width) =>
            TextField(initial.ToString(CultureInfo.InvariantCulture), t =>
            {
                // Accept a decimal comma too (German Windows); the model is plain float.
                if (!float.TryParse(t.Trim().Replace(',', '.'), NumberStyles.Float, CultureInfo.InvariantCulture, out float v)) return false;
                set(v);
                return true;
            }, width, "A number, e.g. 0.75");

        /// <summary>
        /// Element id box. While typing, references are left alone (intermediate
        /// values would capture other elements' references); when the box loses
        /// focus, references to the old id follow the rename if the old id is gone
        /// and the new one is unique.
        /// </summary>
        private TextBox IdBox(Func<uint> get, Action<uint> set)
        {
            TextBox box = UintBox(get(), set, 34);
            uint before = 0;
            box.GotKeyboardFocus += (s, e) => before = get();
            box.LostKeyboardFocus += (s, e) =>
            {
                uint after = get();
                if (after != before && RenameReferences(before, after))
                {
                    Commit();
                }
            };
            return box;
        }

        private bool RenameReferences(uint from, uint to)
        {
            if (working == null || from == 0 || to == 0 || CountId(from) != 0 || CountId(to) != 1)
            {
                return false;
            }
            bool changed = false;
            void Fix(InputControllerChannelRef r)
            {
                if (r != null && r.Source == from) { r.Source = to; changed = true; }
            }
            foreach (InputControllerAxisProc a in working.AxisProcs)
            {
                if (a.Source == from) { a.Source = to; changed = true; }
            }
            foreach (InputControllerThresholdButton t in working.ThresholdButtons)
            {
                if (t.Source == from) { t.Source = to; changed = true; }
            }
            foreach (InputControllerButtonMap m in working.ButtonMaps)
            {
                Fix(m.Source);
            }
            foreach (InputControllerHatMap h in working.HatMaps)
            {
                Fix(h.Up);
                Fix(h.Right);
                Fix(h.Down);
                Fix(h.Left);
            }
            return changed;
        }

        private int CountId(uint id) =>
            working.DigitalPins.Count(p => p.Id == id) + working.ShiftChains.Count(p => p.Id == id) +
            working.As5600.Count(p => p.Id == id) + working.AxisProcs.Count(p => p.Id == id);

        /// <summary>Source + bit pickers for one channel reference (button map source, hat direction).</summary>
        private void ChannelPicker(Row r, string label, string member, Func<InputControllerChannelRef> get, Action<InputControllerChannelRef> set,
                                   double sourceWidth)
        {
            ComboBox source = Combo(digitalSources, () => get()?.Source ?? None, v =>
            {
                if (v == None)
                {
                    set(null);
                    return;
                }
                InputControllerChannelRef cur = get() ?? new InputControllerChannelRef();
                cur.Source = (uint)v;
                // A bit the new source doesn't have would only become an error.
                if (cur.Bit >= InputControllerConfigValidator.DigitalChannelCount(working, InputControllerConfigValidator.FindElement(working, cur.Source)))
                {
                    cur.Bit = 0;
                }
                set(cur);
            }, sourceWidth);
            r.Add(label, source, r.F(member), null);
            RegisterField(r.F(member + ".source"), (Border)source.Parent);

            // Bits depend on this row's source, so this list is per row.
            var bits = new ObservableCollection<PickOption>();
            ComboBox bit = Combo(bits, () => get()?.Bit ?? 0, v =>
            {
                InputControllerChannelRef cur = get();
                if (cur != null) cur.Bit = (uint)v;
            }, 72);  // fits "bit 23"; 56 cut two-digit bits off
            // Runs before the Combo's own select-refresh (registered after this
            // one), so the list is current when the selection is set.
            refreshers.Insert(refreshers.Count - 1, () =>
            {
                InputControllerChannelRef cur = get();
                uint channels = cur == null ? 0 : InputControllerConfigValidator.DigitalChannelCount(working, InputControllerConfigValidator.FindElement(working, cur.Source));
                var specs = new List<OptionSpec>();
                for (uint b = 0; b < Math.Min(channels, 32u); b++)
                {
                    specs.Add(new OptionSpec(b, $"bit {b}", null));
                }
                long value = cur?.Bit ?? 0;
                if (cur != null && value >= channels)
                {
                    specs.Add(new OptionSpec(value, $"bit {value} (beyond)", ErrorBrush));
                }
                if (cur == null)
                {
                    specs.Add(new OptionSpec(0, "—", HintBrush));
                }
                Sync(bits, specs);
                bit.IsEnabled = cur != null && channels > 1;
            });
            r.Add("bit", bit, r.F(member + ".bit"), "Channel within the source: always 0 for a pin; 0 .. bytes×8-1 for a chain (0 = MSB of the first byte).");
        }

        // ------------------------------------------------------------- options

        /// <summary>Rebuilds the shared pickers' entries from the working copy (in place).</summary>
        private void RefreshOptions()
        {
            InputControllerConfig c = working ?? new InputControllerConfig();

            // ---- pins: allowed pins, annotated with who uses them; any other pin
            // the config names is appended so it shows (as not allowed).
            var pinUsers = new Dictionary<uint, List<string>>();
            void Use(uint pin, string who)
            {
                if (!pinUsers.TryGetValue(pin, out List<string> l)) pinUsers[pin] = l = new List<string>();
                l.Add(who);
            }
            foreach (InputControllerI2cBus b in c.I2CBuses) { Use(b.Sda, $"I2C {b.Bus} SDA"); Use(b.Scl, $"I2C {b.Bus} SCL"); }
            foreach (InputControllerDigitalPin p in c.DigitalPins) Use(p.Pin, $"Pin #{p.Id}");
            foreach (InputControllerShiftRegChain s in c.ShiftChains) { Use(s.Sck, $"Chain #{s.Id} SCK"); Use(s.Miso, $"Chain #{s.Id} MISO"); Use(s.Cs, $"Chain #{s.Id} CS"); }

            var pins = new List<OptionSpec>();
            IEnumerable<uint> listed = rules.PinsKnown ? rules.AllowedPins : Enumerable.Range(0, 49).Select(p => (uint)p);
            var listedSet = new HashSet<uint>(listed);
            foreach (uint pin in listedSet.Concat(pinUsers.Keys.Where(p => !listedSet.Contains(p))).OrderBy(p => p))
            {
                bool allowed = rules.PinAllowed(pin) && listedSet.Contains(pin);
                string text = pin == uint.MaxValue ? "GPIO ?" : $"GPIO {pin}";
                Brush brush = null;
                if (!allowed)
                {
                    text += " · not usable on this board";
                    brush = ErrorBrush;
                }
                if (pinUsers.TryGetValue(pin, out List<string> users))
                {
                    text += " · " + string.Join(", ", users);
                    if (allowed) brush = users.Count > 1 ? ErrorBrush : WarnBrush;
                }
                pins.Add(new OptionSpec(pin, text, brush));
            }
            Sync(pinOptions, pins);

            // ---- output slots: annotated with every writer.
            var buttonUsers = new Dictionary<uint, List<string>>();
            for (int i = 0; i < c.ButtonMaps.Count; i++) AddUser(buttonUsers, c.ButtonMaps[i].OutputButton, DescribeChannel(c, c.ButtonMaps[i].Source, $"map {i + 1}"));
            for (int i = 0; i < c.ThresholdButtons.Count; i++) AddUser(buttonUsers, c.ThresholdButtons[i].OutputButton, $"threshold {i + 1}");
            Sync(buttonOptions, Slots(rules.ButtonCount, buttonUsers, n => $"Button {n + 1}", false));

            var axisUsers = new Dictionary<uint, List<string>>();
            foreach (InputControllerAxisProc a in c.AxisProcs) AddUser(axisUsers, a.OutputAxis, $"Axis #{a.Id}");
            Sync(axisOptions, Slots(rules.AxisCount, axisUsers, n => n < AxisNames.Length ? AxisNames[n] : $"axis {n}", true));

            var hatUsers = new Dictionary<uint, List<string>>();
            for (int i = 0; i < c.HatMaps.Count; i++) AddUser(hatUsers, c.HatMaps[i].OutputHat, $"hat map {i + 1}");
            Sync(hatOptions, Slots(rules.HatCount, hatUsers, n => $"Hat {n}", true));

            // ---- I2C bus numbers, annotated with their pins.
            var buses = new List<OptionSpec>();
            var busValues = new SortedSet<uint>(Enumerable.Range(0, (int)Math.Min(rules.MaxI2cBuses, 8u)).Select(b => (uint)b));
            foreach (InputControllerI2cBus b in c.I2CBuses) busValues.Add(b.Bus);
            foreach (InputControllerAs5600 a in c.As5600) busValues.Add(a.Bus);
            foreach (uint bus in busValues)
            {
                InputControllerI2cBus def = c.I2CBuses.FirstOrDefault(b => b.Bus == bus);
                if (bus >= rules.MaxI2cBuses) buses.Add(new OptionSpec(bus, $"bus {bus} · no such bus", ErrorBrush));
                else if (def == null) buses.Add(new OptionSpec(bus, $"bus {bus} · not defined", WarnBrush));
                else buses.Add(new OptionSpec(bus, $"bus {bus} · SDA {def.Sda} / SCL {def.Scl}", null));
            }
            Sync(busOptions, buses);

            // ---- sources by id and name; ids that resolve to nothing (or to the
            // wrong kind) are appended so the reference shows and can be fixed.
            var digital = new List<OptionSpec> { new OptionSpec(None, "— none —", HintBrush) };
            foreach (InputControllerDigitalPin p in c.DigitalPins) digital.Add(new OptionSpec(p.Id, $"Pin #{p.Id} · GPIO {p.Pin}", null));
            foreach (InputControllerShiftRegChain s in c.ShiftChains) digital.Add(new OptionSpec(s.Id, $"Chain #{s.Id} · {s.Bytes * 8} bits", null));
            var digitalRefs = c.ButtonMaps.Select(m => m.Source)
                .Concat(c.HatMaps.SelectMany(h => new[] { h.Up, h.Right, h.Down, h.Left }))
                .Where(r => r != null).Select(r => r.Source);
            Sync(digitalSources, WithDangling(digital, digitalRefs, "not a pin or chain"));

            var analog = c.As5600.Select(a => new OptionSpec(a.Id, $"AS5600 #{a.Id} · bus {a.Bus}", null)).ToList();
            Sync(analogSources, WithDangling(analog, c.AxisProcs.Select(a => a.Source), "not an AS5600"));

            var axisProcs = c.AxisProcs.Select(a => new OptionSpec(a.Id, $"Axis #{a.Id} · {(a.OutputAxis < AxisNames.Length ? AxisNames[a.OutputAxis] : "axis " + a.OutputAxis)}", null)).ToList();
            Sync(axisProcSources, WithDangling(axisProcs, c.ThresholdButtons.Select(t => t.Source), "not an axis processor"));

            // ---- enums, plus out-of-range values from an imported file.
            Sync(pullOptions, EnumOptions(new[] { "none", "up", "down" }, 0, c.DigitalPins.Select(p => (long)(int)p.Pull)));
            Sync(calibrationOptions, EnumOptions(new[] { "auto", "stored" }, 0, c.AxisProcs.Select(a => (long)(int)a.Calibration)));
            Sync(spiModeOptions, EnumOptions(new[] { "0", "1", "2", "3" }, 0, c.ShiftChains.Select(s => (long)s.SpiMode)));
            Sync(bytesOptions, EnumOptions(new[] { "1 (8 bits)", "2 (16 bits)", "3 (24 bits)", "4 (32 bits)" }, 1, c.ShiftChains.Select(s => (long)s.Bytes)));
        }

        private static void AddUser(Dictionary<uint, List<string>> map, uint slot, string who)
        {
            if (!map.TryGetValue(slot, out List<string> l)) map[slot] = l = new List<string>();
            l.Add(who);
        }

        private static List<OptionSpec> Slots(uint count, Dictionary<uint, List<string>> users, Func<uint, string> name, bool exclusive)
        {
            var specs = new List<OptionSpec>();
            foreach (uint n in Enumerable.Range(0, (int)count).Select(n => (uint)n).Concat(users.Keys.Where(k => k >= count)).Distinct().OrderBy(n => n))
            {
                string text = n < count ? name(n) : $"#{n} · out of range";
                Brush brush = n < count ? null : ErrorBrush;
                if (users.TryGetValue(n, out List<string> who))
                {
                    text += " · " + string.Join(", ", who.Take(3)) + (who.Count > 3 ? $" +{who.Count - 3}" : "");
                    // Buttons are OR-ed (several writers fine); axes and hats take one.
                    if (n < count) brush = exclusive && who.Count > 1 ? ErrorBrush : WarnBrush;
                }
                specs.Add(new OptionSpec(n, text, brush));
            }
            return specs;
        }

        private static List<OptionSpec> WithDangling(List<OptionSpec> specs, IEnumerable<uint> references, string what)
        {
            var known = new HashSet<long>(specs.Select(s => s.Value));
            foreach (uint id in references.Distinct().OrderBy(i => i))
            {
                if (known.Add(id))
                {
                    specs.Add(new OptionSpec(id, id == 0 ? "— none —" : $"#{id} · {what}", ErrorBrush));
                }
            }
            return specs;
        }

        /// <summary>Entries first, first+1, ... named <paramref name="names"/>, plus any other value in use (flagged).</summary>
        private static List<OptionSpec> EnumOptions(string[] names, long first, IEnumerable<long> used)
        {
            var specs = names.Select((n, i) => new OptionSpec(first + i, n, null)).ToList();
            foreach (long v in used.Distinct().Where(v => v < first || v >= first + names.Length).OrderBy(v => v))
            {
                specs.Add(new OptionSpec(v, $"{v} (invalid)", ErrorBrush));
            }
            return specs;
        }

        private static string DescribeChannel(InputControllerConfig c, InputControllerChannelRef r, string fallback)
        {
            if (r == null) return fallback;
            InputElementRef el = InputControllerConfigValidator.FindElement(c, r.Source);
            switch (el.Kind)
            {
                case InputElementKind.DigitalPin: return $"Pin #{r.Source}";
                case InputElementKind.ShiftChain: return $"Chain #{r.Source}.{r.Bit}";
                default: return fallback;
            }
        }

        /// <summary>Makes <paramref name="list"/> match <paramref name="desired"/> keeping existing option objects (selections survive).</summary>
        private static void Sync(ObservableCollection<PickOption> list, IList<OptionSpec> desired)
        {
            for (int i = 0; i < desired.Count; i++)
            {
                OptionSpec d = desired[i];
                PickOption o;
                if (i < list.Count && list[i].Value == d.Value)
                {
                    o = list[i];
                }
                else
                {
                    int found = -1;
                    for (int j = i + 1; j < list.Count; j++)
                    {
                        if (list[j].Value == d.Value) { found = j; break; }
                    }
                    if (found >= 0)
                    {
                        list.Move(found, i);
                        o = list[i];
                    }
                    else
                    {
                        o = new PickOption(d.Value);
                        list.Insert(i, o);
                    }
                }
                o.Text = d.Text;
                o.Brush = d.Brush;
            }
            while (list.Count > desired.Count)
            {
                list.RemoveAt(list.Count - 1);
            }
        }

        // ----------------------------------------------------------- add defaults
        // A new element gets a fresh id and free pins/slots, so most additions are
        // valid as added and the user only adjusts what differs.

        private uint NextId()
        {
            uint max = 0;
            foreach (uint id in working.DigitalPins.Select(p => p.Id).Concat(working.ShiftChains.Select(p => p.Id))
                         .Concat(working.As5600.Select(p => p.Id)).Concat(working.AxisProcs.Select(p => p.Id)))
            {
                max = Math.Max(max, id);
            }
            return max + 1;
        }

        private HashSet<uint> UsedPins()
        {
            var used = new HashSet<uint>();
            foreach (InputControllerI2cBus b in working.I2CBuses) { used.Add(b.Sda); used.Add(b.Scl); }
            foreach (InputControllerDigitalPin p in working.DigitalPins) used.Add(p.Pin);
            foreach (InputControllerShiftRegChain s in working.ShiftChains) { used.Add(s.Sck); used.Add(s.Miso); used.Add(s.Cs); }
            return used;
        }

        private uint FreePin(HashSet<uint> used)
        {
            IEnumerable<uint> candidates = rules.PinsKnown ? rules.AllowedPins : Enumerable.Range(1, 48).Select(p => (uint)p);
            foreach (uint p in candidates)
            {
                if (used.Add(p)) return p;
            }
            return candidates.FirstOrDefault();
        }

        private uint FreeButton()
        {
            var used = new HashSet<uint>(working.ButtonMaps.Select(m => m.OutputButton).Concat(working.ThresholdButtons.Select(t => t.OutputButton)));
            for (uint n = 0; n < rules.ButtonCount; n++)
            {
                if (!used.Contains(n)) return n;
            }
            return 0;
        }

        private void AddI2cBus()
        {
            var defined = new HashSet<uint>(working.I2CBuses.Select(b => b.Bus));
            uint bus = 0;
            while (defined.Contains(bus) && bus + 1 < rules.MaxI2cBuses) bus++;
            HashSet<uint> used = UsedPins();
            working.I2CBuses.Add(new InputControllerI2cBus { Bus = bus, Sda = FreePin(used), Scl = FreePin(used), FreqHz = 100000, InternalPullups = true });
        }

        private void AddDigitalPin()
        {
            // The grip's switch wiring: to GND, pull-up, 5 ms (DefaultConfig.cpp).
            working.DigitalPins.Add(new InputControllerDigitalPin
            {
                Id = NextId(),
                Pin = FreePin(UsedPins()),
                Pull = InputControllerPull.Up,
                ActiveLow = true,
                DebounceMs = 5,
            });
        }

        private void AddAs5600()
        {
            // A defined bus without a sensor if there is one.
            var taken = new HashSet<uint>(working.As5600.Select(a => a.Bus));
            InputControllerI2cBus free = working.I2CBuses.FirstOrDefault(b => !taken.Contains(b.Bus));
            working.As5600.Add(new InputControllerAs5600 { Id = NextId(), Bus = free?.Bus ?? 0, Invert = false, MaxStep = 512 });
        }

        private void AddShiftChain()
        {
            // GripReader's values written out, as DefaultConfig.cpp's Warthog does.
            HashSet<uint> used = UsedPins();
            working.ShiftChains.Add(new InputControllerShiftRegChain
            {
                Id = NextId(),
                Cs = FreePin(used),
                Sck = FreePin(used),
                Miso = FreePin(used),
                Bytes = 3,
                FreqHz = 500000,
                SpiMode = 0,
                DebouncePolls = 3,
                ActiveLow = true,
                DisconnectOnAllZero = true,
            });
        }

        private void AddAxisProc()
        {
            var fed = new HashSet<uint>(working.AxisProcs.Select(a => a.Source));
            InputControllerAs5600 source = working.As5600.FirstOrDefault(a => !fed.Contains(a.Id)) ?? working.As5600.FirstOrDefault();
            var axes = new HashSet<uint>(working.AxisProcs.Select(a => a.OutputAxis));
            uint axis = 0;
            while (axes.Contains(axis) && axis + 1 < rules.AxisCount) axis++;
            working.AxisProcs.Add(new InputControllerAxisProc
            {
                Id = NextId(),
                Source = source?.Id ?? 0,
                OutputAxis = axis,
                Calibration = InputControllerCalibrationMode.InputControllerCalibrationAuto,
            });
        }

        private void AddThreshold()
        {
            // The grip's virtual button: on at 75 %, off below 73 %.
            working.ThresholdButtons.Add(new InputControllerThresholdButton
            {
                Source = working.AxisProcs.FirstOrDefault()?.Id ?? 0,
                On = 0.75f,
                Off = 0.73f,
                OutputButton = FreeButton(),
            });
        }

        private void AddButtonMap()
        {
            // The first digital channel nothing maps yet, in list order: adding
            // N maps after N pins wires pin i -> the next free button.
            var mapped = new HashSet<string>(working.ButtonMaps.Where(m => m.Source != null).Select(m => $"{m.Source.Source}/{m.Source.Bit}")
                .Concat(working.HatMaps.SelectMany(h => new[] { h.Up, h.Right, h.Down, h.Left }).Where(r => r != null).Select(r => $"{r.Source}/{r.Bit}")));
            InputControllerChannelRef source = null;
            foreach (InputControllerDigitalPin p in working.DigitalPins)
            {
                if (!mapped.Contains($"{p.Id}/0")) { source = new InputControllerChannelRef { Source = p.Id, Bit = 0 }; break; }
            }
            if (source == null)
            {
                foreach (InputControllerShiftRegChain s in working.ShiftChains)
                {
                    for (uint b = 0; b < Math.Min(s.Bytes, 4u) * 8 && source == null; b++)
                    {
                        if (!mapped.Contains($"{s.Id}/{b}")) source = new InputControllerChannelRef { Source = s.Id, Bit = b };
                    }
                    if (source != null) break;
                }
            }
            working.ButtonMaps.Add(new InputControllerButtonMap { Source = source, OutputButton = FreeButton() });
        }

        private void AddHatMap()
        {
            var hats = new HashSet<uint>(working.HatMaps.Select(h => h.OutputHat));
            uint hat = 0;
            while (hats.Contains(hat) && hat + 1 < rules.HatCount) hat++;
            working.HatMaps.Add(new InputControllerHatMap { OutputHat = hat });
        }
    }
}
