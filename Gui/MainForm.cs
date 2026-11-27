using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Security.Cryptography;
using System.Text;
using System.Threading;
using System.Windows.Forms;

namespace MapGeneratorGui
{
    /// <summary>
    /// 地图生成器 - the whole window.
    ///
    /// One compact column of caption + field rows on the left (single column,
    /// 8 densities one per row), the preview and the batch list on the right.
    /// Every map is produced by MapGeneratorCli.exe; this window only collects
    /// the arguments, reads the line protocol, and shows the isometric render of
    /// the written map (the radar frame stands in when there is none).
    ///
    /// Design size is 490 x 516 logical pixels, i.e. the same footprint as the
    /// editor's own terrain dialog. One DPI factor multiplies fonts and fixed
    /// sizes, and the process is DPI aware, so 150% is exactly 1.5x of that.
    /// </summary>
    internal sealed class MainForm : Form
    {
        // Order matches the tool's sliders: ore, slopes, vegetation, roads,
        // water, highways, cliffs, connectivity.
        private static readonly string[] SliderLabels =
        {
            "矿物密度", "坡度密度", "植被密度", "小路密度",
            "水密度", "公路密度", "悬崖密度", "连通性"
        };
        private static readonly int[] SliderDefaults = { 0, 83, 37, 100, 31, 0, 100, 100 };

        private static readonly string[] LandNames = { "内陆", "山地", "群岛", "大岛屿", "大岛屿群" };
        private static readonly string[] LandValues =
        {
            "inland", "mountainous", "archipelago", "continent", "team-continent"
        };

        // Fixed grid, in design pixels at 96 dpi. ONE size for both languages:
        // the caption column is as wide as the longest English caption
        // ("Connectivity") and the English "Random" boxes are abbreviated to
        // "Rnd", so switching the language only swaps text and nothing moves.
        private const int CaptionWidth = 92;
        private const int ContentWidth = 246;
        private const int SliderWidth = 125;
        private const int NumberWidth = 56;

        private TableLayoutPanel _settingsTable;

        private ComboBox _land;
        private NumericUpDown _width, _height;
        private TextBox _seed;
        private Button _seedRoll;
        private CheckBox _randomSeed;
        private NumericUpDown _count, _workers;
        private ComboBox _players;
        private NumericUpDown _area;
        private readonly TrackBar[] _tracks = new TrackBar[SliderLabels.Length];
        private readonly NumericUpDown[] _numbers = new NumericUpDown[SliderLabels.Length];
        private readonly CheckBox[] _randoms = new CheckBox[SliderLabels.Length];
        private CheckBox _tech, _allRandom;
        private TextBox _output;
        private Button _generate, _stop;
        private ProgressBar _progress;
        private Label _status, _params;
        private ListView _list;
        private PictureBox _preview;
        private Button _openOutput, _openMap;
        private bool _fitted;

        // ---- language ---------------------------------------------------
        // Two languages: the window's own chrome plus every runtime string.
        // Captions and status lines are registered through Loc()/SetStatus(),
        // so switching only re-applies text and never touches generation state.
        private static readonly string[] SliderLabelsEn =
        {
            "Ore", "Slopes", "Vegetation", "Roads",
            "Water", "Highways", "Cliffs", "Connectivity"
        };
        private static readonly string[] LandNamesEn =
        {
            "Inland", "Mountainous", "Archipelago", "Large island", "Island group"
        };

        private sealed class TextPair
        {
            public Control Control;
            public string Zh;
            public string En;
        }

        /// <summary>False for the QA entry points, which must not read or write it.</summary>
        internal static bool ConfigEnabled = true;

        private readonly List<TextPair> _localized = new List<TextPair>();
        private GuiSettings _settings;
        private bool _english;
        private ComboBox _lang;
        private string _statusZh = "就绪";
        private string _statusEn = "Ready";
        private MapOutcome[] _outcomes = new MapOutcome[0];
        private int[] _rowStates = new int[0];
        private bool _sawFailure;

        private string L(string zh, string en)
        {
            return _english ? en : zh;
        }

        /// <summary>Registers a caption for ApplyLanguage and applies it now.</summary>
        private T Loc<T>(T control, string zh, string en) where T : Control
        {
            _localized.Add(new TextPair { Control = control, Zh = zh, En = en });
            control.Text = L(zh, en);
            return control;
        }

        private void SetStatus(string zh, string en)
        {
            _statusZh = zh;
            _statusEn = en;
            _status.Text = L(zh, en);
        }

        /// <summary>Loads the window's own INI and applies it to the controls.</summary>
        private void ApplySettings()
        {
            if (_settings == null)
                return;
            if (_land.Items.Count > 0)
                _land.SelectedIndex = Math.Min(Math.Max(_settings.Terrain, 0), _land.Items.Count - 1);
            _width.Value = Clamp(_settings.Width, _width);
            _height.Value = Clamp(_settings.Height, _height);
            _players.SelectedIndex = Math.Min(Math.Max(_settings.Players, 0), _players.Items.Count - 1);
            _area.Value = Clamp(_settings.StartArea, _area);
            _tech.Checked = _settings.Tech;
            for (var i = 0; i < _randoms.Length; ++i)
            {
                _numbers[i].Value = Clamp(_settings.Densities[i], _numbers[i]);
                _randoms[i].Checked = _settings.Random[i];
            }
            // The master must not cascade over the per-slider values just read.
            _syncing = true;
            try
            {
                _allRandom.Checked = _settings.AllRandom;
            }
            finally
            {
                _syncing = false;
            }
            _randomSeed.Checked = _settings.RandomSeed;
            if (!_settings.RandomSeed && _settings.Seed.Length > 0)
                _seed.Text = _settings.Seed;
            _count.Value = Clamp(_settings.Count, _count);
            _workers.Value = Clamp(_settings.Workers, _workers);
            if (_settings.Output.Length > 0)
                _output.Text = _settings.Output;
            UpdateDensityModes();
            UpdateSeedMode();
        }

        private static decimal Clamp(int value, NumericUpDown box)
        {
            return Math.Min(Math.Max(value, (int)box.Minimum), (int)box.Maximum);
        }

        /// <summary>Snapshots the controls into the INI model.</summary>
        private GuiSettings CollectSettings()
        {
            var settings = new GuiSettings
            {
                Language = _english ? "en" : "zh",
                Terrain = Math.Max(0, _land.SelectedIndex),
                Width = (int)_width.Value,
                Height = (int)_height.Value,
                Players = Math.Max(0, _players.SelectedIndex),
                StartArea = (int)_area.Value,
                Tech = _tech.Checked,
                AllRandom = _allRandom.Checked,
                RandomSeed = _randomSeed.Checked,
                Seed = _seed.Text.Trim(),
                Count = (int)_count.Value,
                Workers = (int)_workers.Value,
                Output = _output.Text.Trim()
            };
            for (var i = 0; i < _randoms.Length; ++i)
            {
                settings.Densities[i] = (int)_numbers[i].Value;
                settings.Random[i] = _randoms[i].Checked;
            }
            return settings;
        }

        private void SaveSettings()
        {
            if (!ConfigEnabled || _land == null)
                return;
            CollectSettings().Save(GuiSettings.DefaultPath);
        }

        private void ApplyLanguage()
        {
            foreach (var pair in _localized)
                pair.Control.Text = _english ? pair.En : pair.Zh;

            if (_list != null && _list.Columns.Count >= 4)
            {
                _list.Columns[0].Text = L("种子", "Seed");
                _list.Columns[1].Text = L("状态", "State");
                _list.Columns[2].Text = L("生成耗时", "Time");
                _list.Columns[3].Text = L("结果", "Result");
                // Re-apply the widths, and let the last column take exactly the
                // remainder: writing a header text makes the control recompute
                // its horizontal extent, and a total wider than the view would
                // pop up a horizontal scroll bar that is not there at startup.
                _list.Columns[0].Width = S(84);
                _list.Columns[1].Width = S(72);
                _list.Columns[2].Width = S(70);
                _list.Columns[3].Width = Math.Max(S(60),
                    _list.ClientSize.Width - S(84 + 72 + 70));
            }

            if (_land != null)
            {
                var land = _land.SelectedIndex;
                _land.BeginUpdate();
                try
                {
                    _land.Items.Clear();
                    _land.Items.AddRange(_english ? LandNamesEn : LandNames);
                }
                finally
                {
                    _land.EndUpdate();
                }
                _land.SelectedIndex = Math.Min(Math.Max(land, 0), _land.Items.Count - 1);
            }

            if (_status != null)
                _status.Text = L(_statusZh, _statusEn);


            var selected = SelectedOutcome();
            if (_params != null)
                _params.Text = selected != null
                    ? Describe(selected.Settings, selected.Seed)
                    : "";
            RefreshRows();
        }

        private void OnLanguageChanged(object sender, EventArgs e)
        {
            _english = _lang != null && _lang.SelectedIndex == 1;
            ApplyLanguage();
            SaveSettings();
        }

        private CancellationTokenSource _cancel;
        private volatile bool _busy;
        private int _total;
        private MapSettings _lastSettings;
        private MapSettings[] _rowSettings = new MapSettings[0];
        private int[] _percents = new int[0];
        private string[] _folders = new string[0];
        private uint[] _seedValues = new uint[0];

        public MainForm()
        {
            BuildUi();
        }

        internal float ScaleFactor
        {
            get { return _scale; }
        }

        /// <summary>"zh" or "en" - what the language switch is on (for --ui-report).</summary>
        internal string Language
        {
            get { return _english ? "en" : "zh"; }
        }

        /// <summary>Combo and its row, so a check can prove nothing is clipped.</summary>
        internal string LanguageLayout
        {
            get
            {
                if (_lang == null || _lang.Parent == null)
                    return "";
                return _lang.Bounds + " in " + _lang.Parent.ClientRectangle
                     + " (row " + _lang.Parent.Parent.Height + ")";
            }
        }

        /// <summary>Combo bounds in client pixels, so a check can place it.</summary>
        internal string LanguageCombo
        {
            get
            {
                if (_lang == null)
                    return "";
                var screen = _lang.PointToScreen(Point.Empty);
                var client = PointToClient(screen);
                return client.X + "," + client.Y + "," + _lang.Width + "x" + _lang.Height;
            }
        }

        internal int LeftPanelWidth
        {
            get { return _settingsTable == null ? 0 : _settingsTable.Width; }
        }

        internal Size LeftTableSize
        {
            get { return _settingsTable == null ? Size.Empty : _settingsTable.Size; }
        }

        internal string RowHeights
        {
            get
            {
                if (_settingsTable == null)
                    return "";
                var parts = new System.Text.StringBuilder();
                var heights = _settingsTable.GetRowHeights();
                for (var row = 0; row < heights.Length; ++row)
                {
                    if (row > 0)
                        parts.Append(' ');
                    parts.Append(heights[row].ToString(CultureInfo.InvariantCulture));
                }
                return parts.ToString();
            }
        }

        internal string ColumnWidths
        {
            get
            {
                if (_settingsTable == null)
                    return "";
                var widths = _settingsTable.GetColumnWidths();
                return string.Join(" ", Array.ConvertAll(widths, value => value.ToString(CultureInfo.InvariantCulture)));
            }
        }

        /// <summary>Checks the master checkbox really drives its eight children.</summary>
        /// <summary>Runs one map through the window itself and reports the row.</summary>
        internal string SelfTestBatch(string folder)
        {
            _output.Text = folder;
            _count.Value = 3;
            _workers.Value = 1;
            _randomSeed.Checked = true;
            // Random densities: the parameter line must show what each map was
            // actually built with, not what the sliders still say.
            _allRandom.Checked = true;
            OnGenerate(this, EventArgs.Empty);
            var deadline = Environment.TickCount + 180000;
            while (_busy && Environment.TickCount < deadline)
                Application.DoEvents();

            if (_list.Items.Count == 0)
                return "{\"ran\": false}";
            var text = new StringBuilder();
            text.Append("{\"rows\": [");
            for (var i = 0; i < _list.Items.Count; ++i)
            {
                var row = _list.Items[i];
                row.Selected = true;
                Application.DoEvents();
                if (i > 0)
                    text.Append(", ");
                text.Append("{\"seed\": ").Append(Quote(row.Text));
                text.Append(", \"state\": ").Append(Quote(row.SubItems.Count > 1 ? row.SubItems[1].Text : ""));
                text.Append(", \"seconds\": ").Append(Quote(row.SubItems.Count > 2 ? row.SubItems[2].Text : ""));
                text.Append(", \"detail\": ").Append(Quote(row.SubItems.Count > 3 ? row.SubItems[3].Text : ""));
                text.Append(", \"params\": ").Append(Quote(_params.Text));
                text.Append("}");
            }
            text.Append("]}");
            return text.ToString();
        }

        private static string Quote(string value)
        {
            return "\"" + (value ?? "").Replace("\\", "\\\\").Replace("\"", "\\\"") + "\"";
        }

        internal bool RandomToggleWorks()
        {
            _allRandom.Checked = true;
            var ok = true;
            for (var i = 0; i < _randoms.Length; ++i)
                ok &= _randoms[i].Checked && !_tracks[i].Enabled && !_numbers[i].Enabled;

            // Unchecking one child must clear that child only, and the master
            // follows without touching the other seven.
            _randoms[0].Checked = false;
            ok &= !_randoms[0].Checked && _tracks[0].Enabled && _numbers[0].Enabled;
            for (var i = 1; i < _randoms.Length; ++i)
                ok &= _randoms[i].Checked && !_tracks[i].Enabled;
            ok &= !_allRandom.Checked;

            // Turning the master off from there clears the rest.
            _allRandom.Checked = true;
            _allRandom.Checked = false;
            for (var i = 0; i < _randoms.Length; ++i)
                ok &= !_randoms[i].Checked && _tracks[i].Enabled && _numbers[i].Enabled;
            return ok;
        }

        internal bool SettingsFit
        {
            get
            {
                if (_settingsTable == null)
                    return true;
                return _settingsTable.Height + _settingsTable.Margin.Vertical <= ClientSize.Height;
            }
        }

        // ---------------------------------------------------------------
        // layout
        // ---------------------------------------------------------------
        private float _scale = 1F;

        /// <summary>Design pixels (96 dpi) to real pixels.</summary>
        private int S(int value)
        {
            return (int)Math.Round(value * _scale);
        }

        private void BuildUi()
        {
            ApplyDpi();
            _settings = ConfigEnabled
                ? GuiSettings.Load(GuiSettings.DefaultPath)
                : new GuiSettings();
            // RMG_GUI_LANG wins over the stored language, so the UI checks can
            // render either one without touching the user's file.
            var forced = Environment.GetEnvironmentVariable("RMG_GUI_LANG");
            _english = !string.IsNullOrEmpty(forced)
                ? string.Equals(forced, "en", StringComparison.OrdinalIgnoreCase)
                : _settings.Language == "en";
            Loc(this, "地图生成器", "Map generator");
            AutoScaleMode = AutoScaleMode.None;
            StartPosition = FormStartPosition.CenterScreen;
            MinimumSize = new Size(S(540), S(470));
            ClientSize = new Size(S(680), S(548));

            var root = new TableLayoutPanel
            {
                Dock = DockStyle.Fill,
                ColumnCount = 2,
                RowCount = 1
            };
            root.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            root.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
            root.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
            Controls.Add(root);

            BuildSettings(root);
            BuildPreview(root);
            ApplySettings();
            ApplyLanguage();

            var cli = Paths.CliExecutable;
            SetStatus(File.Exists(cli) ? "就绪" : "找不到 MapGeneratorCli.exe",
                      File.Exists(cli) ? "Ready" : "MapGeneratorCli.exe not found");
            _generate.Enabled = File.Exists(cli);
            _openMap.Enabled = true;
            _openOutput.Enabled = true;
            UpdateDensityModes();
            UpdateSeedMode();
        }

        private void ApplyDpi()
        {
            // The process is DPI aware (see Program), so this is the monitor's
            // real DPI; RMG_GUI_SCALE lets a check render at a chosen scale.
            var dpi = 96F;
            try
            {
                using (var graphics = Graphics.FromHwnd(IntPtr.Zero))
                    dpi = graphics.DpiX;
            }
            catch (Exception)
            {
            }
            if (dpi < 72F || dpi > 480F)
                dpi = 96F;

            var forced = Environment.GetEnvironmentVariable("RMG_GUI_SCALE");
            double value;
            if (!string.IsNullOrEmpty(forced)
                && double.TryParse(forced, NumberStyles.Float, CultureInfo.InvariantCulture, out value)
                && value > 0.5 && value < 4.0)
                dpi = (float)(96.0 * value);

            _scale = dpi / 96F;
            // A point size is already DPI aware: 9 pt renders 12 px at 96 dpi and
            // 18 px at 144 dpi by itself. Multiplying it here would scale the text
            // twice and make every control 1.5x too tall at 150%.
            Font = new Font(SystemFonts.MessageBoxFont.FontFamily, 9F, FontStyle.Regular, GraphicsUnit.Point);
        }

        private void BuildSettings(Control host)
        {
            var table = new TableLayoutPanel
            {
                ColumnCount = 2,
                RowCount = 0,
                AutoSize = true,
                AutoSizeMode = AutoSizeMode.GrowAndShrink,
                Margin = new Padding(S(6), S(6), S(2), S(2)),
                Anchor = AnchorStyles.Top | AnchorStyles.Left
            };
            // Absolute, never AutoSize: the caption column keeps one width for
            // both languages, so the field column starts at the same x and
            // nothing shifts when the language changes.
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, S(CaptionWidth)));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            ((TableLayoutPanel)host).Controls.Add(table, 0, 0);
            _settingsTable = table;

            _land = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Width = S(132) };
            _land.Items.AddRange(_english ? LandNamesEn : LandNames);
            _land.SelectedIndex = 0;
            AddRow(table, "地形", "Terrain", _land);

            _width = MakeNumber(8, 486, 80, 56);
            _height = MakeNumber(13, 252, 120, 56);
            // Fixed strip, so its width is known before the land combo is sized.
            var extent = new Panel { Size = new Size(S(133), S(23)), Margin = Padding.Empty };
            _width.Location = new Point(0, 0);
            extent.Controls.Add(_width);
            extent.Controls.Add(new Label
            {
                Text = "×", AutoSize = false, Location = new Point(S(58), S(2)),
                Size = new Size(S(16), S(20)), TextAlign = ContentAlignment.MiddleCenter
            });
            _height.Location = new Point(S(77), 0);
            extent.Controls.Add(_height);
            AddRow(table, "尺寸", "Size", extent);
            // The land combo ends exactly where the size row ends.
            _land.Width = S(133);

            var seedStrip = new Panel { Size = new Size(S(ContentWidth), S(23)), AutoSize = false, Margin = Padding.Empty };
            _seed = new TextBox { Text = "0", Location = new Point(0, 0), Size = new Size(S(80), S(23)) };
            _seedRoll = Loc(new Button
            {
                AutoSize = false, Location = new Point(S(83), 0), Size = new Size(S(50), S(23))
            }, "换", "Roll");
            _seedRoll.Click += OnRollSeed;
            _randomSeed = Loc(new CheckBox
            {
                AutoSize = true,
                Checked = true,
                Location = new Point(S(SliderWidth + NumberWidth + 6), S(3))
            }, "随机", "Rnd");
            _randomSeed.CheckedChanged += OnSeedModeChanged;
            seedStrip.Controls.Add(_seed);
            seedStrip.Controls.Add(_seedRoll);
            seedStrip.Controls.Add(_randomSeed);
            AddRow(table, "种子", "Seed", seedStrip);

            _count = MakeNumber(1, 999, 1, 52);
            _workers = MakeNumber(1, 32, 1, 56);
            var batch = new Panel { Size = new Size(S(ContentWidth), S(23)), Margin = Padding.Empty };
            _count.Location = new Point(0, 0);
            batch.Controls.Add(_count);
            batch.Controls.Add(Loc(new Label
            {
                AutoSize = false, Location = new Point(S(SliderWidth - 66), S(2)),
                Size = new Size(S(62), S(20)), TextAlign = ContentAlignment.MiddleRight
            }, "并行", "Parallel"));
            _workers.Location = new Point(S(SliderWidth + 3), 0);
            batch.Controls.Add(_workers);
            AddRow(table, "张数", "Maps", batch);

            _players = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Width = S(52) };
            for (var i = 0; i <= 8; ++i)
                _players.Items.Add(i.ToString(CultureInfo.InvariantCulture));
            _players.SelectedIndex = 4;
            _area = MakeNumber(36, 4000, 400, 56);
            var playersRow = new Panel { Size = new Size(S(ContentWidth), S(23)), Margin = Padding.Empty };
            _players.Location = new Point(0, 0);
            playersRow.Controls.Add(_players);
            playersRow.Controls.Add(Loc(new Label
            {
                AutoSize = false, Location = new Point(S(SliderWidth - 66), S(2)),
                Size = new Size(S(62), S(20)), TextAlign = ContentAlignment.MiddleRight
            }, "出生区", "Start area"));
            _area.Location = new Point(S(SliderWidth + 3), 0);
            playersRow.Controls.Add(_area);
            AddRow(table, "玩家人数", "Players", playersRow);

            for (var i = 0; i < SliderLabels.Length; ++i)
            {
                var strip = new Panel
                {
                    Size = new Size(S(ContentWidth), S(22)),
                    Margin = Padding.Empty,
                    AutoSize = false
                };
                var track = new TrackBar
                {
                    Minimum = 0, Maximum = 100, TickStyle = TickStyle.None,
                    LargeChange = 10, SmallChange = 1, Value = SliderDefaults[i],
                    AutoSize = false,
                    Location = new Point(0, S(2)),
                    Size = new Size(S(SliderWidth), S(18))
                };
                var number = MakeNumber(0, 100, SliderDefaults[i], NumberWidth);
                number.Location = new Point(S(SliderWidth + 3), 0);
                var random = Loc(new CheckBox
                {
                    AutoSize = true,
                    Location = new Point(S(SliderWidth + NumberWidth + 6), S(2))
                }, "随机", "Rnd");
                _tracks[i] = track;
                _numbers[i] = number;
                _randoms[i] = random;
                track.ValueChanged += (sender, e) => { if (number.Value != track.Value) number.Value = track.Value; };
                number.ValueChanged += (sender, e) => { if (track.Value != (int)number.Value) track.Value = (int)number.Value; };
                random.CheckedChanged += OnDensityModeChanged;
                strip.Controls.Add(track);
                strip.Controls.Add(number);
                strip.Controls.Add(random);
                AddRow(table, SliderLabels[i], SliderLabelsEn[i], strip);
            }

            _tech = Loc(new CheckBox { AutoSize = true, Margin = new Padding(0, S(3), S(12), 0) },
                        "科技建筑", "Tech buildings");
            _allRandom = Loc(new CheckBox { AutoSize = true, Margin = new Padding(0, S(3), 0, 0) },
                             "全部随机", "Randomize all");
            _allRandom.CheckedChanged += OnAllRandomChanged;
            var toggles = Flow();
            toggles.Controls.Add(_tech);
            toggles.Controls.Add(_allRandom);
            AddRow(table, "", "", toggles);

            AddRow(table, "输出", "Output", OutputRow());

            _generate = Loc(new Button
            {
                AutoSize = false, Size = new Size(S(120), S(25)), Margin = new Padding(0, 0, S(6), 0)
            }, "生成", "Generate");
            _generate.Click += OnGenerate;
            _stop = Loc(new Button
            {
                AutoSize = false, Size = new Size(S(120), S(25)), Enabled = false, Margin = Padding.Empty
            }, "停止", "Stop");
            _stop.Click += OnStop;
            var buttons = Flow();
            buttons.Controls.Add(_generate);
            buttons.Controls.Add(_stop);
            AddRow(table, "", "", buttons);

            _openMap = Loc(new Button
            {
                AutoSize = false, Size = new Size(S(120), S(25)), Margin = new Padding(0, 0, S(6), 0)
            }, "打开地图文件", "Open map");
            _openMap.Click += OnOpenMap;
            _openOutput = Loc(new Button
            {
                AutoSize = false, Size = new Size(S(120), S(25)), Margin = Padding.Empty
            }, "打开输出目录", "Open output");
            _openOutput.Click += OnOpenOutput;
            var openFlow = Flow();
            openFlow.Controls.Add(_openMap);
            openFlow.Controls.Add(_openOutput);
            AddRow(table, "", "", openFlow);

            _output.Text = Paths.DefaultOutputDirectory();
        }

        /// <summary>Path field and its button on one fixed-height strip, so the
        /// button is centred with the field instead of hanging above it.</summary>
        private Control OutputRow()
        {
            // Short path field with its button right beside it: the row does not
            // stretch to the column width.
            var strip = new Panel { Size = new Size(S(ContentWidth), S(23)), Margin = Padding.Empty };
            _output = new TextBox
            {
                Location = new Point(0, 0),
                Size = new Size(S(ContentWidth - 26), S(23)),
                Anchor = AnchorStyles.Left | AnchorStyles.Top
            };
            var browse = new Button
            {
                Text = "…",
                AutoSize = false,
                Location = new Point(S(ContentWidth - 24), 0),
                Size = new Size(S(24), S(23))
            };
            browse.Click += OnBrowse;
            strip.Controls.Add(_output);
            strip.Controls.Add(browse);
            return strip;
        }

        private void BuildPreview(Control host)
        {
            var panel = new Panel { Dock = DockStyle.Fill, Padding = new Padding(S(2), S(6), S(6), 0) };
            ((TableLayoutPanel)host).Controls.Add(panel, 1, 0);

            var table = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 1, RowCount = 6 };
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
            // Absolute: the title row holds the combo box, and an auto-sized row
            // measures shorter than the control, which clips its bottom border.
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, S(34)));  // title
            table.RowStyles.Add(new RowStyle(SizeType.AutoSize));        // progress
            table.RowStyles.Add(new RowStyle(SizeType.AutoSize));        // status
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, S(92))); // batch list, fixed
            table.RowStyles.Add(new RowStyle(SizeType.AutoSize));        // parameters of the selected map
            table.RowStyles.Add(new RowStyle(SizeType.Percent, 100));    // preview, grows
            panel.Controls.Add(table);

            // Title row: the caption on the left, then a flexible spacer, then the
            // language switch in the window's top-right corner. Three sibling
            // columns (no nested panel): a ComboBox takes its height from the font
            // and a container one pixel short clips its bottom border, which is
            // exactly what a nested row did.
            var titleRow = new TableLayoutPanel
            {
                ColumnCount = 4,
                RowCount = 1,
                AutoSize = false,
                Dock = DockStyle.Fill,
                Height = S(34),
                Margin = new Padding(0, 0, 0, S(2))
            };
            titleRow.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            titleRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
            titleRow.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            titleRow.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            titleRow.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));

            titleRow.Controls.Add(Loc(new Label
            {
                AutoSize = true,
                Font = new Font(Font.FontFamily, Font.Size + 1F, FontStyle.Bold),
                Anchor = AnchorStyles.Left,
                Margin = new Padding(0, 0, 0, 0)
            }, "成图预览", "Map preview"), 0, 0);

            titleRow.Controls.Add(Loc(new Label
            {
                Text = "语言/Language",
                AutoSize = true,
                TextAlign = ContentAlignment.MiddleRight,
                Anchor = AnchorStyles.Right,
                Margin = new Padding(0, 0, S(8), 0)
            }, "语言/Language", "语言/Language"), 2, 0);

            _lang = new ComboBox
            {
                DropDownStyle = ComboBoxStyle.DropDownList,
                Width = S(96),
                Margin = Padding.Empty,
                Anchor = AnchorStyles.Right,
                DropDownHeight = S(110)
            };
            _lang.Items.Add("中文");
            _lang.Items.Add("English");
            _lang.SelectedIndex = _english ? 1 : 0;
            _lang.SelectedIndexChanged += OnLanguageChanged;
            // WinForms keeps a ComboBox at a font-derived height that is a couple
            // of pixels short once the font is 9 pt at 150 %, and the theme frame's
            // bottom line then falls outside the window. One explicit, padded
            // height keeps the whole border inside the control.
            _lang.Height = S(26);
            titleRow.Controls.Add(_lang, 3, 0);

            table.Controls.Add(titleRow, 0, 0);

            _progress = new ProgressBar { Dock = DockStyle.Fill, Minimum = 0, Maximum = 1000, Height = S(9) };
            table.Controls.Add(_progress, 0, 1);

            _status = new Label { Text = "就绪", AutoSize = true, Anchor = AnchorStyles.Left, Margin = new Padding(0, S(2), 0, S(3)) };
            table.Controls.Add(_status, 0, 2);

            _list = new ListView
            {
                Dock = DockStyle.Fill,
                View = View.Details,
                FullRowSelect = true,
                HideSelection = false,
                MultiSelect = false,
                Margin = new Padding(0, 0, 0, S(2))
            };
            _list.Columns.Add("种子", S(84));
            _list.Columns.Add("状态", S(72));
            _list.Columns.Add("生成耗时", S(70));
            _list.Columns.Add("结果", S(148));
            _list.SelectedIndexChanged += OnSelectionChanged;
            _list.DoubleClick += OnOpenMap;
            table.Controls.Add(_list, 0, 3);

            _params = new Label
            {
                Text = "",
                AutoSize = false,
                Dock = DockStyle.Fill,
                Height = S(48),
                Margin = new Padding(0, S(2), 0, S(2))
            };
            table.Controls.Add(_params, 0, 4);

            _preview = new PictureBox
            {
                Dock = DockStyle.Fill,
                SizeMode = PictureBoxSizeMode.Zoom,
                BorderStyle = BorderStyle.FixedSingle,
                BackColor = SystemColors.Window,
                Margin = new Padding(0, S(2), 0, S(6))
            };
            table.Controls.Add(_preview, 0, 5);
        }

        private void AddSpanRow(TableLayoutPanel table, Control content)
        {
            var row = table.RowCount++;
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, S(30)));
            // Left edge on the field column so the row reads as part of the grid,
            // but free to use the full width of the table.
            content.Margin = new Padding(S(CaptionWidth), S(2), 0, 0);
            content.Anchor = AnchorStyles.Left;
            table.Controls.Add(content, 0, row);
            table.SetColumnSpan(content, table.ColumnCount);
        }

        private static FlowLayoutPanel Flow()
        {
            return new FlowLayoutPanel
            {
                AutoSize = true,
                AutoSizeMode = AutoSizeMode.GrowAndShrink,
                WrapContents = false,
                Margin = Padding.Empty
            };
        }

        private void AddRow(TableLayoutPanel table, string caption, string captionEn, Control content)
        {
            var row = table.RowCount++;
            // One height for every row: the column reads as a grid instead of a
            // ragged stack where combo rows and slider rows differ by a few px.
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, S(30)));

            table.Controls.Add(Loc(new Label
            {
                AutoSize = true,
                TextAlign = ContentAlignment.MiddleLeft,
                Anchor = AnchorStyles.Left,
                Margin = new Padding(0, 0, S(6), 0)
            }, caption, captionEn), 0, row);

            content.Margin = new Padding(0, S(2), 0, 0);
            content.Anchor = AnchorStyles.Left;
            table.Controls.Add(content, 1, row);
        }

        private NumericUpDown MakeNumber(int min, int max, int value, int width)
        {
            return new NumericUpDown
            {
                Minimum = min,
                Maximum = max,
                Value = Math.Min(Math.Max(value, min), max),
                Width = S(width),
                Margin = Padding.Empty
            };
        }

        // ---------------------------------------------------------------
        // control handlers
        // ---------------------------------------------------------------
        private void OnSeedModeChanged(object sender, EventArgs e)
        {
            UpdateSeedMode();
        }

        private void UpdateSeedMode()
        {
            _seed.Enabled = !_randomSeed.Checked;
            _count.Enabled = _randomSeed.Checked;
        }

        private void OnRollSeed(object sender, EventArgs e)
        {
            _randomSeed.Checked = false;
            var bytes = new byte[4];
            using (var rng = RandomNumberGenerator.Create())
                rng.GetBytes(bytes);
            _seed.Text = BitConverter.ToUInt32(bytes, 0).ToString(CultureInfo.InvariantCulture);
        }

        /// <summary>Guards the master/child check boxes from re-entering each other.</summary>
        private bool _syncing;

        private void OnDensityModeChanged(object sender, EventArgs e)
        {
            if (_syncing)
                return;
            UpdateDensityModes();
        }

        private void OnAllRandomChanged(object sender, EventArgs e)
        {
            if (_syncing)
                return;
            _syncing = true;
            try
            {
                foreach (var random in _randoms)
                    random.Checked = _allRandom.Checked;
            }
            finally
            {
                _syncing = false;
            }
            UpdateDensityModes();
        }

        private void UpdateDensityModes()
        {
            for (var i = 0; i < _randoms.Length; ++i)
            {
                var enabled = !_randoms[i].Checked;
                _tracks[i].Enabled = enabled;
                _numbers[i].Enabled = enabled;
            }
            var all = true;
            foreach (var random in _randoms)
                all &= random.Checked;
            if (_allRandom.Checked != all)
            {
                _syncing = true;
                try
                {
                    _allRandom.Checked = all;
                }
                finally
                {
                    _syncing = false;
                }
            }
        }

        private void OnBrowse(object sender, EventArgs e)
        {
            using (var dialog = new FolderBrowserDialog())
            {
                dialog.Description = L("选择地图保存目录", "Choose the map folder");
                dialog.ShowNewFolderButton = true;
                var current = _output.Text.Trim();
                if (current.Length > 0 && Directory.Exists(current))
                    dialog.SelectedPath = current;
                if (dialog.ShowDialog(this) == DialogResult.OK)
                    _output.Text = dialog.SelectedPath;
            }
        }

        private void OnOpenOutput(object sender, EventArgs e)
        {
            var directory = _output.Text.Trim();
            if (directory.Length == 0)
                return;
            try
            {
                Directory.CreateDirectory(directory);
                System.Diagnostics.Process.Start(directory);
            }
            catch (Exception)
            {
            }
        }

        private void OnOpenMap(object sender, EventArgs e)
        {
            var outcome = SelectedOutcome();
            if (outcome == null || outcome.MapFile.Length == 0 || !File.Exists(outcome.MapFile))
            {
                OnOpenOutput(sender, e);
                return;
            }
            try
            {
                System.Diagnostics.Process.Start("explorer.exe", "/select,\"" + outcome.MapFile + "\"");
            }
            catch (Exception)
            {
            }
        }

        // ---------------------------------------------------------------
        // generation
        // ---------------------------------------------------------------
        private void OnGenerate(object sender, EventArgs e)
        {
            if (_busy)
                return;

            var width = (int)_width.Value;
            var height = (int)_height.Value;
            if (width + 2 * height > 512)
            {
                MessageBox.Show(this,
                                L("宽加两倍高度最多 512 格，请调小地图尺寸。",
                                  "Width plus twice the height must not exceed 512 cells; reduce the map size."),
                                L("参数无效", "Invalid settings"),
                                MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return;
            }
            if (!File.Exists(Paths.CliExecutable))
            {
                MessageBox.Show(this, L("找不到 ", "Cannot find ") + Paths.CliExecutable,
                                L("参数无效", "Invalid settings"),
                                MessageBoxButtons.OK, MessageBoxIcon.Error);
                return;
            }

            var settings = new MapSettings
            {
                Land = LandValues[Math.Max(0, _land.SelectedIndex)],
                Width = width,
                Height = height,
                Players = Math.Max(0, _players.SelectedIndex),
                StartingArea = (int)_area.Value,
                Tech = _tech.Checked,
                Ore = (int)_numbers[0].Value,
                Slopes = (int)_numbers[1].Value,
                Vegetation = (int)_numbers[2].Value,
                Roads = (int)_numbers[3].Value,
                Water = (int)_numbers[4].Value,
                Highways = (int)_numbers[5].Value,
                Cliffs = (int)_numbers[6].Value,
                Connectivity = (int)_numbers[7].Value
            };
            for (var i = 0; i < _randoms.Length; ++i)
                settings.DensityRandom[i] = _randoms[i].Checked;

            var seeds = new List<uint>();
            if (_randomSeed.Checked)
            {
                var count = Math.Max(1, (int)_count.Value);
                var seen = new HashSet<uint>();
                using (var rng = RandomNumberGenerator.Create())
                {
                    var bytes = new byte[4];
                    while (seen.Count < count)
                    {
                        rng.GetBytes(bytes);
                        seen.Add(BitConverter.ToUInt32(bytes, 0));
                    }
                }
                seeds.AddRange(seen);
            }
            else
            {
                uint seed;
                if (!uint.TryParse(_seed.Text.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out seed))
                {
                    MessageBox.Show(this,
                                    L("种子必须是 32 位无符号整数（0–4294967295）。",
                                      "The seed must be an unsigned 32-bit integer (0-4294967295)."),
                                    L("参数无效", "Invalid settings"),
                                    MessageBoxButtons.OK, MessageBoxIcon.Warning);
                    return;
                }
                seeds.Add(seed);
            }

            var root = _output.Text.Trim();
            if (root.Length == 0)
                root = Paths.DefaultOutputDirectory();
            var runFolder = Path.Combine(root, DateTime.Now.ToString("yyyyMMdd-HHmmss"));
            try
            {
                Directory.CreateDirectory(runFolder);
            }
            catch (Exception error)
            {
                MessageBox.Show(this, L("无法创建输出目录：", "Cannot create the output folder: ") + error.Message,
                                L("参数无效", "Invalid settings"),
                                MessageBoxButtons.OK, MessageBoxIcon.Error);
                return;
            }
            _output.Text = root;

            _list.Items.Clear();
            _lastSettings = settings;
            _rowSettings = new MapSettings[seeds.Count];
            _outcomes = new MapOutcome[seeds.Count];
            _rowStates = new int[seeds.Count];
            _sawFailure = false;
            // Nothing is selected yet, so the parameter line stays empty until a
            // row of this batch is clicked.
            _params.Text = "";
            _total = seeds.Count;
            _percents = new int[_total];
            _folders = new string[_total];
            _seedValues = seeds.ToArray();
            for (var i = 0; i < _total; ++i)
            {
                var item = new ListViewItem(_seedValues[i].ToString(CultureInfo.InvariantCulture));
                item.SubItems.Add(L("排队", "Queued"));
                item.SubItems.Add("—");
                item.SubItems.Add("");
                _list.Items.Add(item);
                _folders[i] = Path.Combine(runFolder, (i + 1).ToString("0000") + "-seed-" + _seedValues[i]);
            }

            _progress.Value = 0;
            SetStatus("准备生成…", "Preparing...");
            _busy = true;
            _cancel = new CancellationTokenSource();
            _generate.Enabled = false;
            _stop.Enabled = true;
            _openOutput.Enabled = true;

            var workers = Math.Max(1, Math.Min((int)_workers.Value, _total));
            var queue = new ConcurrentQueue<int>();
            for (var i = 0; i < _total; ++i)
                queue.Enqueue(i);

            var threads = new List<Thread>();
            for (var w = 0; w < workers; ++w)
            {
                var thread = new Thread(() => WorkerLoop(settings, queue)) { IsBackground = true };
                threads.Add(thread);
                thread.Start();
            }
            var watcher = new Thread(() =>
            {
                foreach (var thread in threads)
                    thread.Join();
                RunOnUi(FinishBatch);
            }) { IsBackground = true };
            watcher.Start();
        }

        private void WorkerLoop(MapSettings settings, ConcurrentQueue<int> queue)
        {
            var token = _cancel != null ? _cancel.Token : CancellationToken.None;
            var rng = new Random(unchecked(Environment.TickCount * 31 + Thread.CurrentThread.ManagedThreadId));
            while (!token.IsCancellationRequested)
            {
                int index;
                if (!queue.TryDequeue(out index))
                    return;

                var item = index;
                var perMap = settings.AnyRandomDensity ? settings.WithRandomDensities(rng) : settings;

                RunOnUi(() =>
                {
                    if (item < _rowStates.Length)
                        _rowStates[item] = 1;
                    if (item < _list.Items.Count)
                        _list.Items[item].SubItems[1].Text = L("生成中", "Running");
                });

                var text = new System.Text.StringBuilder();
                var outcome = CliRunner.Run(_folders[item], _seedValues[item], perMap,
                    percent => RunOnUi(() => OnProgress(item, percent)), text, token);
                if (token.IsCancellationRequested)
                {
                    outcome.Succeeded = false;
                    outcome.Status = "已停止";
                    outcome.Detail = "已停止";
                }

                try
                {
                    Directory.CreateDirectory(outcome.Folder);
                    File.WriteAllText(Path.Combine(outcome.Folder, "generate.log"), text.ToString());
                }
                catch (Exception)
                {
                }

                RunOnUi(() => OnJobFinished(item, outcome));
            }
        }

        private void OnProgress(int index, int percent)
        {
            if (index >= 0 && index < _percents.Length)
                _percents[index] = Math.Min(100, Math.Max(0, percent));
            var sum = 0;
            foreach (var value in _percents)
                sum += value;
            var total = _total * 100;
            _progress.Value = total <= 0
                ? 0
                : Math.Min(_progress.Maximum, sum * _progress.Maximum / total);
        }

        private void OnJobFinished(int index, MapOutcome outcome)
        {
            if (index < 0 || index >= _list.Items.Count)
                return;
            if (index < _rowSettings.Length)
                _rowSettings[index] = outcome.Settings;
            if (index < _rowStates.Length)
                _rowStates[index] = 2;
            if (index < _outcomes.Length)
                _outcomes[index] = outcome;

            var item = _list.Items[index];
            item.ToolTipText = outcome.Detail;
            RenderRow(index, outcome);

            var took = FormatTime(outcome.Milliseconds);
            _percents[index] = 100;
            var done = 0;
            var failed = 0;
            for (var i = 0; i < _rowStates.Length; ++i)
            {
                if (_rowStates[i] != 2)
                    continue;
                ++done;
                if (_outcomes[i] == null || !_outcomes[i].Succeeded)
                    ++failed;
            }
            if (outcome.Succeeded)
            {
                SetStatus("已完成 " + done + " / " + _total + " · " + took
                          + (failed > 0 ? " · 未完成 " + failed : ""),
                          "Done " + done + " / " + _total + " · " + took
                          + (failed > 0 ? " · " + failed + " incomplete" : ""));
            }
            else
            {
                _sawFailure = true;
                SetStatus("失败：" + (outcome.Detail.Length > 0 ? outcome.Detail : "未完成 " + failed + " / " + _total),
                          "Failed: " + (outcome.Detail.Length > 0 ? outcome.Detail : failed + " of " + _total + " incomplete"));
            }
            if (_list.SelectedItems.Count == 0)
                item.Selected = true;
            if (item.Selected)
                ShowPreview(outcome);
        }

        /// <summary>Paints one row from its state, so a language switch can redo it.</summary>
        private void RenderRow(int index, MapOutcome outcome)
        {
            if (index < 0 || index >= _list.Items.Count)
                return;
            var item = _list.Items[index];
            var state = index < _rowStates.Length ? _rowStates[index] : 0;
            if (state < 2)
            {
                item.SubItems[1].Text = state == 1 ? L("生成中", "Running") : L("排队", "Queued");
                item.SubItems[2].Text = "—";
                item.SubItems[3].Text = "";
                item.ForeColor = SystemColors.WindowText;
                return;
            }
            if (outcome == null)
                return;

            var stopped = outcome.Status == "已停止";
            item.SubItems[1].Text = outcome.Succeeded
                ? L("完成", "Done")
                : stopped ? L("已停止", "Stopped")
                : L("失败", "Failed") + " · " + ShortReason(outcome);
            item.SubItems[2].Text = FormatTime(outcome.Milliseconds);
            item.SubItems[3].Text = outcome.Succeeded
                ? (outcome.HardErrors > 0
                    ? L("已保存", "Saved") + " · " + L("硬错误 ", "hard errors ") + outcome.HardErrors
                    : L("已保存", "Saved"))
                : outcome.Detail;
            item.ForeColor = outcome.Succeeded
                ? Color.ForestGreen
                : stopped ? SystemColors.GrayText : Color.Firebrick;
        }

        private void RefreshRows()
        {
            if (_list == null)
                return;
            for (var i = 0; i < _list.Items.Count; ++i)
                RenderRow(i, i < _outcomes.Length ? _outcomes[i] : null);
        }

        private string FormatTime(long milliseconds)
        {
            return milliseconds >= 1000
                ? (milliseconds / 1000.0).ToString("0.0", CultureInfo.InvariantCulture) + L(" 秒", " s")
                : milliseconds.ToString(CultureInfo.InvariantCulture) + L(" 毫秒", " ms");
        }

        private void FinishBatch()
        {
            _busy = false;
            _generate.Enabled = true;
            _stop.Enabled = false;
            _progress.Value = _progress.Maximum;
            if (_sawFailure)
                SetStatus("已停止", "Stopped");
            else
                SetStatus(_statusZh + " · 全部结束", _statusEn + " · all finished");
        }

        private void OnStop(object sender, EventArgs e)
        {
            if (_cancel != null)
                _cancel.Cancel();
            _stop.Enabled = false;
            SetStatus("正在停止…", "Stopping...");
        }

        // ---------------------------------------------------------------
        // preview
        // ---------------------------------------------------------------
        private void OnSelectionChanged(object sender, EventArgs e)
        {
            ShowPreview(SelectedOutcome());
        }

        private MapOutcome SelectedOutcome()
        {
            if (_list.SelectedItems.Count == 0)
                return null;
            var index = _list.SelectedItems[0].Index;
            if (index < 0 || index >= _folders.Length)
                return null;
            var radar = Path.Combine(_folders[index], "radar.png");
            var render = Path.Combine(_folders[index], "render.png");
            var map = Path.Combine(_folders[index], "map.yrm");
            return new MapOutcome
            {
                Seed = _seedValues[index],
                Folder = _folders[index],
                // The densities this particular map was generated with, not the
                // ones still sitting in the panel.
                Settings = index < _rowSettings.Length && _rowSettings[index] != null
                    ? _rowSettings[index]
                    : _lastSettings,
                RadarFile = File.Exists(radar) ? radar : "",
                // Absent when the tool could not draw it, e.g. on a machine
                // without the game data; the radar frame is shown instead.
                RenderFile = File.Exists(render) ? render : "",
                MapFile = File.Exists(map) ? map : ""
            };
        }

        /// <summary>Three short lines of the values a map was generated with.</summary>
        private string Describe(MapSettings settings, long seed)
        {
            if (settings == null)
                return "";
            var land = L("内陆", "Inland");
            var at = Array.IndexOf(LandValues, settings.Land);
            if (at >= 0 && at < LandNames.Length)
                land = (_english ? LandNamesEn : LandNames)[at];
            // Three short lines, so the whole line stays visible at 150 %.
            var first = (seed >= 0 ? L("种子 ", "Seed ") + seed + " · " : "")
                        + land + " " + settings.Width + "×" + settings.Height
                        + " · " + settings.Players + L(" 人", " players")
                        + L(" · 出生区 ", " · start area ") + settings.StartingArea
                        + L(" · 科技 ", " · tech ") + (settings.Tech ? L("是", "yes") : L("否", "no"));
            var second = L("矿物 ", "Ore ") + settings.Ore
                         + L(" · 坡度 ", " · slopes ") + settings.Slopes
                         + L(" · 植被 ", " · vegetation ") + settings.Vegetation
                         + L(" · 小路 ", " · roads ") + settings.Roads;
            var third = L("水 ", "Water ") + settings.Water
                        + L(" · 公路 ", " · highways ") + settings.Highways
                        + L(" · 悬崖 ", " · cliffs ") + settings.Cliffs
                        + L(" · 连通 ", " · connectivity ") + settings.Connectivity;
            return first + "\n" + second + "\n" + third;
        }

        /// <summary>Short form of the failure for the state cell.</summary>
        private string ShortReason(MapOutcome outcome)
        {
            var detail = outcome.Detail ?? "";
            var at = detail.IndexOf(L("退出码", "exit code"), StringComparison.Ordinal);
            if (at >= 0)
                return detail.Substring(at).Trim();
            at = detail.IndexOf("ERROR ", StringComparison.Ordinal);
            if (at >= 0)
                detail = detail.Substring(at + 6);
            detail = detail.Trim();
            return detail.Length <= 18 ? detail : detail.Substring(0, 18) + "…";
        }

        private void ShowPreview(MapOutcome outcome)
        {
            _params.Text = outcome != null ? Describe(outcome.Settings, outcome.Seed) : "";
            if (_preview.Image != null)
            {
                var old = _preview.Image;
                _preview.Image = null;
                old.Dispose();
            }
            if (outcome == null)
                return;

            // The isometric render of the map, and the radar frame for a folder
            // that has none (an older batch, or a render that could not be
            // drawn). PictureBoxSizeMode.Zoom fits either one into the panel
            // without changing the window's layout.
            var path = outcome.RenderFile.Length > 0
                ? outcome.RenderFile
                : outcome.RadarFile.Length > 0
                    ? outcome.RadarFile
                    : Path.Combine(outcome.Folder, "radar.png");
            if (!File.Exists(path))
            {
                SetStatus("种子 " + outcome.Seed + " · 暂无预览",
                          "Seed " + outcome.Seed + " · no preview yet");
                return;
            }
            try
            {
                using (var stream = new FileStream(path, FileMode.Open, FileAccess.Read))
                using (var image = Image.FromStream(stream))
                    _preview.Image = new Bitmap(image);
            }
            catch (Exception error)
            {
                SetStatus("读取预览失败：" + error.Message,
                          "Failed to load the preview: " + error.Message);
            }
        }

        // ---------------------------------------------------------------
        // background -> UI
        // ---------------------------------------------------------------
        private void RunOnUi(Action action)
        {
            if (IsDisposed || !IsHandleCreated)
                return;
            try
            {
                BeginInvoke(action);
            }
            catch (InvalidOperationException)
            {
            }
        }

        protected override void OnShown(EventArgs e)
        {
            base.OnShown(e);

            // Fit the window to the settings column: the controls are small, so a
            // fixed default height would leave a large empty band under them.
            if (!_fitted && _settingsTable != null)
            {
                _fitted = true;
                PerformLayout();
                var needed = Math.Max(MinimumSize.Height,
                                      _settingsTable.PreferredSize.Height + _settingsTable.Margin.Vertical + S(6));
                if (needed > S(120) && needed != ClientSize.Height)
                    ClientSize = new Size(ClientSize.Width, needed);
            }
        }

        protected override void OnLoad(EventArgs e)
        {
            base.OnLoad(e);
            var working = Screen.FromControl(this).WorkingArea;
            var width = Math.Min(Width, working.Width - S(16));
            var height = Math.Min(Height, working.Height - S(16));
            if (width != Width || height != Height)
                Size = new Size(width, height);
        }

        protected override void OnFormClosing(FormClosingEventArgs e)
        {
            if (_busy && _cancel != null)
            {
                _cancel.Cancel();
                _busy = false;
            }
            SaveSettings();
            base.OnFormClosing(e);
        }
    }
}
