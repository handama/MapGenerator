using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Runtime.InteropServices;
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
    /// one slider per row), the preview and the batch list on the right.
    /// Every map is produced by MapGeneratorCli.exe; this window only collects
    /// the arguments, reads the line protocol, and shows the map render.
    /// </summary>
    internal sealed class MainForm : Form
    {
        // Order matches the tool's sliders: ore, slopes, vegetation, roads,
        // water, highways, cliffs, connectivity, surface cover, wetness, terrain wave.
        private static readonly string[] SliderLabels =
        {
            "矿物密度", "斜坡密度", "植被密度", "小路密度",
            "水密度", "公路密度", "悬崖密度", "连通性", "装饰地表", "湿润度", "地形波动"
        };
        private static readonly int[] SliderDefaults = { 0, 83, 37, 100, 31, 0, 100, 100, 50, 50, MapSettings.DefaultTerrainWave };

        private static readonly string[] LandNames = { "内陆", "群岛", "大岛屿", "组队岛屿", "随机" };
        private static readonly string[] LandValues =
            { "inland", "archipelago", "continent", "team-continent", MapSettings.RandomChoice };
        // Keep the IDs saved in older INI files. ID 1 was Mountainous.
        private static readonly int[] LandSettingIds = { 0, 2, 3, 4, 5 };
        private static readonly string[] TheaterNames = { "温和", "雪地", "随机" };
        private static readonly string[] TheaterValues = { "temperate", "snow", MapSettings.RandomChoice };
        private static readonly string[] LightingNames = { "随机", "清晨", "下午", "黄昏", "夜晚" };
        private static readonly string[] LightingValues = { MapSettings.RandomChoice, "morning", "afternoon", "dusk", "night" };

        private const int MinMapDimension = 12;
        private const int MapDimensionSumLimit = 512;

        // Fixed grid, in design pixels at 96 dpi. ONE size for both languages:
        // the caption column is as wide as the longest English caption
        // ("Connectivity") and the English "Random" boxes are abbreviated to
        // "Rnd", so switching the language only swaps text and nothing moves.
        private const int CaptionWidth = 92;
        private const int ContentWidth = 246;
        private const int SliderWidth = 125;
        private const int NumberWidth = 56;

        private TableLayoutPanel _settingsTable;

        private ComboBox _land, _theater, _lighting;
        private NumericUpDown _width, _height;
        private CheckBox _randomSize;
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
        private ComboBox _renderSize;
        private ComboBox _generator;
        private CheckBox _symmetry;
        private CheckBox _emphasizeOre, _markPlayers, _frameMode;
        private TextBox _editorDirectory, _gameDirectory, _output;
        private readonly System.Windows.Forms.Timer _settingsSaveTimer = new System.Windows.Forms.Timer { Interval = 250 };
        private Button _generate, _stop;
        private ProgressBar _progress;
        private Label _status;
        private readonly Label[] _mapInfoLines = new Label[3];
        private ListView _list;
        private PictureBox _preview;
        private bool _fitted;

        // ---- language ---------------------------------------------------
        // Two languages: the window's own chrome plus every runtime string.
        // Captions and status lines are registered through Loc()/SetStatus(),
        // so switching only re-applies text and never touches generation state.
        private static readonly string[] SliderLabelsEn =
        {
            "Ore", "Slopes", "Vegetation", "Roads",
            "Water", "Highways", "Cliffs", "Connectivity", "Surface cover", "Wetness", "Terrain wave"
        };
        private static readonly string[] LandNamesEn = { "Inland", "Archipelago", "Large island", "Team islands", "Random" };
        private static readonly string[] TheaterNamesEn = { "Temperate", "Snow", "Random" };
        private static readonly string[] LightingNamesEn = { "Random", "Morning", "Afternoon", "Dusk", "Night" };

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
            _generator.SelectedIndex = _settings.UseNewGenerator ? 1 : 0;
            _symmetry.Checked = _settings.Symmetry;
            _land.SelectedIndex = Math.Max(0, Array.IndexOf(LandSettingIds, _settings.Terrain));
            _theater.SelectedIndex = Math.Max(0, Array.IndexOf(TheaterValues, _settings.Theater));
            _lighting.SelectedIndex = Math.Max(0, Array.IndexOf(LightingValues, _settings.TimeOfDay));
            _width.Value = Clamp(_settings.Width, _width);
            _height.Value = Clamp(_settings.Height, _height);
            _players.SelectedIndex = Math.Min(Math.Max(_settings.Players, 0), _players.Items.Count - 1);
            _randomSize.Checked = _settings.RandomSize;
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
            _seed.Text = _settings.Seed;
            _count.Value = Clamp(_settings.Count, _count);
            _workers.Value = Clamp(_settings.Workers, _workers);
            _renderSize.SelectedIndex = _settings.FullMap ? 1 : 0;
            _emphasizeOre.Checked = _settings.EmphasizeOre;
            _markPlayers.Checked = _settings.MarkPlayers;
            _frameMode.Checked = _settings.FrameMode;
            _editorDirectory.Text = _settings.EditorDirectory;
            _gameDirectory.Text = _settings.GameDirectory;
            if (_settings.Output != null)
                _output.Text = _settings.Output;
            UpdateDensityModes();
            UpdateSeedMode();
            UpdateSizeMode();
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
                ShowDetailedWarnings = _settings.ShowDetailedWarnings,
                UseNewGenerator = _generator.SelectedIndex == 1,
                Symmetry = _symmetry.Checked,
                Terrain = LandSettingIds[Math.Max(0, _land.SelectedIndex)],
                Theater = TheaterValues[Math.Max(0, _theater.SelectedIndex)],
                TimeOfDay = LightingValues[Math.Max(0, _lighting.SelectedIndex)],
                Width = (int)_width.Value,
                Height = (int)_height.Value,
                RandomSize = _randomSize.Checked,
                Players = Math.Max(0, _players.SelectedIndex),
                StartArea = (int)_area.Value,
                Tech = _tech.Checked,
                AllRandom = _allRandom.Checked,
                RandomSeed = _randomSeed.Checked,
                Seed = _seed.Text.Trim(),
                Count = (int)_count.Value,
                Workers = (int)_workers.Value,
                FullMap = _renderSize.SelectedIndex == 1,
                EmphasizeOre = _emphasizeOre.Checked,
                MarkPlayers = _markPlayers.Checked,
                FrameMode = _frameMode.Checked,
                RenderFormat = _settings.RenderFormat,
                EditorDirectory = _editorDirectory.Text.Trim(),
                GameDirectory = _gameDirectory.Text.Trim(),
                Output = _output.Text.Trim()
            };
            for (var i = 0; i < _randoms.Length; ++i)
            {
                settings.Densities[i] = (int)_numbers[i].Value;
                settings.Random[i] = _randoms[i].Checked;
            }
            return settings;
        }

        private void WatchSettingsChanges()
        {
            if (!ConfigEnabled)
                return;

            _settingsSaveTimer.Tick += (sender, e) => SaveSettings();
            foreach (var combo in new[] { _generator, _land, _theater, _lighting, _players, _renderSize })
                combo.SelectedIndexChanged += QueueSettingsSave;
            foreach (var number in new[] { _width, _height, _area, _count, _workers })
                number.ValueChanged += QueueSettingsSave;
            foreach (var number in _numbers)
                number.ValueChanged += QueueSettingsSave;
            foreach (var check in new[] { _symmetry, _tech, _allRandom, _randomSize, _randomSeed, _emphasizeOre, _markPlayers, _frameMode })
                check.CheckedChanged += QueueSettingsSave;
            foreach (var check in _randoms)
                check.CheckedChanged += QueueSettingsSave;
            foreach (var text in new[] { _seed, _editorDirectory, _gameDirectory, _output })
                text.TextChanged += QueueSettingsSave;

            if (!File.Exists(GuiSettings.DefaultPath))
                SaveSettings();
        }

        private void QueueSettingsSave(object sender, EventArgs e)
        {
            _settingsSaveTimer.Stop();
            _settingsSaveTimer.Start();
        }

        private void SaveSettings()
        {
            _settingsSaveTimer.Stop();
            if (!ConfigEnabled || _land == null)
                return;

            try
            {
                CollectSettings().Save(GuiSettings.DefaultPath);
            }
            catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
            {
                SetStatus("无法保存配置。" + error.Message, "Could not save settings. " + error.Message);
            }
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

            SetComboItems(_generator, new[] { L("经典生成器", "Classic"), L("独立生成器", "New generator") });
            SetComboItems(_land, _english ? LandNamesEn : LandNames);
            SetComboItems(_theater, _english ? TheaterNamesEn : TheaterNames);
            SetComboItems(_lighting, _english ? LightingNamesEn : LightingNames);
            if (_renderSize != null)
            {
                var fullMap = _renderSize.SelectedIndex == 1;
                _renderSize.Items.Clear();
                _renderSize.Items.AddRange(new[] { L("可视范围", "LocalSize"), L("全尺寸", "Full size") });
                _renderSize.SelectedIndex = fullMap ? 1 : 0;
            }

            if (_status != null)
                _status.Text = L(_statusZh, _statusEn);


            UpdateMapInfo(SelectedOutcome());
            RefreshRows();
        }

        private void OnLanguageChanged(object sender, EventArgs e)
        {
            _english = _lang != null && _lang.SelectedIndex == 1;
            ApplyLanguage();
            SaveSettings();
        }

        private static void SetComboItems(ComboBox combo, string[] items)
        {
            var selection = Math.Max(0, combo.SelectedIndex);
            combo.BeginUpdate();
            try
            {
                combo.Items.Clear();
                combo.Items.AddRange(items);
                combo.SelectedIndex = Math.Min(selection, items.Length - 1);
            }
            finally
            {
                combo.EndUpdate();
            }
        }

        private CancellationTokenSource _cancel;
        private volatile bool _busy;
        private int _total;
        private MapSettings _lastSettings;
        private MapSettings[] _rowSettings = new MapSettings[0];
        private int[] _percents = new int[0];
        private string _batchFolder = "";
        private string[] _mapNames = new string[0];
        private uint[] _seedValues = new uint[0];

        public MainForm()
        {
            Disposed += (sender, e) => _settingsSaveTimer.Dispose();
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

        /// <summary>Runs one map through the window itself and reports the row.</summary>
        internal string SelfTestBatch(string folder, MapSettings settings, out bool passed)
        {
            _output.Text = folder;
            _editorDirectory.Text = settings.EditorDirectory;
            _gameDirectory.Text = settings.GameDirectory;
            _settings.RenderFormat = settings.RenderFormat;
            _frameMode.Checked = true;
            _renderSize.SelectedIndex = 1;
            _workers.Value = 1;
            _generator.SelectedIndex = settings.UseNewGenerator ? 1 : 0;
            _symmetry.Checked = settings.Symmetry;
            if (settings.UseNewGenerator)
            {
                _count.Value = 1;
                _randomSeed.Checked = false;
                _seed.Text = "4196118121";
                _randomSize.Checked = false;
                _width.Value = settings.Width;
                _height.Value = settings.Height;
                _land.SelectedIndex = Array.IndexOf(LandValues, settings.Land);
                _theater.SelectedIndex = Array.IndexOf(TheaterValues, settings.Theater);
                _allRandom.Checked = false;
                foreach (var random in _randoms)
                    random.Checked = false;
                _numbers[1].Value = settings.Slopes;
                _numbers[4].Value = settings.Water;
                _numbers[5].Value = settings.Highways;
                _numbers[6].Value = settings.Cliffs;
                _numbers[7].Value = settings.Connectivity;
                _numbers[10].Value = settings.TerrainWave;
            }
            else
            {
                _count.Value = 3;
                _randomSeed.Checked = true;
                _allRandom.Checked = true;
            }
            OnGenerate(this, EventArgs.Empty);
            var deadline = Environment.TickCount + 180000;
            while (_busy && Environment.TickCount < deadline)
                Application.DoEvents();

            passed = !_busy && _list.Items.Count == (settings.UseNewGenerator ? 1 : 3);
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
                text.Append("{\"seed\": ").Append(SelfTest.Quote(row.Text));
                text.Append(", \"state\": ").Append(SelfTest.Quote(row.SubItems.Count > 1 ? row.SubItems[1].Text : ""));
                text.Append(", \"seconds\": ").Append(SelfTest.Quote(row.SubItems.Count > 2 ? row.SubItems[2].Text : ""));
                text.Append(", \"detail\": ").Append(SelfTest.Quote(row.SubItems.Count > 3 ? row.SubItems[3].Text : ""));
                var mapInfo = string.Join("\n", Array.ConvertAll(_mapInfoLines, line => line.Text));
                text.Append(", \"params\": ").Append(SelfTest.Quote(mapInfo));
                var outcome = _outcomes[i];
                passed &= outcome != null && outcome.Succeeded
                    && File.Exists(outcome.MapFile) && File.Exists(outcome.RenderFile);
                if (settings.UseNewGenerator)
                    passed &= outcome != null && outcome.RampCount > 0 && !string.IsNullOrEmpty(outcome.TimeOfDay)
                        && mapInfo.Contains(L("出生区 ", "start area ")) && mapInfo.Contains(L("矿物 ", "Ore "))
                        && mapInfo.Contains(L("装饰地表 ", "surface cover ")) && !mapInfo.Contains(L("已放坡口", "Ramp openings"));
                text.Append(", \"map\": ").Append(SelfTest.Quote(outcome != null ? outcome.MapFile : ""));
                text.Append(", \"render\": ").Append(SelfTest.Quote(outcome != null ? outcome.RenderFile : ""));
                text.Append("}");
            }
            text.Append("]}");
            return text.ToString();
        }

        /// <summary>Checks the master checkbox drives the density sliders.</summary>
        internal bool RandomToggleWorks()
        {
            _allRandom.Checked = true;
            var ok = true;
            for (var i = 0; i < _randoms.Length; ++i)
                ok &= _randoms[i].Checked && !_tracks[i].Enabled && !_numbers[i].Enabled;

            // Unchecking one child must clear that child only, and the master
            // follows without touching the others.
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

        /// <summary>Exercise the window's request path without launching a generator.</summary>
        internal bool SymmetryToggleWorks()
        {
            var preferred = _symmetry.GetPreferredSize(Size.Empty);
            var ok = _symmetry.Text == L("对称", "Symmetry")
                && _symmetry.Width >= preferred.Width && _symmetry.Height >= preferred.Height
                && _symmetry.Parent.ClientRectangle.Contains(_symmetry.Bounds)
                && _generator.Parent.ClientRectangle.Contains(_generator.Bounds)
                && !_symmetry.Bounds.IntersectsWith(_generator.Bounds)
                && !_symmetry.Enabled && !_symmetry.Checked;
            _generator.SelectedIndex = 1;
            ok &= _symmetry.Enabled && SymmetryArgumentsMatch(false);
            _symmetry.Checked = true;
            ok &= SymmetryArgumentsMatch(true);
            _allRandom.Checked = true;
            ok &= SymmetryArgumentsMatch(true);
            _generator.SelectedIndex = 0;
            ok &= !_symmetry.Enabled && CollectSettings().Symmetry && SymmetryArgumentsMatch(false);
            _generator.SelectedIndex = 1;
            _allRandom.Checked = false;
            ok &= _symmetry.Enabled && SymmetryArgumentsMatch(true);
            _symmetry.Checked = false;
            return ok && SymmetryArgumentsMatch(false);
        }

        private bool SymmetryArgumentsMatch(bool expected)
        {
            const uint seed = 42;
            var settings = CollectMapSettings().ForSeed(seed);
            var args = CliRunner.BuildArguments("qa", "map", seed, settings).Split(' ');
            var at = Array.IndexOf(args, "--symmetry");
            return settings.Symmetry == expected && (expected
                ? at >= 0 && at == Array.LastIndexOf(args, "--symmetry")
                    && (at + 1 == args.Length || args[at + 1].StartsWith("--", StringComparison.Ordinal))
                : at < 0);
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
            ClientSize = new Size(S(850), S(650));

            var root = new TableLayoutPanel
            {
                Dock = DockStyle.Fill,
                ColumnCount = 2,
                RowCount = 1
            };
            var leftWidth = S(CaptionWidth + ContentWidth + 8) + SystemInformation.VerticalScrollBarWidth;
            root.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, leftWidth));
            root.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
            root.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
            Controls.Add(root);

            BuildSettings(root);
            BuildPreview(root);
            ApplySettings();
            ApplyLanguage();

            RefreshGeneratorStatus();
            _generator.SelectedIndexChanged += (sender, e) => RefreshGeneratorStatus();
            _symmetry.CheckedChanged += (sender, e) => RefreshGeneratorStatus();
            UpdateDensityModes();
            UpdateSeedMode();
            WatchSettingsChanges();
        }

        private void RefreshGeneratorStatus()
        {
            if (_busy || _generator.SelectedIndex < 0)
                return;
            var useNewGenerator = _generator.SelectedIndex == 1;
            _symmetry.Enabled = useNewGenerator;
            var cli = Paths.GeneratorExecutable(useNewGenerator);
            _generate.Enabled = File.Exists(cli);
            if (!_generate.Enabled)
                SetStatus("找不到 " + Path.GetFileName(cli), Path.GetFileName(cli) + " not found");
            else if (useNewGenerator && _symmetry.Checked)
                SetStatus("双方随机镜像或中心对称，多方旋转对称", "Two sides use a random mirror or half-turn. More sides rotate.");
            else if (useNewGenerator)
                SetStatus("独立生成器 · 温和", "New generator · Temperate");
            else
                SetStatus("就绪", "Ready");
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
                Location = new Point(S(6), S(6)),
                Margin = Padding.Empty,
                Anchor = AnchorStyles.Top | AnchorStyles.Left
            };
            // Absolute, never AutoSize: the caption column keeps one width for
            // both languages, so the field column starts at the same x and
            // nothing shifts when the language changes.
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, S(CaptionWidth)));
            table.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            var scroll = new Panel { Dock = DockStyle.Fill, AutoScroll = true, Margin = Padding.Empty };
            scroll.Controls.Add(table);
            ((TableLayoutPanel)host).Controls.Add(scroll, 0, 0);
            _settingsTable = table;

            _generator = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Font = Font, Width = S(133) };
            SetComboItems(_generator, new[] { L("经典生成器", "Classic"), L("独立生成器", "New generator") });
            _symmetry = OptionCheckBox("对称", "Symmetry");
            var generatorRow = OptionRow(_generator, _symmetry, _generator.Width + S(8), _symmetry.Width);
            AddRow(table, "生成器", "Generator", generatorRow);

            _land = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Width = S(133) };
            SetComboItems(_land, _english ? LandNamesEn : LandNames);
            AddRow(table, "地形", "Terrain", _land);

            _theater = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Width = S(133) };
            SetComboItems(_theater, _english ? TheaterNamesEn : TheaterNames);
            AddRow(table, "地图类型", "Theater", _theater);

            _lighting = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Width = S(133) };
            SetComboItems(_lighting, _english ? LightingNamesEn : LightingNames);
            AddRow(table, "光照", "Lighting", _lighting);

            _width = MakeNumber(MinMapDimension, MapDimensionSumLimit - 1 - MinMapDimension, 80, 56);
            _height = MakeNumber(MinMapDimension, MapDimensionSumLimit - 1 - MinMapDimension, 120, 56);
            var extent = new Panel { Size = new Size(S(ContentWidth), S(23)), Margin = Padding.Empty };
            _width.Location = new Point(0, 0);
            extent.Controls.Add(_width);
            extent.Controls.Add(new Label
            {
                Text = "×", AutoSize = false, Location = new Point(S(58), S(2)),
                Size = new Size(S(16), S(20)), TextAlign = ContentAlignment.MiddleCenter
            });
            _height.Location = new Point(S(77), 0);
            extent.Controls.Add(_height);
            _randomSize = Loc(new CheckBox
            {
                AutoSize = true,
                Location = new Point(S(SliderWidth + NumberWidth + 6), S(3))
            }, "随机", "Rnd");
            _randomSize.CheckedChanged += (sender, e) => UpdateSizeMode();
            extent.Controls.Add(_randomSize);
            AddRow(table, "尺寸", "Size", extent);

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

            _tech = OptionCheckBox("科技建筑", "Tech buildings");
            _allRandom = OptionCheckBox("全部随机", "Randomize all");
            _allRandom.CheckedChanged += OnAllRandomChanged;

            _renderSize = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Font = Font, Width = S(102) };
            _renderSize.Items.AddRange(new[] { L("可视范围", "LocalSize"), L("全尺寸", "Full size") });
            _renderSize.SelectedIndex = 0;
            _frameMode = OptionCheckBox("框架模式", "Frame mode");
            _emphasizeOre = OptionCheckBox("强调矿石", "Emphasize ore");
            _markPlayers = OptionCheckBox("标记玩家位置", "Mark players");

            var leftOptionWidth = Math.Max(_renderSize.Width, Math.Max(_tech.Width, _emphasizeOre.Width)) + S(8);
            var rightOptionWidth = Math.Max(_allRandom.Width, Math.Max(_frameMode.Width, _markPlayers.Width));
            var settingsColumn = ((TableLayoutPanel)host).ColumnStyles[0];
            var optionWidth = Math.Max(generatorRow.Width, leftOptionWidth + rightOptionWidth);
            settingsColumn.Width = Math.Max(settingsColumn.Width, S(CaptionWidth + 8) + optionWidth +
                                                                  SystemInformation.VerticalScrollBarWidth);
            AddRow(table, "", "", OptionRow(_tech, _allRandom, leftOptionWidth, rightOptionWidth));
            AddRow(table, "渲染范围", "Render size", OptionRow(_renderSize, _frameMode, leftOptionWidth, rightOptionWidth));
            AddRow(table, "", "", OptionRow(_emphasizeOre, _markPlayers, leftOptionWidth, rightOptionWidth));

            AddRow(table, "地编目录", "Editor folder",
                   FolderRow(out _editorDirectory, "选择地编目录", "Choose the editor folder"));
            AddRow(table, "游戏目录", "Game folder",
                   FolderRow(out _gameDirectory, "选择游戏目录", "Choose the game folder"));
            AddRow(table, "输出", "Output",
                   FolderRow(out _output, "选择地图保存目录", "Choose the map folder"));

            var buttonMargin = new Padding(0, 0, S(6), 0);
            _generate = Loc(new Button
            {
                AutoSize = false, Size = new Size(S(70), S(25)), Margin = buttonMargin
            }, "生成", "Generate");
            _generate.Click += OnGenerate;
            _stop = Loc(new Button
            {
                AutoSize = false, Size = new Size(S(44), S(25)), Enabled = false, Margin = buttonMargin
            }, "停止", "Stop");
            _stop.Click += OnStop;

            var openWidth = S(ContentWidth) - _generate.Width - _stop.Width - 2 * buttonMargin.Horizontal;
            var openMap = Loc(new Button
            {
                AutoSize = false, Size = new Size(openWidth, S(25)), Margin = Padding.Empty
            }, "打开地图目录", "Open map folder");
            openMap.Click += OnOpenMap;

            var buttons = Flow();
            buttons.Controls.Add(_generate);
            buttons.Controls.Add(_stop);
            buttons.Controls.Add(openMap);
            AddRow(table, "", "", buttons);

            _output.Text = Paths.DefaultOutputDirectory();
        }

        /// <summary>Path field and its button on one fixed-height strip, so the
        /// button is centred with the field instead of hanging above it.</summary>
        private Control FolderRow(out TextBox field, string prompt, string promptEn)
        {
            var strip = new Panel { Size = new Size(S(ContentWidth), S(23)), Margin = Padding.Empty };
            var box = new TextBox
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
            browse.Click += (sender, e) => BrowseFolder(box, L(prompt, promptEn));
            field = box;
            strip.Controls.Add(box);
            strip.Controls.Add(browse);
            return strip;
        }

        private void BuildPreview(Control host)
        {
            var panel = new Panel { Dock = DockStyle.Fill, Padding = new Padding(S(2), S(6), S(6), 0) };
            ((TableLayoutPanel)host).Controls.Add(panel, 1, 0);

            const int firstMapInfoRow = 4;
            var previewRow = firstMapInfoRow + _mapInfoLines.Length;
            var table = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 1, RowCount = previewRow + 1 };
            table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
            // Absolute: the title row holds the combo box, and an auto-sized row
            // measures shorter than the control, which clips its bottom border.
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, S(34)));  // title
            table.RowStyles.Add(new RowStyle(SizeType.AutoSize));        // progress
            table.RowStyles.Add(new RowStyle(SizeType.AutoSize));        // status
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, S(92))); // batch list, fixed
            for (var i = 0; i < _mapInfoLines.Length; ++i)
                table.RowStyles.Add(new RowStyle(SizeType.AutoSize));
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
                ShowItemToolTips = true,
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

            for (var i = 0; i < _mapInfoLines.Length; ++i)
            {
                var line = new Label
                {
                    // Allow a long translated line to wrap on narrow windows.
                    // The percent-width column supplies the wrapping width.
                    AutoSize = true,
                    MinimumSize = new Size(0, S(18)),
                    Dock = DockStyle.Fill,
                    Margin = Padding.Empty,
                    TextAlign = ContentAlignment.MiddleLeft
                };
                _mapInfoLines[i] = line;
                table.Controls.Add(line, 0, firstMapInfoRow + i);
            }

            _preview = new PictureBox
            {
                Dock = DockStyle.Fill,
                SizeMode = PictureBoxSizeMode.Zoom,
                BorderStyle = BorderStyle.FixedSingle,
                BackColor = SystemColors.Window,
                Margin = new Padding(0, S(2), 0, S(6))
            };
            table.Controls.Add(_preview, 0, previewRow);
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

        private CheckBox OptionCheckBox(string zh, string en)
        {
            var box = new CheckBox { Font = Font, Text = zh };
            var chinese = box.GetPreferredSize(Size.Empty);
            box.Text = en;
            var english = box.GetPreferredSize(Size.Empty);
            box.Size = new Size(Math.Max(chinese.Width, english.Width), Math.Max(chinese.Height, english.Height));
            return Loc(box, zh, en);
        }

        private static Control OptionRow(Control left, Control right, int leftWidth, int rightWidth)
        {
            var height = Math.Max(left.Height, right.Height);
            var row = new Panel { Size = new Size(leftWidth + rightWidth, height) };
            left.Location = new Point(0, (height - left.Height) / 2);
            right.Location = new Point(leftWidth, (height - right.Height) / 2);
            row.Controls.Add(left);
            row.Controls.Add(right);
            return row;
        }

        private void AddRow(TableLayoutPanel table, string caption, string captionEn, Control content)
        {
            var row = table.RowCount++;
            // Use one grid height unless the system font needs a taller control.
            var height = content.AutoSize ? content.PreferredSize.Height : content.Height;
            table.RowStyles.Add(new RowStyle(SizeType.Absolute, Math.Max(S(30), height + S(2))));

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

        private void UpdateSizeMode()
        {
            _width.Enabled = _height.Enabled = !_randomSize.Checked;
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

        private void BrowseFolder(TextBox box, string prompt)
        {
            try
            {
                var selected = FolderPicker.Show(Handle, prompt, box.Text.Trim());
                if (selected != null)
                {
                    box.Text = selected;
                    SaveSettings();
                }
            }
            catch (COMException error)
            {
                MessageBox.Show(this, error.Message, L("无法打开文件夹选择器", "Cannot open the folder picker"),
                                MessageBoxButtons.OK, MessageBoxIcon.Error);
            }
        }

        private void OnOpenMap(object sender, EventArgs e)
        {
            var outcome = SelectedOutcome();
            try
            {
                if (outcome != null && File.Exists(outcome.MapFile))
                {
                    System.Diagnostics.Process.Start("explorer.exe", "/select,\"" + outcome.MapFile + "\"");
                    return;
                }

                var directory = _output.Text.Trim();
                if (directory.Length == 0)
                    return;
                Directory.CreateDirectory(directory);
                System.Diagnostics.Process.Start(directory);
            }
            catch (Exception)
            {
            }
        }

        // ---------------------------------------------------------------
        // generation
        // ---------------------------------------------------------------
        private MapSettings CollectMapSettings()
        {
            var useNewGenerator = _generator.SelectedIndex == 1;
            var settings = new MapSettings
            {
                UseNewGenerator = useNewGenerator,
                Symmetry = useNewGenerator && _symmetry.Checked,
                EditorDirectory = _editorDirectory.Text.Trim(),
                GameDirectory = _gameDirectory.Text.Trim(),
                FullMap = _renderSize.SelectedIndex == 1,
                EmphasizeOre = _emphasizeOre.Checked,
                MarkPlayers = _markPlayers.Checked,
                FrameMode = _frameMode.Checked,
                RenderFormat = _settings.RenderFormat,
                Land = LandValues[Math.Max(0, _land.SelectedIndex)],
                Theater = TheaterValues[Math.Max(0, _theater.SelectedIndex)],
                TimeOfDay = LightingValues[Math.Max(0, _lighting.SelectedIndex)],
                Width = (int)_width.Value,
                Height = (int)_height.Value,
                RandomSize = _randomSize.Checked,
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
                Connectivity = (int)_numbers[7].Value,
                SurfaceDensity = (int)_numbers[8].Value,
                Wetness = (int)_numbers[9].Value,
                TerrainWave = (int)_numbers[10].Value
            };
            for (var i = 0; i < _randoms.Length; ++i)
                settings.DensityRandom[i] = _randoms[i].Checked;
            return settings;
        }

        private void OnGenerate(object sender, EventArgs e)
        {
            if (_busy)
                return;

            var settings = CollectMapSettings();
            if (!settings.RandomSize && settings.Width + settings.Height >= MapDimensionSumLimit)
            {
                MessageBox.Show(this,
                                L("宽度和高度之和必须小于 512 格，请调小地图尺寸。",
                                  "Width and height must add up to less than 512 cells. Reduce the map size."),
                                L("参数无效", "Invalid settings"),
                                MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return;
            }
            var executable = Paths.GeneratorExecutable(settings.UseNewGenerator);
            if (!File.Exists(executable))
            {
                MessageBox.Show(this, L("找不到 ", "Cannot find ") + executable,
                                L("参数无效", "Invalid settings"),
                                MessageBoxButtons.OK, MessageBoxIcon.Error);
                return;
            }

            if (!Directory.Exists(settings.EditorDirectory) || !Directory.Exists(settings.GameDirectory))
            {
                MessageBox.Show(this, L("请选择有效的地编目录和游戏目录。", "Choose valid editor and game folders."),
                                L("参数无效", "Invalid settings"), MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return;
            }
            settings.EditorDirectory = Path.GetFullPath(settings.EditorDirectory);
            settings.GameDirectory = Path.GetFullPath(settings.GameDirectory);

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
            try
            {
                root = Path.GetFullPath(root);
                var timestamp = DateTime.Now.ToString("yyyyMMdd-HHmmss", CultureInfo.InvariantCulture);
                var runFolder = Path.Combine(root, timestamp);
                for (var suffix = 2; Directory.Exists(runFolder) || File.Exists(runFolder); ++suffix)
                    runFolder = Path.Combine(root, timestamp + "-" + suffix.ToString("00", CultureInfo.InvariantCulture));
                Directory.CreateDirectory(runFolder);
                _batchFolder = runFolder;
            }
            catch (Exception error)
            {
                MessageBox.Show(this, L("无法创建输出目录：", "Cannot create the output folder: ") + error.Message,
                                L("参数无效", "Invalid settings"),
                                MessageBoxButtons.OK, MessageBoxIcon.Error);
                return;
            }
            _output.Text = root;
            SaveSettings();

            _list.Items.Clear();
            _lastSettings = settings;
            _rowSettings = new MapSettings[seeds.Count];
            _outcomes = new MapOutcome[seeds.Count];
            _rowStates = new int[seeds.Count];
            // Nothing is selected yet, so the parameter line stays empty until a
            // row of this batch is clicked.
            UpdateMapInfo(null);
            _total = seeds.Count;
            _percents = new int[_total];
            _mapNames = new string[_total];
            _seedValues = seeds.ToArray();
            for (var i = 0; i < _total; ++i)
            {
                var item = new ListViewItem(_seedValues[i].ToString(CultureInfo.InvariantCulture));
                item.SubItems.Add(L("排队", "Queued"));
                item.SubItems.Add("—");
                item.SubItems.Add("");
                _list.Items.Add(item);
                _mapNames[i] = (i + 1).ToString("0000", CultureInfo.InvariantCulture) + "-seed-" +
                    _seedValues[i].ToString(CultureInfo.InvariantCulture);
            }

            _progress.Value = 0;
            SetStatus("准备生成…", "Preparing...");
            _busy = true;
            _cancel = new CancellationTokenSource();
            _generate.Enabled = false;
            _generator.Enabled = _symmetry.Enabled = false;
            _stop.Enabled = true;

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
            while (!token.IsCancellationRequested)
            {
                int index;
                if (!queue.TryDequeue(out index))
                    return;

                var item = index;
                RunOnUi(() =>
                {
                    if (item < _rowStates.Length)
                        _rowStates[item] = 1;
                    if (item < _list.Items.Count)
                        _list.Items[item].SubItems[1].Text = L("生成中", "Running");
                });

                var text = new System.Text.StringBuilder();
                var outcome = CliRunner.Run(_batchFolder, _mapNames[item], _seedValues[item], settings,
                    percent => RunOnUi(() => OnProgress(item, percent)), text, token);
                if (token.IsCancellationRequested)
                {
                    outcome.Succeeded = false;
                    outcome.Status = "已停止";
                    outcome.Detail = "已停止";
                }

                try
                {
                    File.WriteAllText(Path.Combine(outcome.Folder, _mapNames[item] + ".log"), text.ToString());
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
            RenderRow(index, outcome);

            var took = FormatTime(outcome.Milliseconds);
            _percents[index] = 100;
            var done = 0;
            var failed = 0;
            var fallback = 0;
            for (var i = 0; i < _rowStates.Length; ++i)
            {
                if (_rowStates[i] != 2)
                    continue;
                ++done;
                if (_outcomes[i] == null || !_outcomes[i].Succeeded)
                    ++failed;
                else if (_settings.ShowDetailedWarnings && _outcomes[i].FallbackMode.Length > 0)
                    ++fallback;
            }
            if (outcome.Succeeded)
            {
                SetStatus("已完成 " + done + " / " + _total + " · " + took
                          + (failed > 0 ? " · 未完成 " + failed : "") + (fallback > 0 ? " · 保底 " + fallback : ""),
                          "Done " + done + " / " + _total + " · " + took
                          + (failed > 0 ? " · " + failed + " incomplete" : "")
                          + (fallback > 0 ? " · " + fallback + " fallback" : ""));
            }
            else
            {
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

            var showWarnings = _settings.ShowDetailedWarnings;
            var stopped = outcome.Status == "已停止";
            var fallback = showWarnings && outcome.FallbackMode.Length > 0 ? FallbackDescription(outcome) : "";
            var shoreWarnings = showWarnings ? outcome.ShoreWarnings.Count : 0;
            var cliffWarnings = showWarnings ? outcome.CliffWarnings.Count : 0;
            var otherWarnings = showWarnings ? outcome.OtherQualityWarnings.Count : 0;
            var terrainWarnings = shoreWarnings + cliffWarnings + otherWarnings;

            var tooltip = showWarnings || !outcome.Succeeded ? outcome.Detail : "";
            if (fallback.Length > 0)
                tooltip = fallback + (tooltip.Length > 0 ? "\n" + tooltip : "");
            if (shoreWarnings > 0)
                tooltip = (tooltip.Length > 0 ? tooltip + "\n" : "") + string.Join("\n", outcome.ShoreWarnings);
            if (cliffWarnings > 0)
                tooltip = (tooltip.Length > 0 ? tooltip + "\n" : "") + string.Join("\n", outcome.CliffWarnings);
            if (otherWarnings > 0)
                tooltip = (tooltip.Length > 0 ? tooltip + "\n" : "") + string.Join("\n", outcome.OtherQualityWarnings);
            item.ToolTipText = tooltip;

            item.SubItems[1].Text = outcome.Succeeded
                ? (fallback.Length > 0 ? L("保底完成", "Fallback") : terrainWarnings > 0 ? L("有警告", "Warning") : L("完成", "Done"))
                : stopped ? L("已停止", "Stopped")
                : L("失败", "Failed") + " · " + ShortReason(outcome);
            item.SubItems[2].Text = FormatTime(outcome.Milliseconds);
            var result = item.SubItems[3];
            result.Text = outcome.Succeeded ? L("已保存", "Saved") : outcome.Detail;
            if (outcome.Succeeded && showWarnings)
            {
                if (fallback.Length > 0)
                    result.Text = fallback + (outcome.RenderFile.Length == 0 ? L(" · 无预览", " · no preview") : "");
                else if (outcome.HardErrors > 0)
                    result.Text += L(" · 硬错误 ", " · hard errors ") + outcome.HardErrors;
                else if (outcome.RenderFile.Length == 0)
                    result.Text = L("地图已保存，渲染失败", "Map saved, render failed");
                if (shoreWarnings > 0)
                    result.Text += outcome.ShoreRepeatSlot > 0
                        ? " · SH" + outcome.ShoreRepeatSlot + " ×" + outcome.ShoreRepeatLength
                        : L(" · 水岸警告 ", " · shore warnings ") + shoreWarnings;
                if (cliffWarnings > 0)
                    result.Text += L(" · 悬崖警告 ", " · cliff warnings ") + cliffWarnings;
                if (otherWarnings > 0)
                    result.Text += L(" · 其他地形警告 ", " · other terrain warnings ") + otherWarnings;
            }
            if (outcome.Succeeded && outcome.Settings != null && outcome.Settings.UseNewGenerator
                && outcome.Settings.Symmetry && outcome.SymmetryTransform.Length > 0)
            {
                var mode = outcome.SymmetryTransform;
                var symmetry = mode == "rotate" ? outcome.SymmetryOrder + L(" 方旋转对称", "-fold rotation")
                    : mode == "center" ? L("中心对称", "Half-turn")
                    : mode.StartsWith("mirror-", StringComparison.Ordinal) ? L("轴对称", "Mirror")
                    : L("对称", "Symmetry");
                result.Text += " · " + symmetry;
                item.ToolTipText = item.ToolTipText.Length == 0 ? symmetry : symmetry + "\n" + item.ToolTipText;
            }
            item.ForeColor = outcome.Succeeded
                ? (fallback.Length > 0 || terrainWarnings > 0 ? Color.SaddleBrown : Color.ForestGreen)
                : stopped ? SystemColors.GrayText : Color.Firebrick;
        }

        private string FallbackDescription(MapOutcome outcome)
        {
            string plan;
            switch (outcome.FallbackMode)
            {
                case "alternate-water":
                    plan = L("已换水系并保存", "Saved with a different water layout");
                    break;
                case "optional-highway":
                    plan = L("已放宽主公路要求并保存", "Saved with an optional core highway");
                    break;
                case "smaller-starting-area":
                    plan = L("已缩小出生区并保存", "Saved with smaller starting areas");
                    break;
                case "flat":
                    plan = L("已保存平地保底图", "Saved a flat fallback map");
                    if (outcome.FallbackStartArea == 0 && outcome.Settings.Players > 0)
                        plan += L("，保留出生点", " with player waypoints");
                    else if (outcome.FallbackStartArea.HasValue && outcome.FallbackStartArea.Value < outcome.Settings.StartingArea)
                        plan += L("，出生区 ", " with start area ") + outcome.FallbackStartArea.Value + L(" 格", " cells");
                    break;
                default:
                    plan = L("已保存保底图", "Saved a fallback map");
                    break;
            }
            return outcome.FallbackReason.Length > 0 ? plan + " · " + outcome.FallbackReason : plan;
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
            _generator.Enabled = true;
            _symmetry.Enabled = _generator.SelectedIndex == 1;
            _stop.Enabled = false;
            _progress.Value = _progress.Maximum;
            if (_cancel != null && _cancel.IsCancellationRequested)
                SetStatus("已停止", "Stopped");
            else
            {
                var showWarnings = _settings.ShowDetailedWarnings;
                var saved = 0;
                var fallback = 0;
                foreach (var outcome in _outcomes)
                    if (outcome != null && outcome.Succeeded)
                    {
                        ++saved;
                        if (showWarnings && outcome.FallbackMode.Length > 0) ++fallback;
                    }
                var failed = _total - saved;
                SetStatus("已保存 " + saved + " / " + _total + (showWarnings ? " · 保底 " + fallback : "") + " · 失败 " + failed,
                          "Saved " + saved + " / " + _total + (showWarnings ? " · " + fallback + " fallback" : "") + " · " + failed + " failed");
            }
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
            if (index < 0 || index >= _mapNames.Length)
                return null;
            if (_outcomes[index] != null)
                return _outcomes[index];
            var stem = Path.Combine(_batchFolder, _mapNames[index]);
            var render = _lastSettings.PreviewPath(stem);
            var map = stem + ".yrm";
            return new MapOutcome
            {
                Seed = _seedValues[index],
                Folder = _batchFolder,
                // The densities this particular map was generated with, not the
                // ones still sitting in the panel.
                Settings = index < _rowSettings.Length && _rowSettings[index] != null
                    ? _rowSettings[index]
                    : _lastSettings,
                RenderFile = File.Exists(render) ? render : "",
                MapFile = File.Exists(map) ? map : ""
            };
        }

        /// <summary>Three short lines of the values a map was generated with.</summary>
        private void UpdateMapInfo(MapOutcome outcome)
        {
            var settings = outcome?.Settings;
            if (settings == null)
            {
                foreach (var line in _mapInfoLines)
                    line.Text = "";
                return;
            }
            var dimensions = settings.RandomSize ? L("随机尺寸", "Random size") : settings.Width + "×" + settings.Height;
            if (outcome.MapWidth > 0 && outcome.MapHeight > 0)
                dimensions = outcome.MapWidth + "×" + outcome.MapHeight;
            var land = L("内陆", "Inland");
            var at = Array.IndexOf(LandValues, settings.Land);
            if (settings.UseNewGenerator && !string.IsNullOrEmpty(outcome.Terrain))
            {
                var actual = Array.IndexOf(LandValues, outcome.Terrain);
                if (actual >= 0)
                    at = actual;
            }
            if (at >= 0 && at < LandNames.Length)
                land = (_english ? LandNamesEn : LandNames)[at];
            // The standalone renderer uses temperate assets even when an
            // older saved configuration still names another theater.
            var theaterId = settings.UseNewGenerator ? "temperate" : settings.Theater;
            var theater = (_english ? TheaterNamesEn : TheaterNames)[Math.Max(0, Array.IndexOf(TheaterValues, theaterId))];
            var timeOfDay = string.IsNullOrEmpty(outcome.TimeOfDay) ? settings.TimeOfDay : outcome.TimeOfDay;
            var lighting = (_english ? LightingNamesEn : LightingNames)[Math.Max(0, Array.IndexOf(LightingValues, timeOfDay))];
            _mapInfoLines[0].Text = L("种子 ", "Seed ") + outcome.Seed + " · "
                + theater + " " + land + " " + dimensions
                + " · " + lighting
                + " · " + settings.Players + L(" 人", " players")
                + L(" · 出生区 ", " · start area ") + settings.StartingArea;
            _mapInfoLines[1].Text = L("矿物 ", "Ore ") + settings.Ore
                + L(" · 斜坡 ", " · slopes ") + settings.Slopes
                + L(" · 植被 ", " · vegetation ") + settings.Vegetation
                + L(" · 小路 ", " · roads ") + settings.Roads
                + L(" · 水 ", " · water ") + settings.Water
                + L(" · 科技 ", " · tech ") + (settings.Tech ? L("是", "yes") : L("否", "no"));
            _mapInfoLines[2].Text = L("公路 ", "Highways ") + settings.Highways
                + L(" · 悬崖 ", " · cliffs ") + settings.Cliffs
                + L(" · 连通 ", " · connectivity ") + settings.Connectivity
                + L(" · 装饰地表 ", " · surface cover ") + settings.SurfaceDensity
                + L(" · 湿润度 ", " · wetness ") + settings.Wetness
                + L(" · 地形波动 ", " · terrain wave ") + settings.TerrainWave;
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
            UpdateMapInfo(outcome);
            if (_preview.Image != null)
            {
                var old = _preview.Image;
                _preview.Image = null;
                old.Dispose();
            }
            if (outcome == null)
                return;

            var path = outcome.RenderFile;
            if (!File.Exists(path))
            {
                if (_settings.ShowDetailedWarnings && outcome.Succeeded)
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
                if (_settings.ShowDetailedWarnings && outcome.Succeeded)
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
                var working = Screen.FromControl(this).WorkingArea;
                var maxHeight = working.Height - (Height - ClientSize.Height) - S(16);
                var needed = Math.Min(maxHeight, _settingsTable.PreferredSize.Height + S(12));
                if (needed > S(120) && needed != ClientSize.Height)
                {
                    ClientSize = new Size(ClientSize.Width, needed);
                    if (Bottom > working.Bottom)
                        Top = Math.Max(working.Top, working.Bottom - Height);
                }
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
