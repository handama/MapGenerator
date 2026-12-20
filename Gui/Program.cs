using System;
using System.Globalization;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;
using System.Windows.Forms;

namespace MapGeneratorGui
{
    internal static class Program
    {
        [STAThread]
        private static int Main(string[] args)
        {
            // The window scales itself from the desktop DPI, so the process has
            // to be DPI aware before anything is created; otherwise Windows
            // bitmap-stretches the window and the text goes blurry.
            DpiAwareness.Enable();
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);

            // Headless check used by the build: generate one map through the CLI
            // without opening a window, then write selftest.json. The window never
            // calls this; it exists so a packaged build can be verified.
            if (args.Length > 0 && (args[0] == "--selftest" || args[0] == "--selftest-new"))
            {
                var folder = args.Length > 1 ? args[1] : Path.Combine(Path.GetTempPath(), "rmg_gui_selftest");
                var settings = GuiSettings.Load(GuiSettings.DefaultPath);
                return SelfTest.Run(Path.GetFullPath(folder), args.Length > 2 ? args[2] : settings.EditorDirectory,
                                    args.Length > 3 ? args[3] : settings.GameDirectory, settings.RenderFormat,
                                    args[0] == "--selftest-new");
            }

            // Layout diagnostics: build the window, lay it out and write the
            // numbers that decide the sizes. Used to check DPI handling.
            if (args.Length > 0 && args[0] == "--ui-report")
            {
                // Layout checks must not read or rewrite the user's INI.
                MainForm.ConfigEnabled = false;
                using (var form = new MainForm())
                {
                    form.Show();
                    Application.DoEvents();
                    var screen = Screen.FromControl(form);
                    var report = new StringBuilder();
                    report.Append("{\n");
                    report.Append("  \"scale\": ").Append(form.ScaleFactor.ToString("0.##", CultureInfo.InvariantCulture)).Append(",\n");
                    report.Append("  \"client\": \"").Append(form.ClientSize.Width).Append('x').Append(form.ClientSize.Height).Append("\",\n");
                    report.Append("  \"size\": \"").Append(form.Width).Append('x').Append(form.Height).Append("\",\n");
                    report.Append("  \"working\": \"").Append(screen.WorkingArea.Width).Append('x').Append(screen.WorkingArea.Height).Append("\",\n");
                    report.Append("  \"font\": \"").Append(form.Font.Name).Append(' ').Append(form.Font.SizeInPoints.ToString("0.##", CultureInfo.InvariantCulture)).Append("pt\",\n");
                    report.Append("  \"leftColumn\": ").Append(form.LeftPanelWidth).Append(",\n");
                    report.Append("  \"table\": \"").Append(form.LeftTableSize.Width).Append('x').Append(form.LeftTableSize.Height).Append("\",\n");
                    report.Append("  \"tableFits\": ").Append(form.SettingsFit ? "true" : "false").Append(",\n");
                    report.Append("  \"columns\": \"").Append(form.ColumnWidths).Append("\",\n");
                    report.Append("  \"rows\": \"").Append(form.RowHeights).Append("\",\n");
                    report.Append("  \"settingsHeight\": ").Append(form.LeftTableSize.Height).Append(",\n");
                    report.Append("  \"footerHeight\": 0,\n");
                    report.Append("  \"language\": \"").Append(form.Language).Append("\",\n");
                    report.Append("  \"languageCombo\": \"").Append(form.LanguageCombo).Append("\",\n");
                    report.Append("  \"languageLayout\": \"").Append(form.LanguageLayout).Append("\",\n");
                    report.Append("  \"randomToggle\": ").Append(form.RandomToggleWorks() ? "true" : "false").Append(",\n");
                    report.Append("  \"symmetryToggle\": ").Append(form.SymmetryToggleWorks() ? "true" : "false").Append("\n");
                    report.Append("}\n");
                    form.Hide();
                    File.WriteAllText(args.Length > 1 ? args[1] : Path.Combine(Path.GetTempPath(), "rmg_ui_report.json"),
                                      report.ToString(), new UTF8Encoding(false));
                }
                return 0;
            }

            Application.Run(new MainForm());
            return 0;
        }
    }

    internal static class DpiAwareness
    {
        [DllImport("user32.dll")]
        private static extern bool SetProcessDpiAwarenessContext(IntPtr value);

        [DllImport("shcore.dll")]
        private static extern int SetProcessDpiAwareness(int value);

        [DllImport("user32.dll")]
        private static extern bool SetProcessDPIAware();

        public static void Enable()
        {
            // Per monitor v2 (Windows 10 1703+), then per monitor (8.1), then the
            // plain system DPI call that also exists on Windows 7.
            try
            {
                if (SetProcessDpiAwarenessContext(new IntPtr(-4)))
                    return;
            }
            catch (EntryPointNotFoundException)
            {
            }
            catch (DllNotFoundException)
            {
            }
            try
            {
                if (SetProcessDpiAwareness(2) == 0)
                    return;
            }
            catch (EntryPointNotFoundException)
            {
            }
            catch (DllNotFoundException)
            {
            }
            try
            {
                SetProcessDPIAware();
            }
            catch (EntryPointNotFoundException)
            {
            }
            catch (DllNotFoundException)
            {
            }
        }
    }

    internal static class SelfTest
    {
        public static int Run(string folder, string editorDirectory, string gameDirectory, string renderFormat,
                              bool useNewGenerator)
        {
            // The self test places its own outputs; it must not touch the INI.
            MainForm.ConfigEnabled = false;
            var settings = new MapSettings
            {
                UseNewGenerator = useNewGenerator,
                EditorDirectory = editorDirectory,
                GameDirectory = gameDirectory,
                RenderFormat = renderFormat,
                Players = 2,
                Cliffs = 50,
                Connectivity = 70,
                Vegetation = 35,
                Ore = 40,
                Slopes = 60,
                Roads = 20
            };
            if (useNewGenerator)
            {
                settings.Width = 200;
                settings.Height = 200;
                settings.Cliffs = 100;
                settings.Highways = 80;
                settings.Land = "archipelago";
                settings.Theater = "snow";
                settings.FullMap = true;
            }
            const int seed = 1689300408;
            var log = new StringBuilder();
            var outcome = CliRunner.Run(folder, "0001-seed-" + seed, seed, settings, null, log,
                                        System.Threading.CancellationToken.None);
            var report = new StringBuilder();
            report.Append("{\n");
            report.Append("  \"cli\": ").Append(Quote(Paths.GeneratorExecutable(useNewGenerator))).Append(",\n");
            report.Append("  \"editor\": ").Append(Quote(editorDirectory)).Append(",\n");
            report.Append("  \"game\": ").Append(Quote(gameDirectory)).Append(",\n");
            report.Append("  \"seed\": ").Append(seed).Append(",\n");
            report.Append("  \"ok\": ").Append(outcome.Succeeded ? "true" : "false").Append(",\n");
            report.Append("  \"status\": ").Append(Quote(outcome.Status)).Append(",\n");
            report.Append("  \"detail\": ").Append(Quote(outcome.Detail)).Append(",\n");
            report.Append("  \"map\": ").Append(Quote(outcome.MapFile ?? "")).Append(",\n");
            report.Append("  \"render\": ").Append(Quote(outcome.RenderFile)).Append(",\n");
            report.Append("  \"ms\": ").Append(outcome.Milliseconds).Append(",\n");
            report.Append("  \"log\": ").Append(Quote(log.ToString())).Append(",\n");

            // Drive the window once, so the batch table and the parameter line
            // are part of the self test too.
            var window = "{\"ran\": false}";
            var windowPassed = false;
            if (Directory.Exists(editorDirectory) && Directory.Exists(gameDirectory))
                using (var form = new MainForm())
                {
                    form.Show();
                    Application.DoEvents();
                    window = form.SelfTestBatch(Path.Combine(folder, "window"), settings, out windowPassed);
                    form.Close();
                }
            report.Append("  \"window\": ").Append(window).Append("\n");
            report.Append("}\n");
            Directory.CreateDirectory(folder);
            File.WriteAllText(Path.Combine(folder, "selftest.json"), report.ToString(), new UTF8Encoding(false));
            // Same log the window writes per map: progress records are dropped.
            File.WriteAllText(Path.Combine(folder, "generate.log"), log.ToString(), new UTF8Encoding(false));
            return outcome.Succeeded && File.Exists(outcome.RenderFile)
                && (!useNewGenerator || (windowPassed && outcome.RampCount > 0)) ? 0 : 1;
        }

        internal static string Quote(string text)
        {
            var builder = new StringBuilder("\"");
            foreach (var c in text ?? string.Empty)
            {
                switch (c)
                {
                    case '"': builder.Append("\\\""); break;
                    case '\\': builder.Append("\\\\"); break;
                    case '\n': builder.Append("\\n"); break;
                    case '\r': builder.Append("\\r"); break;
                    case '\t': builder.Append("\\t"); break;
                    default:
                        if (c < ' ') builder.Append(' ');
                        else builder.Append(c);
                        break;
                }
            }
            return builder.Append('"').ToString();
        }
    }
}
