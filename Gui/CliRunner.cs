using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Text;
using System.Threading;

namespace MapGeneratorGui
{
    /// <summary>The controls the window collects, in the CLI's vocabulary.</summary>
    internal sealed class MapSettings
    {
        public const string RandomChoice = "random";
        public const int DefaultTerrainWave = 50;
        public const int DefaultStartingArea = 800;

        // Fifteen equal outcomes give inland 60% and each island type 2/15.
        private static readonly string[] RandomLandChoices =
        {
            "inland", "inland", "inland", "inland", "inland", "inland", "inland", "inland", "inland",
            "archipelago", "archipelago", "continent", "continent", "team-continent", "team-continent"
        };

        /// <summary>Densities the window rolls per map instead of using the value.</summary>
        public readonly bool[] DensityRandom = new bool[GuiSettings.DensityCount];

        private bool AnyRandomDensity
        {
            get
            {
                foreach (var random in DensityRandom)
                {
                    if (random)
                        return true;
                }
                return false;
            }
        }

        public MapSettings ForSeed(uint seed)
        {
            var randomLand = Land == RandomChoice;
            var randomTheater = Theater == RandomChoice;
            var randomDensity = AnyRandomDensity;
            if (!randomLand && !randomTheater && !randomDensity)
                return this;

            var copy = new MapSettings
            {
                UseNewGenerator = UseNewGenerator,
                Symmetry = Symmetry,
                Land = Land,
                Theater = Theater,
                TimeOfDay = TimeOfDay,
                Width = Width,
                Height = Height,
                RandomSize = RandomSize,
                Water = Water,
                Cliffs = Cliffs,
                Connectivity = Connectivity,
                Vegetation = Vegetation,
                Ore = Ore,
                Slopes = Slopes,
                Roads = Roads,
                Highways = Highways,
                SurfaceDensity = SurfaceDensity,
                Wetness = Wetness,
                TerrainWave = TerrainWave,
                Tech = Tech,
                Players = Players,
                StartingArea = StartingArea,
                FullMap = FullMap,
                EmphasizeOre = EmphasizeOre,
                MarkPlayers = MarkPlayers,
                FrameMode = FrameMode,
                RenderFormat = RenderFormat,
                EditorDirectory = EditorDirectory,
                GameDirectory = GameDirectory
            };
            Array.Copy(DensityRandom, copy.DensityRandom, DensityRandom.Length);
            // Seed each dropdown separately from the density rolls.
            if (randomLand)
            {
                var landRng = new Random(unchecked((int)(seed ^ 0x6C616E64u)));
                copy.Land = RandomLandChoices[landRng.Next(RandomLandChoices.Length)];
            }
            if (randomTheater)
            {
                var theaterRng = new Random(unchecked((int)(seed ^ 0x74686561u)));
                copy.Theater = theaterRng.Next(2) == 0 ? "temperate" : "snow";
            }
            if (!randomDensity)
                return copy;

            var values = new[] { copy.Ore, copy.Slopes, copy.Vegetation, copy.Roads,
                                 copy.Water, copy.Highways, copy.Cliffs, copy.Connectivity,
                                 copy.SurfaceDensity, copy.Wetness, copy.TerrainWave };
            var rng = new Random(unchecked((int)seed));
            for (var i = 0; i < values.Length; ++i)
            {
                int rolled = rng.Next(0, 101);
                if (DensityRandom[i])
                    values[i] = rolled;
            }
            copy.Ore = values[0];
            copy.Slopes = values[1];
            copy.Vegetation = values[2];
            copy.Roads = values[3];
            copy.Water = values[4];
            copy.Highways = values[5];
            copy.Cliffs = values[6];
            copy.Connectivity = values[7];
            copy.SurfaceDensity = values[8];
            copy.Wetness = values[9];
            copy.TerrainWave = values[10];
            return copy;
        }

        public bool UseNewGenerator;
        public bool Symmetry;
        public string Land = "inland";
        public string Theater = "temperate";
        public string TimeOfDay = RandomChoice;
        public int Width = 80;
        public int Height = 120;
        public bool RandomSize;
        public int Water = 31;
        public int Cliffs = 100;
        public int Connectivity = 100;
        public int Vegetation = 37;
        public int Ore;
        public int Slopes = 83;
        public int Roads = 100;
        public int Highways;
        public int SurfaceDensity = 50;
        public int Wetness = 50;
        public int TerrainWave = DefaultTerrainWave;
        public bool Tech;
        public int Players = 4;
        public int StartingArea = DefaultStartingArea;
        public bool FullMap;
        public bool EmphasizeOre;
        public bool MarkPlayers;
        public bool FrameMode;
        public string RenderFormat = "jpg";
        public string EditorDirectory = "";
        public string GameDirectory = "";

        public string PreviewPath(string stem)
        {
            return stem + "." + RenderFormat;
        }
    }

    internal sealed class MapOutcome
    {
        public uint Seed;
        public MapSettings Settings;
        public string Folder = "";
        public string MapFile = "";
        /// <summary>The isometric picture of the map, empty when it was not drawn.</summary>
        public string RenderFile = "";
        public bool Succeeded;
        public string Status = "失败";
        public string Detail = "";
        public readonly List<string> ShoreWarnings = new List<string>();
        public readonly List<string> CliffWarnings = new List<string>();
        public readonly List<string> OtherQualityWarnings = new List<string>();
        public int ShoreRepeatSlot, ShoreRepeatLength;
        public string FallbackMode = "";
        public string FallbackReason = "";
        public int? FallbackStartArea;
        public int? ExitCode;
        public long Milliseconds;
        public int HardErrors;
        public int RampCount = -1;
        public string SymmetryTransform = "";
        public int SymmetryOrder;
        public string Terrain = "";
        public string TimeOfDay = "";
        public int MapWidth, MapHeight;
    }

    internal static class Paths
    {
        public static string ExeDirectory
        {
            get { return AppDomain.CurrentDomain.BaseDirectory; }
        }

        public static string CliExecutable
        {
            get { return Path.Combine(ExeDirectory, "MapGeneratorCli.exe"); }
        }

        public static string GeneratorExecutable(bool useNewGenerator)
        {
            if (!useNewGenerator)
                return CliExecutable;
            var packaged = Path.Combine(ExeDirectory, "NewGeneratorCli.exe");
            return File.Exists(packaged) ? packaged
                : Path.Combine(ExeDirectory, "NewGenerator", "Win32", "Release", "NewGeneratorCli.exe");
        }

        public static string DefaultOutputDirectory()
        {
            return Path.Combine(ExeDirectory, "Maps");
        }
    }

    /// <summary>
    /// Runs one map through the selected CLI and reads the shared line protocol.
    /// </summary>
    internal static class CliRunner
    {
        public static string BuildArguments(string folder, string stem, uint seed, MapSettings settings)
        {
            var args = new StringBuilder();
            args.Append("--out ").Append(QuotePath(folder)).Append(" --label ").Append(QuotePath(stem));
            args.Append(" --user-seed ").Append(seed);
            if (settings.RandomSize)
                args.Append(" --random-size");
            else
            {
                args.Append(" --width ").Append(settings.Width);
                args.Append(" --height ").Append(settings.Height);
            }
            args.Append(" --land ").Append(settings.Land);
            args.Append(" --theater ").Append(settings.Theater);
            if (settings.TimeOfDay != MapSettings.RandomChoice)
                args.Append(" --time ").Append(settings.TimeOfDay);
            args.Append(" --water ").Append(settings.Water);
            args.Append(" --cliffs ").Append(settings.Cliffs);
            args.Append(" --connectivity ").Append(settings.Connectivity);
            args.Append(" --veg ").Append(settings.Vegetation);
            args.Append(" --ore ").Append(settings.Ore);
            args.Append(" --slopes ").Append(settings.Slopes);
            args.Append(" --roads ").Append(settings.Roads);
            args.Append(" --highways ").Append(settings.Highways);
            args.Append(" --surface-density ").Append(settings.SurfaceDensity);
            args.Append(" --wetness ").Append(settings.Wetness);
            args.Append(" --terrain-wave ").Append(settings.TerrainWave);
            args.Append(" --tech ").Append(settings.Tech ? 1 : 0);
            args.Append(" --players ").Append(settings.Players);
            args.Append(" --start-area ").Append(settings.StartingArea);
            if (settings.UseNewGenerator && settings.Symmetry)
                args.Append(" --symmetry");
            args.Append(" --progress");
            args.Append(" --render-preview ").Append(QuotePath(settings.PreviewPath(Path.Combine(folder, stem))));
            AppendRenderOptions(args, settings);
            return args.ToString();
        }

        private static void AppendRenderOptions(StringBuilder args, MapSettings settings)
        {
            args.Append(settings.FullMap ? " --render-size full" : " --render-size localsize");
            if (settings.EmphasizeOre)
                args.Append(" --emphasize-ore");
            if (settings.MarkPlayers)
                args.Append(" --mark-players");
            if (settings.FrameMode)
                args.Append(" --frame-mode");
            args.Append(" --fa2-root ").Append(QuotePath(settings.EditorDirectory));
            args.Append(" --game-root ").Append(QuotePath(settings.GameDirectory));
        }

        private static string QuotePath(string value)
        {
            var trailingBackslashes = value.Length - value.TrimEnd('\\').Length;
            return "\"" + value + new string('\\', trailingBackslashes) + "\"";
        }

        public static MapOutcome Run(string folder, string stem, uint seed, MapSettings settings,
                                     Action<int> progress, StringBuilder log, CancellationToken token)
        {
            settings = settings.ForSeed(seed);
            var outcome = new MapOutcome { Seed = seed, Folder = folder, Settings = settings };
            var arguments = BuildArguments(folder, stem, seed, settings);
            var executable = Paths.GeneratorExecutable(settings.UseNewGenerator);
            var watch = Stopwatch.StartNew();
            try
            {
                Directory.CreateDirectory(folder);
                var generateProgress = progress;
                if (settings.UseNewGenerator && progress != null)
                    generateProgress = percent => progress(percent * 9 / 10);
                var exit = RunProcess(executable, arguments,
                                      line => Interpret(line, outcome, generateProgress), log, token);
                outcome.ExitCode = exit;
                if (exit != 0)
                    outcome.Succeeded = false;
                if (!outcome.Succeeded && outcome.Detail.Length == 0)
                    outcome.Detail = "生成退出码 " + exit;
                if (settings.UseNewGenerator && outcome.Succeeded)
                {
                    if (!File.Exists(outcome.MapFile))
                        throw new IOException("Generation reported success without an output map.");
                    RenderPreview(outcome, settings.PreviewPath(Path.Combine(folder, stem)), log, token);
                    progress?.Invoke(100);
                }
            }
            catch (Exception error)
            {
                outcome.Succeeded = false;
                outcome.Status = "失败";
                outcome.Detail = error.GetType().Name + ": " + error.Message;
                if (log != null)
                    lock (log)
                        log.AppendLine("ERROR " + outcome.Detail);
            }
            finally
            {
                outcome.Milliseconds = watch.ElapsedMilliseconds;
                if (log != null)
                {
                    var exit = outcome.ExitCode.HasValue ? outcome.ExitCode.Value.ToString() : "unknown";
                    lock (log)
                        log.AppendLine("PROCESS exit=" + exit + " elapsed-ms=" + outcome.Milliseconds
                                       + " finished-at=" + DateTimeOffset.Now.ToString("O"));
                }
            }
            return outcome;
        }

        private static void RenderPreview(MapOutcome outcome, string output, StringBuilder log, CancellationToken token)
        {
            var args = new StringBuilder("--render-map ").Append(QuotePath(outcome.MapFile))
                        .Append(" --render-output ").Append(QuotePath(output));
            AppendRenderOptions(args, outcome.Settings);
            try
            {
                var detail = "";
                var rendered = "";
                var exit = RunProcess(Paths.CliExecutable, args.ToString(), line =>
                {
                    if (line.StartsWith("RENDER ", StringComparison.Ordinal))
                        rendered = line.Substring(7).Trim();
                    if (line.StartsWith("ERROR ", StringComparison.Ordinal))
                        detail = line.Substring(6).Trim();
                }, log, token);
                if (exit == 0 && File.Exists(rendered))
                    outcome.RenderFile = rendered;
                else
                    outcome.Detail = detail.Length > 0 ? detail : "Preview render exit code " + exit;
            }
            catch (Exception error) when (!(error is OperationCanceledException))
            {
                outcome.Detail = error.Message;
                if (log != null)
                    log.AppendLine("WARN preview render failed: " + outcome.Detail);
            }
        }

        private static int RunProcess(string executable, string arguments, Action<string> receive,
                                      StringBuilder log, CancellationToken token)
        {
            token.ThrowIfCancellationRequested();
            if (!File.Exists(executable))
                throw new FileNotFoundException("找不到 " + executable);
            var startInfo = new ProcessStartInfo(executable, arguments)
            {
                UseShellExecute = false,
                RedirectStandardOutput = true,
                RedirectStandardError = true,
                CreateNoWindow = true,
                StandardOutputEncoding = Encoding.UTF8,
                StandardErrorEncoding = Encoding.UTF8,
                WorkingDirectory = Paths.ExeDirectory
            };
            if (log != null)
            {
                log.AppendLine("WORKDIR " + QuotePath(startInfo.WorkingDirectory));
                log.AppendLine("COMMAND " + QuotePath(executable) + " " + arguments);
                log.AppendLine("STARTED at=" + DateTimeOffset.Now.ToString("O"));
            }
            using (var process = new Process { StartInfo = startInfo })
            {
                process.OutputDataReceived += (sender, e) =>
                {
                    if (e.Data == null)
                        return;
                    if (log != null && !e.Data.StartsWith("PROGRESS ", StringComparison.Ordinal))
                        lock (log)
                            log.AppendLine(e.Data);
                    receive(e.Data);
                };
                process.ErrorDataReceived += (sender, e) =>
                {
                    if (e.Data != null && log != null)
                        lock (log)
                            log.AppendLine("stderr: " + e.Data);
                };
                process.Start();
                process.BeginOutputReadLine();
                process.BeginErrorReadLine();

                using (token.Register(() =>
                {
                    try
                    {
                        if (!process.HasExited)
                            process.Kill();
                    }
                    catch (InvalidOperationException)
                    {
                    }
                }))
                {
                    process.WaitForExit();
                }
                return process.ExitCode;
            }
        }

        private static void Interpret(string line, MapOutcome outcome, Action<int> progress)
        {
            if (line.StartsWith("PROGRESS ", StringComparison.Ordinal))
            {
                int percent;
                if (int.TryParse(line.Substring(9).Trim(), out percent) && progress != null)
                    progress(percent);
                return;
            }
            if (line.StartsWith("PARAM land=", StringComparison.Ordinal))
            {
                outcome.TimeOfDay = Value(line, " time=");
                return;
            }
            if (line.StartsWith("OUT ", StringComparison.Ordinal))
            {
                outcome.MapFile = line.Substring(4).Trim();
                return;
            }
            if (line.StartsWith("PREVIEW ", StringComparison.Ordinal))
            {
                outcome.RenderFile = line.Substring(8).Trim();
                return;
            }
            if (line.StartsWith("WARN preview render failed: ", StringComparison.Ordinal))
            {
                outcome.Detail = line.Substring("WARN preview render failed: ".Length);
                return;
            }
            const string cliffWarning = "WARN cliff-quality ";
            if (line.StartsWith(cliffWarning, StringComparison.Ordinal))
            {
                outcome.CliffWarnings.Add(line.Substring(cliffWarning.Length));
                return;
            }
            const string otherQualityWarning = "WARN terrain-quality ";
            if (line.StartsWith(otherQualityWarning, StringComparison.Ordinal))
            {
                outcome.OtherQualityWarnings.Add(line.Substring(otherQualityWarning.Length));
                return;
            }
            const string shoreWarning = "WARN shore-quality ";
            if (line.StartsWith(shoreWarning, StringComparison.Ordinal))
            {
                outcome.ShoreWarnings.Add(line.Substring(shoreWarning.Length));
                int slot, length;
                if (Value(line, "code=") == "shore_geometry_run"
                    && int.TryParse(Value(line, "slot="), out slot) && slot > 0
                    && int.TryParse(Value(line, "actual="), out length) && length > outcome.ShoreRepeatLength)
                {
                    outcome.ShoreRepeatSlot = slot;
                    outcome.ShoreRepeatLength = length;
                }
                return;
            }
            if (line.StartsWith("FALLBACK ", StringComparison.Ordinal))
            {
                outcome.FallbackMode = Value(line, "mode=");
                int area;
                if (int.TryParse(Value(line, "start-area="), out area))
                    outcome.FallbackStartArea = area;
                var start = line.IndexOf(" reason=", StringComparison.Ordinal);
                if (start >= 0)
                    outcome.FallbackReason = line.Substring(start + " reason=".Length);
                return;
            }
            if (line.StartsWith("STATS ", StringComparison.Ordinal))
            {
                var hard = Value(line, "hard=");
                int parsed;
                if (int.TryParse(hard, out parsed))
                    outcome.HardErrors = parsed;
                return;
            }
            if (line.StartsWith("RESULT ok", StringComparison.Ordinal))
            {
                outcome.Succeeded = true;
                outcome.Status = "完成";
                outcome.Terrain = Value(line, "terrain=");
                var time = Value(line, " time=");
                if (time.Length > 0)
                    outcome.TimeOfDay = time;
                outcome.SymmetryTransform = Value(line, "symmetry=");
                int.TryParse(Value(line, "order="), out outcome.SymmetryOrder);
                int.TryParse(Value(line, "width="), out outcome.MapWidth);
                int.TryParse(Value(line, "height="), out outcome.MapHeight);
                int ramps;
                if (int.TryParse(Value(line, "ramps="), out ramps))
                    outcome.RampCount = ramps;
                return;
            }
            if (line.StartsWith("RESULT failed", StringComparison.Ordinal))
            {
                outcome.Succeeded = false;
                outcome.Status = "失败";
                outcome.Detail = line;
                return;
            }
            if (line.StartsWith("ERROR ", StringComparison.Ordinal))
            {
                outcome.Detail = line.Substring(6).Trim();
            }
        }

        private static string Value(string line, string key)
        {
            var at = line.IndexOf(key, StringComparison.Ordinal);
            if (at < 0)
                return "";
            var start = at + key.Length;
            var end = line.IndexOf(' ', start);
            return end < 0 ? line.Substring(start) : line.Substring(start, end - start);
        }
    }
}
