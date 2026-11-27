using System;
using System.Diagnostics;
using System.IO;
using System.Text;
using System.Threading;

namespace MapGeneratorGui
{
    /// <summary>The controls the window collects, in the CLI's vocabulary.</summary>
    internal sealed class MapSettings
    {
        /// <summary>Densities the window rolls per map instead of using the value.</summary>
        public readonly bool[] DensityRandom = new bool[8];

        public bool AnyRandomDensity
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

        public MapSettings WithRandomDensities(Random rng)
        {
            var copy = new MapSettings
            {
                Land = Land,
                Width = Width,
                Height = Height,
                Water = Water,
                Cliffs = Cliffs,
                Connectivity = Connectivity,
                Vegetation = Vegetation,
                Ore = Ore,
                Slopes = Slopes,
                Roads = Roads,
                Highways = Highways,
                Tech = Tech,
                Players = Players,
                StartingArea = StartingArea
            };
            Array.Copy(DensityRandom, copy.DensityRandom, DensityRandom.Length);
            var values = new[] { copy.Ore, copy.Slopes, copy.Vegetation, copy.Roads,
                                 copy.Water, copy.Highways, copy.Cliffs, copy.Connectivity };
            for (var i = 0; i < values.Length; ++i)
            {
                if (DensityRandom[i])
                    values[i] = rng.Next(0, 101);
            }
            copy.Ore = values[0];
            copy.Slopes = values[1];
            copy.Vegetation = values[2];
            copy.Roads = values[3];
            copy.Water = values[4];
            copy.Highways = values[5];
            copy.Cliffs = values[6];
            copy.Connectivity = values[7];
            return copy;
        }

        public string Land = "inland";
        public int Width = 80;
        public int Height = 120;
        public int Water = 31;
        public int Cliffs = 100;
        public int Connectivity = 100;
        public int Vegetation = 37;
        public int Ore;
        public int Slopes = 83;
        public int Roads = 100;
        public int Highways;
        public bool Tech;
        public int Players = 4;
        public int StartingArea = 400;
    }

    internal sealed class MapOutcome
    {
        public uint Seed;
        public MapSettings Settings;
        public string Folder = "";
        public string MapFile = "";
        public string RadarFile = "";
        /// <summary>The isometric picture of the map, empty when it was not drawn.</summary>
        public string RenderFile = "";
        public bool Succeeded;
        public string Status = "失败";
        public string Detail = "";
        public long Milliseconds;
        public int HardErrors;
        public string Terrain = "";
    }

    /// <summary>
    /// Where the tool and its data live. The build tree puts the window in
    /// MapGenerator\Release\, a shipped copy has the data next to the exe, and
    /// both are found from the executable's own folder.
    /// </summary>
    internal static class Paths
    {
        private const string RuleFolder = "\u76f8\u5173INI";     // 相关INI
        private const string TileFolder = "Tile\u8d44\u6e90";     // Tile资源

        public static string ExeDirectory
        {
            get { return AppDomain.CurrentDomain.BaseDirectory.TrimEnd('\\'); }
        }

        public static string CliExecutable
        {
            get { return Path.Combine(ExeDirectory, "MapGeneratorCli.exe"); }
        }

        public static string RepositoryRoot()
        {
            var directory = new DirectoryInfo(ExeDirectory);
            for (var depth = 0; depth < 4 && directory != null; ++depth, directory = directory.Parent)
            {
                var candidate = Path.Combine(directory.FullName, "MapGenerator", RuleFolder);
                if (Directory.Exists(candidate))
                    return directory.FullName;
            }
            return null;
        }

        public static string GameIniDirectory()
        {
            var root = RepositoryRoot();
            if (root != null)
                return Path.Combine(root, "MapGenerator", RuleFolder);

            var beside = Path.Combine(ExeDirectory, RuleFolder);
            if (Directory.Exists(beside))
                return beside;

            var parent = Path.GetDirectoryName(ExeDirectory);
            if (parent != null)
            {
                var one = Path.Combine(parent, RuleFolder);
                if (Directory.Exists(one))
                    return one;
                var grand = Path.GetDirectoryName(parent);
                if (grand != null)
                {
                    var two = Path.Combine(grand, RuleFolder);
                    if (Directory.Exists(two))
                        return two;
                }
            }
            return "";
        }

        public static string TileArtDirectory()
        {
            var root = RepositoryRoot();
            if (root != null)
            {
                var art = Path.Combine(root, "Release", "MapGenerator-master", TileFolder);
                if (Directory.Exists(art))
                    return art;
            }

            var parent = Path.GetDirectoryName(ExeDirectory);
            if (parent != null)
            {
                var grand = Path.GetDirectoryName(parent);
                if (grand != null)
                {
                    var shipped = Path.Combine(grand, TileFolder);
                    if (Directory.Exists(shipped))
                        return shipped;
                }
            }
            return "";
        }

        public static string DefaultOutputDirectory()
        {
            var root = RepositoryRoot();
            if (root != null)
                return Path.Combine(root, "MapGenerator", "Release", "Maps");
            return Path.Combine(ExeDirectory, "Maps");
        }
    }

    /// <summary>
    /// Runs MapGeneratorCli.exe for one map and turns its line protocol into a
    /// result. Nothing about the generator lives here.
    /// </summary>
    internal static class CliRunner
    {
        public static string BuildArguments(string folder, uint seed, MapSettings settings)
        {
            var args = new StringBuilder();
            args.Append("--out \"").Append(folder).Append("\" --label map");
            args.Append(" --user-seed ").Append(seed);
            args.Append(" --width ").Append(settings.Width);
            args.Append(" --height ").Append(settings.Height);
            args.Append(" --land ").Append(settings.Land);
            args.Append(" --theater temperate");
            args.Append(" --water ").Append(settings.Water);
            args.Append(" --cliffs ").Append(settings.Cliffs);
            args.Append(" --connectivity ").Append(settings.Connectivity);
            args.Append(" --veg ").Append(settings.Vegetation);
            args.Append(" --ore ").Append(settings.Ore);
            args.Append(" --slopes ").Append(settings.Slopes);
            args.Append(" --roads ").Append(settings.Roads);
            args.Append(" --highways ").Append(settings.Highways);
            args.Append(" --tech ").Append(settings.Tech ? 1 : 0);
            args.Append(" --players ").Append(settings.Players);
            args.Append(" --start-area ").Append(settings.StartingArea);
            args.Append(" --progress");
            args.Append(" --radar \"").Append(Path.Combine(folder, "radar.png")).Append("\"");
            // The picture the preview panel shows. The tool writes it after the
            // map file and only warns when it cannot, so a batch never fails
            // over an unavailable preview.
            args.Append(" --render-preview \"").Append(Path.Combine(folder, "render.png")).Append("\"");

            var ini = Paths.GameIniDirectory();
            if (ini.Length > 0)
                args.Append(" --game-ini \"").Append(ini).Append("\"");
            var tiles = Paths.TileArtDirectory();
            if (tiles.Length > 0)
                args.Append(" --tile-art \"").Append(tiles).Append("\"");
            return args.ToString();
        }

        public static MapOutcome Run(string folder, uint seed, MapSettings settings,
                                     Action<int> progress, StringBuilder log, CancellationToken token)
        {
            var outcome = new MapOutcome { Seed = seed, Folder = folder, Settings = settings };
            if (!File.Exists(Paths.CliExecutable))
            {
                outcome.Detail = "找不到 " + Paths.CliExecutable;
                return outcome;
            }

            Directory.CreateDirectory(folder);
            var startInfo = new ProcessStartInfo(Paths.CliExecutable, BuildArguments(folder, seed, settings))
            {
                UseShellExecute = false,
                RedirectStandardOutput = true,
                RedirectStandardError = true,
                CreateNoWindow = true,
                StandardOutputEncoding = Encoding.UTF8,
                StandardErrorEncoding = Encoding.UTF8,
                WorkingDirectory = Paths.ExeDirectory
            };

            var watch = Stopwatch.StartNew();
            try
            {
                using (var process = new Process())
                {
                    process.StartInfo = startInfo;
                    process.OutputDataReceived += (sender, e) =>
                    {
                        if (e.Data == null)
                            return;
                        // Progress records drive the bar; they are not worth a
                        // line in the per-map log file.
                        if (log != null && !e.Data.StartsWith("PROGRESS ", StringComparison.Ordinal))
                            log.AppendLine(e.Data);
                        Interpret(e.Data, outcome, progress);
                    };
                    process.ErrorDataReceived += (sender, e) =>
                    {
                        if (e.Data != null && log != null)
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

                    if (!outcome.Succeeded && outcome.Detail.Length == 0)
                        outcome.Detail = "生成退出码 " + process.ExitCode;
                }
            }
            catch (Exception error)
            {
                outcome.Succeeded = false;
                outcome.Status = "失败";
                outcome.Detail = error.GetType().Name + ": " + error.Message;
            }

            outcome.Milliseconds = watch.ElapsedMilliseconds;
            return outcome;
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
            if (line.StartsWith("OUT ", StringComparison.Ordinal))
            {
                outcome.MapFile = line.Substring(4).Trim();
                return;
            }
            if (line.StartsWith("RADAR ", StringComparison.Ordinal))
            {
                outcome.RadarFile = line.Substring(6).Trim();
                return;
            }
            if (line.StartsWith("PREVIEW ", StringComparison.Ordinal))
            {
                outcome.RenderFile = line.Substring(8).Trim();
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
