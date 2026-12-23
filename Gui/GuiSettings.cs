using System;
using System.Globalization;
using System.IO;
using System.Text;

namespace MapGeneratorGui
{
    /// <summary>
    /// The window's own INI: the language, the parameter panel and the batch
    /// rows, stored next to the executable as MapGeneratorGUI.ini so the next
    /// start continues with the same values. Missing values use defaults.
    /// </summary>
    internal sealed class GuiSettings
    {
        internal const int DensityCount = 11;

        /// <summary>Keys in the order the density sliders are created in.</summary>
        private static readonly string[] DensityNames =
        {
            "Ore", "Slopes", "Vegetation", "Roads", "Water", "Highways", "Cliffs", "Connectivity",
            "SurfaceDensity", "Wetness", "TerrainWave"
        };

        public string Language = "zh";
        public bool ShowDetailedWarnings;
        public bool UseNewGenerator;
        public bool Symmetry;
        public int Terrain;
        public string Theater = "temperate";
        public string TimeOfDay = MapSettings.RandomChoice;
        public int Width = 80;
        public int Height = 120;
        public bool RandomSize;
        public int Players = 4;
        public int StartArea = MapSettings.DefaultStartingArea;
        public bool Tech;
        public int[] Densities = { 0, 83, 37, 100, 31, 0, 100, 100, 50, 50, MapSettings.DefaultTerrainWave };
        public bool[] Random = new bool[DensityCount];
        public bool AllRandom;
        public bool RandomSeed = true;
        public string Seed = "0";
        public int Count = 1;
        public int Workers = 1;
        public bool FullMap;
        public bool EmphasizeOre;
        public bool MarkPlayers;
        public bool FrameMode;
        public string RenderFormat = "jpg";
        public string EditorDirectory = "";
        public string GameDirectory = "";
        public string Output;

        public static string DefaultPath
        {
            get { return Path.Combine(Paths.ExeDirectory, "MapGeneratorGUI.ini"); }
        }

        public static GuiSettings Load(string path)
        {
            var settings = new GuiSettings();
            string text;
            try
            {
                if (!File.Exists(path))
                    return settings;
                text = File.ReadAllText(path, Encoding.UTF8);
            }
            catch (Exception)
            {
                return settings;
            }

            var section = "";
            foreach (var raw in text.Replace("\r\n", "\n").Replace('\r', '\n').Split('\n'))
            {
                var line = raw.Trim();
                if (line.Length == 0 || line[0] == ';' || line[0] == '#')
                    continue;
                if (line[0] == '[' && line[line.Length - 1] == ']')
                {
                    section = line.Substring(1, line.Length - 2).Trim();
                    continue;
                }
                var at = line.IndexOf('=');
                if (at <= 0)
                    continue;
                settings.Apply(section, line.Substring(0, at).Trim(), line.Substring(at + 1).Trim());
            }
            return settings;
        }

        public void Save(string path)
        {
            var text = new StringBuilder();
            text.Append("; MapGeneratorGUI - the window's own settings.\r\n");
            text.Append("; Saved automatically when settings change.\r\n\r\n");

            text.Append("[Window]\r\n");
            text.Append("Language=").Append(Language == "en" ? "en" : "zh").Append("\r\n");
            text.Append("ShowDetailedWarnings=").Append(ShowDetailedWarnings ? "true" : "false").Append("\r\n\r\n");

            text.Append("[Map]\r\n");
            text.Append("UseNewGenerator=").Append(UseNewGenerator ? 1 : 0).Append("\r\n");
            text.Append("Symmetry=").Append(Symmetry ? 1 : 0).Append("\r\n");
            text.Append("Terrain=").Append(Terrain).Append("\r\n");
            text.Append("Theater=").Append(Theater).Append("\r\n");
            text.Append("Lighting=").Append(TimeOfDay).Append("\r\n");
            text.Append("Width=").Append(Width).Append("\r\n");
            text.Append("Height=").Append(Height).Append("\r\n");
            text.Append("RandomSize=").Append(RandomSize ? 1 : 0).Append("\r\n");
            text.Append("Players=").Append(Players).Append("\r\n");
            text.Append("StartArea=").Append(StartArea).Append("\r\n");
            text.Append("Tech=").Append(Tech ? 1 : 0).Append("\r\n\r\n");

            text.Append("[Density]\r\n");
            for (var i = 0; i < DensityNames.Length; ++i)
                text.Append(DensityNames[i]).Append('=').Append(Densities[i]).Append("\r\n");
            text.Append("\r\n");

            text.Append("[Random]\r\n");
            for (var i = 0; i < DensityNames.Length; ++i)
                text.Append(DensityNames[i]).Append('=').Append(Random[i] ? 1 : 0).Append("\r\n");
            text.Append("AllRandom=").Append(AllRandom ? 1 : 0).Append("\r\n");
            text.Append("RandomSeed=").Append(RandomSeed ? 1 : 0).Append("\r\n");
            text.Append("Seed=").Append(Seed ?? "0").Append("\r\n\r\n");

            text.Append("[Batch]\r\n");
            text.Append("Count=").Append(Count).Append("\r\n");
            text.Append("Workers=").Append(Workers).Append("\r\n\r\n");

            text.Append("[Render]\r\n");
            text.Append("FullMap=").Append(FullMap ? 1 : 0).Append("\r\n");
            text.Append("EmphasizeOre=").Append(EmphasizeOre ? 1 : 0).Append("\r\n");
            text.Append("MarkPlayers=").Append(MarkPlayers ? 1 : 0).Append("\r\n");
            text.Append("FrameMode=").Append(FrameMode ? 1 : 0).Append("\r\n");
            text.Append("Format=").Append(RenderFormat).Append("\r\n\r\n");

            text.Append("[Assets]\r\n");
            text.Append("Editor=").Append(EditorDirectory).Append("\r\n");
            text.Append("Game=").Append(GameDirectory).Append("\r\n\r\n");

            text.Append("[Output]\r\n");
            text.Append("Folder=").Append(Output ?? "").Append("\r\n");

            var destination = Path.GetFullPath(path);
            var folder = Path.GetDirectoryName(destination);
            Directory.CreateDirectory(folder);
            var temporary = Path.Combine(folder, Path.GetRandomFileName());
            var stream = new FileStream(temporary, FileMode.CreateNew, FileAccess.Write, FileShare.None);
            try
            {
                using (stream)
                using (var writer = new StreamWriter(stream, new UTF8Encoding(false)))
                    writer.Write(text.ToString());

                if (File.Exists(destination))
                    File.Replace(temporary, destination, null);
                else
                    File.Move(temporary, destination);
            }
            finally
            {
                if (File.Exists(temporary))
                    File.Delete(temporary);
            }
        }

        private void Apply(string section, string key, string value)
        {
            if (section.Equals("Window", StringComparison.OrdinalIgnoreCase))
            {
                if (key.Equals("Language", StringComparison.OrdinalIgnoreCase))
                    Language = value.Equals("en", StringComparison.OrdinalIgnoreCase) ? "en" : "zh";
                else if (key.Equals("ShowDetailedWarnings", StringComparison.OrdinalIgnoreCase))
                    ShowDetailedWarnings = Flag(value);
                return;
            }
            if (section.Equals("Map", StringComparison.OrdinalIgnoreCase))
            {
                if (key.Equals("UseNewGenerator", StringComparison.OrdinalIgnoreCase))
                    UseNewGenerator = Flag(value);
                else if (key.Equals("Symmetry", StringComparison.OrdinalIgnoreCase))
                    Symmetry = Flag(value);
                else if (key.Equals("Terrain", StringComparison.OrdinalIgnoreCase))
                    Terrain = Int(value, Terrain);
                else if (key.Equals("Theater", StringComparison.OrdinalIgnoreCase))
                {
                    var theater = value.ToLowerInvariant();
                    Theater = theater == "snow" || theater == MapSettings.RandomChoice ? theater : "temperate";
                }
                else if (key.Equals("Lighting", StringComparison.OrdinalIgnoreCase))
                    TimeOfDay = value.ToLowerInvariant();
                else if (key.Equals("Width", StringComparison.OrdinalIgnoreCase))
                    Width = Int(value, Width);
                else if (key.Equals("Height", StringComparison.OrdinalIgnoreCase))
                    Height = Int(value, Height);
                else if (key.Equals("RandomSize", StringComparison.OrdinalIgnoreCase))
                    RandomSize = Flag(value);
                else if (key.Equals("Players", StringComparison.OrdinalIgnoreCase))
                    Players = Int(value, Players);
                else if (key.Equals("StartArea", StringComparison.OrdinalIgnoreCase))
                    StartArea = Int(value, StartArea);
                else if (key.Equals("Tech", StringComparison.OrdinalIgnoreCase))
                    Tech = Flag(value);
                return;
            }
            if (section.Equals("Density", StringComparison.OrdinalIgnoreCase))
            {
                var index = Index(key);
                if (index >= 0)
                    Densities[index] = Int(value, Densities[index]);
                return;
            }
            if (section.Equals("Random", StringComparison.OrdinalIgnoreCase))
            {
                var index = Index(key);
                if (index >= 0)
                    Random[index] = Flag(value);
                else if (key.Equals("AllRandom", StringComparison.OrdinalIgnoreCase))
                    AllRandom = Flag(value);
                else if (key.Equals("RandomSeed", StringComparison.OrdinalIgnoreCase))
                    RandomSeed = Flag(value);
                else if (key.Equals("Seed", StringComparison.OrdinalIgnoreCase))
                    Seed = value;
                return;
            }
            if (section.Equals("Batch", StringComparison.OrdinalIgnoreCase))
            {
                if (key.Equals("Count", StringComparison.OrdinalIgnoreCase))
                    Count = Int(value, Count);
                else if (key.Equals("Workers", StringComparison.OrdinalIgnoreCase))
                    Workers = Int(value, Workers);
                return;
            }
            if (section.Equals("Render", StringComparison.OrdinalIgnoreCase))
            {
                if (key.Equals("FullMap", StringComparison.OrdinalIgnoreCase))
                    FullMap = Flag(value);
                else if (key.Equals("EmphasizeOre", StringComparison.OrdinalIgnoreCase))
                    EmphasizeOre = Flag(value);
                else if (key.Equals("MarkPlayers", StringComparison.OrdinalIgnoreCase))
                    MarkPlayers = Flag(value);
                else if (key.Equals("FrameMode", StringComparison.OrdinalIgnoreCase))
                    FrameMode = Flag(value);
                else if (key.Equals("Format", StringComparison.OrdinalIgnoreCase))
                    RenderFormat = value.Equals("png", StringComparison.OrdinalIgnoreCase) ? "png" : "jpg";
                return;
            }
            if (section.Equals("Assets", StringComparison.OrdinalIgnoreCase))
            {
                if (key.Equals("Editor", StringComparison.OrdinalIgnoreCase))
                    EditorDirectory = value;
                else if (key.Equals("Game", StringComparison.OrdinalIgnoreCase))
                    GameDirectory = value;
                return;
            }
            if (section.Equals("Output", StringComparison.OrdinalIgnoreCase) &&
                key.Equals("Folder", StringComparison.OrdinalIgnoreCase))
            {
                Output = value;
            }
        }

        private static int Index(string key)
        {
            for (var i = 0; i < DensityNames.Length; ++i)
            {
                if (DensityNames[i].Equals(key, StringComparison.OrdinalIgnoreCase))
                    return i;
            }
            return -1;
        }

        private static int Int(string value, int fallback)
        {
            int parsed;
            return int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out parsed)
                ? parsed
                : fallback;
        }

        private static bool Flag(string value)
        {
            return value == "1"
                || value.Equals("true", StringComparison.OrdinalIgnoreCase)
                || value.Equals("yes", StringComparison.OrdinalIgnoreCase);
        }
    }
}
