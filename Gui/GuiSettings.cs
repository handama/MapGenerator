using System;
using System.Globalization;
using System.IO;
using System.Text;

namespace MapGeneratorGui
{
    /// <summary>
    /// The window's own INI: the language, the parameter panel and the batch
    /// rows, stored next to the executable as MapGeneratorGUI.ini so the next
    /// start continues with the same values. Read and write errors are ignored:
    /// a missing or broken file simply means "defaults".
    /// </summary>
    internal sealed class GuiSettings
    {
        /// <summary>Keys in the order the eight density sliders are created in.</summary>
        private static readonly string[] DensityNames =
        {
            "Ore", "Slopes", "Vegetation", "Roads", "Water", "Highways", "Cliffs", "Connectivity"
        };

        public string Language = "zh";
        public int Terrain;
        public int Width = 80;
        public int Height = 120;
        public int Players = 4;
        public int StartArea = 400;
        public bool Tech;
        public int[] Densities = { 0, 83, 37, 100, 31, 0, 100, 100 };
        public bool[] Random = new bool[8];
        public bool AllRandom;
        public bool RandomSeed = true;
        public string Seed = "0";
        public int Count = 1;
        public int Workers = 1;
        public string Output = "";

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
            text.Append("; Written when the window closes; delete it for the defaults.\r\n\r\n");

            text.Append("[Window]\r\n");
            text.Append("Language=").Append(Language == "en" ? "en" : "zh").Append("\r\n\r\n");

            text.Append("[Map]\r\n");
            text.Append("Terrain=").Append(Terrain).Append("\r\n");
            text.Append("Width=").Append(Width).Append("\r\n");
            text.Append("Height=").Append(Height).Append("\r\n");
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

            text.Append("[Output]\r\n");
            text.Append("Folder=").Append(Output ?? "").Append("\r\n");

            try
            {
                var folder = Path.GetDirectoryName(path);
                if (!string.IsNullOrEmpty(folder))
                    Directory.CreateDirectory(folder);
                File.WriteAllText(path, text.ToString(), new UTF8Encoding(false));
            }
            catch (Exception)
            {
            }
        }

        private void Apply(string section, string key, string value)
        {
            if (section.Equals("Window", StringComparison.OrdinalIgnoreCase))
            {
                if (key.Equals("Language", StringComparison.OrdinalIgnoreCase))
                    Language = value.Equals("en", StringComparison.OrdinalIgnoreCase) ? "en" : "zh";
                return;
            }
            if (section.Equals("Map", StringComparison.OrdinalIgnoreCase))
            {
                if (key.Equals("Terrain", StringComparison.OrdinalIgnoreCase))
                    Terrain = Int(value, Terrain);
                else if (key.Equals("Width", StringComparison.OrdinalIgnoreCase))
                    Width = Int(value, Width);
                else if (key.Equals("Height", StringComparison.OrdinalIgnoreCase))
                    Height = Int(value, Height);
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
                else if (key.Equals("Seed", StringComparison.OrdinalIgnoreCase) && value.Length > 0)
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
