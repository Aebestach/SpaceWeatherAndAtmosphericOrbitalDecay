using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Reflection;
using UnityEngine;

namespace SpaceWeatherAndAtmosphericOrbitalDecay
{
    internal static class GameplayDefaults
    {
        private const string NodeName = "ORBITAL_DECAY";
        private static readonly FieldInfo[] Fields = typeof(SwaodGameplayParameters)
            .GetFields(BindingFlags.Public | BindingFlags.Instance | BindingFlags.DeclaredOnly);

        // KSP caches its difficulty presets for the session. Keep parsed values separate
        // from the mutable parameter nodes it creates for individual games and dialogs.
        private static readonly Lazy<Dictionary<FieldInfo, object>> FileDefaults =
            new Lazy<Dictionary<FieldInfo, object>>(ReadFile);
        private static Dictionary<FieldInfo, object> legacyDefaults;

        private static string SettingsPath
        {
            get
            {
                string location = typeof(GameplayDefaults).Assembly.Location;
                string modDir = string.IsNullOrEmpty(location)
                    ? Path.Combine(KSPUtil.ApplicationRootPath, "GameData", "SpaceWeatherAndAtmosphericOrbitalDecay")
                    : Path.GetDirectoryName(Path.GetDirectoryName(location));
                string path = Path.Combine(modDir, "PluginData", "Settings.cfg");
                string lowerCase = Path.Combine(modDir, "PluginData", "settings.cfg");
                return !File.Exists(path) && File.Exists(lowerCase) ? lowerCase : path;
            }
        }

        internal static void Apply(SwaodGameplayParameters target)
        {
            // Older installations may still have a GameDatabase / ModuleManager node.
            var database = GameDatabase.Instance;
            if (legacyDefaults == null && database?.root != null && database.IsReady())
            {
                ConfigNode[] nodes = database.GetConfigNodes(NodeName);
                legacyDefaults = Parse(nodes.Length > 0 ? nodes[0] : null);
            }

            var defaults = FileDefaults.Value;
            foreach (FieldInfo field in Fields)
            {
                if (defaults.TryGetValue(field, out object value) ||
                    (legacyDefaults != null && legacyDefaults.TryGetValue(field, out value)))
                    field.SetValue(target, value);
            }
        }

        private static Dictionary<FieldInfo, object> ReadFile()
        {
            try
            {
                string path = SettingsPath;
                // Only the example is distributed, so upgrading cannot overwrite user edits.
                if (!File.Exists(path) && File.Exists(path + ".example"))
                    File.Copy(path + ".example", path);
                if (!File.Exists(path))
                    return Parse(null);

                ConfigNode node = ConfigNode.Load(path)?.GetNode(NodeName);
                if (node == null)
                    Debug.LogWarning($"[SWAOD] Missing {NodeName} in {path}. Ignoring this file.");
                return Parse(node);
            }
            catch (Exception ex)
            {
                // A broken or read-only optional file must never prevent loading a save.
                Debug.LogWarning("[SWAOD] Could not load PluginData/Settings.cfg: " + ex.Message);
                return Parse(null);
            }
        }

        private static Dictionary<FieldInfo, object> Parse(ConfigNode node)
        {
            var values = new Dictionary<FieldInfo, object>();
            if (node == null) return values;

            // Match the slider bounds, but keep the exact value between slider steps.
            foreach (FieldInfo field in Fields)
            {
                string text = node.GetValue(field.Name);
                if (text == null) continue;

                var ui = field.GetCustomAttribute<GameParameters.CustomParameterUI>();
                if (ui is GameParameters.CustomFloatParameterUI f &&
                    float.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out float number) &&
                    number >= f.minValue && number <= f.maxValue)
                    values[field] = number;
                else if (ui is GameParameters.CustomIntParameterUI i &&
                    int.TryParse(text, NumberStyles.Integer, CultureInfo.InvariantCulture, out int count) &&
                    count >= i.minValue && count <= i.maxValue)
                    values[field] = count;
                else if (field.FieldType == typeof(bool) && bool.TryParse(text, out bool enabled))
                    values[field] = enabled;
                else
                    Debug.LogWarning($"[SWAOD] Ignoring invalid {NodeName} value for {field.Name}: {text}");
            }
            return values;
        }

        internal static bool SaveForNewGames(SwaodGameplayParameters settings)
        {
            if (settings == null) return false;
            try
            {
                string path = SettingsPath;
                Directory.CreateDirectory(Path.GetDirectoryName(path));
                var root = new ConfigNode();
                ConfigNode node = root.AddNode(NodeName);
                foreach (FieldInfo field in Fields)
                {
                    object value = field.GetValue(settings);
                    string text = value is float number
                        ? number.ToString("R", CultureInfo.InvariantCulture)
                        : Convert.ToString(value, CultureInfo.InvariantCulture);
                    node.AddValue(field.Name, text);
                }

                // Hand-edited saves can contain values the new-game sliders cannot load.
                if (Parse(node).Count != Fields.Length)
                    return false;

                string temp = path + ".tmp";
                if (!root.Save(temp, "SWAOD gameplay defaults for new games. Restart KSP after editing."))
                    return false;
                if (File.Exists(path))
                    File.Replace(temp, path, path + ".bak");
                else
                    File.Move(temp, path);
                return true;
            }
            catch (Exception ex)
            {
                Debug.LogWarning("[SWAOD] Could not save PluginData/Settings.cfg: " + ex.Message);
                return false;
            }
        }
    }
}
