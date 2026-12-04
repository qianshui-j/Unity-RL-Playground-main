using System;
using System.Collections.Generic;
using System.IO;

namespace NavigationSimulation
{
    /// <summary>Loads immutable, packaged maps. No map creation or persistence operations.</summary>
    public sealed class StoredMapCatalog
    {
        readonly Dictionary<string, StoredMap> byName = new Dictionary<string, StoredMap>(StringComparer.Ordinal);
        readonly Dictionary<ulong, StoredMap> byId = new Dictionary<ulong, StoredMap>();

        public StoredMapCatalog(string directory)
        {
            string[] manifests = Directory.GetFiles(directory, "*.json");
            Array.Sort(manifests, StringComparer.Ordinal);
            if (manifests.Length == 0)
                throw new InvalidDataException("No stored maps configured in " + directory);
            foreach (string path in manifests)
            {
                var map = new StoredMap(File.ReadAllText(path), directory);
                if (byName.ContainsKey(map.Name) || byId.ContainsKey(map.Id))
                    throw new InvalidDataException("Ambiguous map name or ID: " + map.Name);
                byName.Add(map.Name, map);
                byId.Add(map.Id, map);
            }
        }

        public StoredMap FindByName(string name) =>
            name != null && byName.TryGetValue(name, out StoredMap map) ? map : null;

        public StoredMap FindById(ulong id) =>
            byId.TryGetValue(id, out StoredMap map) ? map : null;
    }
}
