using System;
using System.IO;
using RosMessageTypes.Aimdk;
using RosMessageTypes.Std;
using UnityEngine;
using X02.Robotics.ROS2ZenohConnector;

namespace NavigationSimulation
{
    /// <summary>Standalone AIMDK access to the Player's packaged, existing maps.</summary>
    [DisallowMultipleComponent]
    public sealed class AimdkMapServer : MonoBehaviour
    {
        public const string ServiceName = "/aimdk_5Fmsgs/srv/GetStoredMapByName";
        public const ulong UnknownMap = 1;
        public const ulong Unavailable = 2;
        public StoredMapCatalog Catalog { get; private set; }
        public string LoadError { get; private set; }
        ROSConnection ros;
        bool registered;
        bool started;

        void Start()
        {
            started = true;
            RegisterTransport();
        }

        void OnEnable()
        {
            if (started) RegisterTransport();
        }

        public void RegisterTransport()
        {
            if (registered) return;
            ros = ROSConnection.GetOrCreateInstance();
            if (ros.GetTopic(ServiceName)?.IsUnityService == true)
                throw new InvalidOperationException("Another AIMDK map server already owns " + ServiceName);
            LoadCatalog(Path.Combine(Application.streamingAssetsPath, "AimdkMaps"));
            ros.ImplementService<GetStoredMapByNameRequest, GetStoredMapByNameResponse>(ServiceName, Query);
            registered = true;
        }

        internal void LoadCatalog(string directory)
        {
            try
            {
                Catalog = new StoredMapCatalog(directory);
                LoadError = null;
            }
            catch (Exception error) when (error is InvalidDataException ||
                error is IOException || error is ArgumentException ||
                error is UnauthorizedAccessException || error is System.Security.SecurityException)
            {
                Catalog = null;
                LoadError = error.Message;
                Debug.LogError("AIMDK stored map catalog unavailable: " + LoadError, this);
            }
        }

        public GetStoredMapByNameResponse Query(GetStoredMapByNameRequest request)
        {
            StoredMap map = Catalog?.FindByName(request?.map_name);
            var response = new GetStoredMapByNameResponse
            {
                code = Catalog == null ? Unavailable : map == null ? UnknownMap : 0,
                header = new HeaderMsg { frame_id = "map", stamp = RosTime.Now() }
            };
            if (response.code != 0) return response;
            response.map_id = map.Id;
            response.map_version = map.Version;
            response.map_info = map.Metadata();
            response.map_path = map.ImagePath;
            response.data = map.CopyCells();
            // Default constructors supply empty topology arrays. No topology is authored for this map.
            return response;
        }

        public void ReleaseTransport()
        {
            if (!registered) return;
            ros.RemoveUnityService(ServiceName);
            registered = false;
        }

        void OnDisable() => ReleaseTransport();
        void OnDestroy() => ReleaseTransport();
    }
}
