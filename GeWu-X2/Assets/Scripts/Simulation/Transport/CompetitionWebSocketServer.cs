using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Net;
using System.Net.Sockets;
using System.Net.WebSockets;
using System.IO;
using System.Security.Cryptography;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;
using RosMessageTypes.Std;
using Newtonsoft.Json;
using Newtonsoft.Json.Linq;

namespace NavigationSimulation
{
    /// <summary>Operator commands are dispatched on the Unity thread, independently of ROS.</summary>
    public sealed class CompetitionWebSocketServer : MonoBehaviour
    {
        [Serializable]
        public sealed class Command
        {
            public string id;
            public string command;
            public uint episode_id;
            public int target_index;
            public uint seed;
            public bool enabled;
        }

        [Serializable]
        public sealed class Response
        {
            public string id = string.Empty;
            public bool success;
            public string message = string.Empty;
            public uint episode_id;
            public string state = string.Empty;
            public int target_index;
            public uint seed;
            public bool pause_requested;
            public bool delivery_completed;
            public float elapsed_sec;
            [JsonProperty(NullValueHandling = NullValueHandling.Ignore)]
            public float[] target_position_unity;
            public bool obstacle_layout_valid;
            public int obstacle_layout_attempts;
            [JsonProperty(NullValueHandling = NullValueHandling.Ignore)]
            public Dictionary<string, float[]> obstacle_positions_unity;
            public bool tabletop_distractors_enabled;
            [JsonProperty(NullValueHandling = NullValueHandling.Ignore)]
            public Dictionary<string, float[]> distractor_positions_unity;
        }

        sealed class PendingCommand
        {
            public string json;
            public CancellationToken cancellation;
            public TaskCompletionSource<string> completion =
                new TaskCompletionSource<string>(TaskCreationOptions.RunContinuationsAsynchronously);
        }

        readonly ConcurrentQueue<PendingCommand> pending = new ConcurrentQueue<PendingCommand>();
        readonly ConcurrentDictionary<WebSocket, byte> clients =
            new ConcurrentDictionary<WebSocket, byte>();
        readonly ConcurrentDictionary<TcpClient, byte> connections =
            new ConcurrentDictionary<TcpClient, byte>();
        readonly ConcurrentQueue<string> errors = new ConcurrentQueue<string>();
        CompetitionRuntimeController runtime;
        TcpListener listener;
        CancellationTokenSource shutdown;
        public bool IsListening { get; private set; }

        void Start()
        {
            StartListening();
        }

        void OnEnable()
        {
            if (runtime != null && shutdown == null)
                StartListening();
        }

        void StartListening()
        {
            runtime = GetComponent<CompetitionRuntimeController>();
            string host = "127.0.0.1";
            int port = 8765;
            string[] arguments = Environment.GetCommandLineArgs();
            for (int i = 0; i + 1 < arguments.Length; i++)
            {
                if (arguments[i] == "--operator-host") host = arguments[i + 1];
                if (arguments[i] == "--operator-port" &&
                    int.TryParse(arguments[i + 1], out int configuredPort))
                    port = configuredPort;
            }
            shutdown = new CancellationTokenSource();
            try
            {
                listener = new TcpListener(IPAddress.Parse(host), port);
                listener.Start();
                IsListening = true;
                _ = AcceptClientsAsync(listener, shutdown.Token);
            }
            catch (Exception error) when (error is SocketException ||
                error is ArgumentException || error is FormatException ||
                error is PlatformNotSupportedException)
            {
                Debug.LogError($"Operator WebSocket could not start: {error.Message}", this);
                listener?.Stop();
                listener = null;
            }
        }

        async Task AcceptClientsAsync(TcpListener accepting, CancellationToken cancellation)
        {
            try
            {
                while (!cancellation.IsCancellationRequested)
                {
                    TcpClient client = await accepting.AcceptTcpClientAsync().ConfigureAwait(false);
                    if (connections.Count >= 8)
                    {
                        client.Dispose();
                        continue;
                    }
                    connections.TryAdd(client, 0);
                    _ = UpgradeClientAsync(client, cancellation);
                }
            }
            catch (Exception error) when (error is SocketException ||
                error is ObjectDisposedException || error is WebSocketException ||
                error is PlatformNotSupportedException)
            {
                if (!cancellation.IsCancellationRequested)
                    errors.Enqueue($"Operator WebSocket accept failed: {error.Message}");
            }
            finally
            {
                if (ReferenceEquals(listener, accepting))
                    IsListening = false;
            }
        }

        async Task UpgradeClientAsync(TcpClient client, CancellationToken cancellation)
        {
            using (client)
            using (var handshake = CancellationTokenSource.CreateLinkedTokenSource(cancellation))
            {
                handshake.CancelAfter(TimeSpan.FromSeconds(5));
                try
                {
                    NetworkStream stream = client.GetStream();
                    // Read only through the HTTP terminator so a pipelined first frame remains intact.
                    byte[] header = new byte[8192];
                    int count = 0;
                    while (count < header.Length)
                    {
                        int read = await stream.ReadAsync(header, count, 1, handshake.Token)
                            .ConfigureAwait(false);
                        if (read == 0) return;
                        count += read;
                        if (count >= 4 && header[count - 4] == 13 && header[count - 3] == 10 &&
                            header[count - 2] == 13 && header[count - 1] == 10)
                            break;
                    }
                    string[] lines = Encoding.ASCII.GetString(header, 0, count)
                        .Split(new[] { "\r\n" }, StringSplitOptions.None);
                    string key = null;
                    bool upgrade = false, connection = false, version = false;
                    foreach (string line in lines)
                    {
                        int colon = line.IndexOf(':');
                        if (colon < 0) continue;
                        string name = line.Substring(0, colon).Trim();
                        string value = line.Substring(colon + 1).Trim();
                        if (name.Equals("Sec-WebSocket-Key", StringComparison.OrdinalIgnoreCase))
                            key = value;
                        if (name.Equals("Upgrade", StringComparison.OrdinalIgnoreCase))
                            upgrade = value.Equals("websocket", StringComparison.OrdinalIgnoreCase);
                        if (name.Equals("Connection", StringComparison.OrdinalIgnoreCase))
                            foreach (string token in value.Split(','))
                                connection |= token.Trim().Equals("Upgrade", StringComparison.OrdinalIgnoreCase);
                        if (name.Equals("Sec-WebSocket-Version", StringComparison.OrdinalIgnoreCase))
                            version = value == "13";
                    }
                    if (count == header.Length || lines[0] != "GET /operator/ HTTP/1.1" ||
                        !upgrade || !connection || !version || key == null ||
                        Convert.FromBase64String(key).Length != 16)
                        return;
                    string accept;
                    using (SHA1 sha = SHA1.Create())
                        accept = Convert.ToBase64String(sha.ComputeHash(Encoding.ASCII.GetBytes(
                            key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11")));
                    byte[] response = Encoding.ASCII.GetBytes("HTTP/1.1 101 Switching Protocols\r\n" +
                        "Upgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: " +
                        accept + "\r\n\r\n");
                    await stream.WriteAsync(response, 0, response.Length, handshake.Token)
                        .ConfigureAwait(false);
                    using (WebSocket socket = WebSocket.CreateFromStream(
                        stream, true, null, TimeSpan.FromSeconds(30)))
                    {
                        clients.TryAdd(socket, 0);
                        await ServeClientAsync(socket, cancellation).ConfigureAwait(false);
                    }
                }
                catch (Exception error) when (error is IOException || error is SocketException ||
                    error is OperationCanceledException || error is FormatException ||
                    error is ObjectDisposedException || error is PlatformNotSupportedException)
                {
                    if (!cancellation.IsCancellationRequested)
                        errors.Enqueue($"Operator WebSocket handshake failed: {error.Message}");
                }
                finally
                {
                    connections.TryRemove(client, out _);
                }
            }
        }

        async Task ServeClientAsync(WebSocket socket, CancellationToken cancellation)
        {
            byte[] buffer = new byte[4096];
            try
            {
                while (!cancellation.IsCancellationRequested && socket.State == WebSocketState.Open)
                {
                    int length = 0;
                    WebSocketReceiveResult frame;
                    do
                    {
                        frame = await socket.ReceiveAsync(
                            new ArraySegment<byte>(buffer, length, buffer.Length - length),
                            cancellation).ConfigureAwait(false);
                        if (frame.MessageType == WebSocketMessageType.Close)
                        {
                            await socket.CloseOutputAsync(WebSocketCloseStatus.NormalClosure,
                                "closed", cancellation).ConfigureAwait(false);
                            return;
                        }
                        length += frame.Count;
                        if (frame.MessageType != WebSocketMessageType.Text ||
                            (length == buffer.Length && !frame.EndOfMessage))
                        {
                            await socket.CloseOutputAsync(WebSocketCloseStatus.InvalidMessageType,
                                "expected JSON text up to 4096 bytes", cancellation).ConfigureAwait(false);
                            return;
                        }
                    } while (!frame.EndOfMessage);

                    var request = new PendingCommand
                    {
                        json = new UTF8Encoding(false, true).GetString(buffer, 0, length),
                        cancellation = cancellation
                    };
                    pending.Enqueue(request);
                    using (cancellation.Register(() => request.completion.TrySetCanceled()))
                    {
                        string response = await request.completion.Task.ConfigureAwait(false);
                        byte[] encoded = Encoding.UTF8.GetBytes(response);
                        await socket.SendAsync(new ArraySegment<byte>(encoded),
                            WebSocketMessageType.Text, true, cancellation).ConfigureAwait(false);
                    }
                }
            }
            catch (Exception error) when (error is WebSocketException ||
                error is OperationCanceledException || error is ObjectDisposedException ||
                error is DecoderFallbackException)
            {
                if (!cancellation.IsCancellationRequested)
                    errors.Enqueue($"Operator WebSocket client disconnected: {error.Message}");
            }
            finally
            {
                clients.TryRemove(socket, out _);
                socket.Dispose();
            }
        }

        void Update()
        {
            while (errors.TryDequeue(out string error))
                Debug.LogWarning(error, this);
            while (pending.TryDequeue(out PendingCommand request))
            {
                if (request.cancellation.IsCancellationRequested)
                    request.completion.TrySetCanceled();
                else
                    request.completion.TrySetResult(HandleCommand(request.json));
            }
        }

        public string HandleCommand(string json)
        {
            var response = new Response();
            try
            {
                JObject payload = JObject.Parse(json);
                if (payload["command"]?.Type != JTokenType.String)
                    throw new ArgumentException("command is required");
                Command command = new Command
                {
                    command = (string)payload["command"],
                    id = payload["id"]?.Type == JTokenType.String ? (string)payload["id"] : null,
                    seed = runtime.Seed
                };
                if (command.command != "status")
                {
                    command.episode_id = ReadUnsigned(payload, "episode_id");
                    if (command.command == "start" || command.command == "select_target")
                    {
                        uint target = ReadUnsigned(payload, "target_index");
                        if (target > 3) throw new ArgumentException("target_index must be 0..3");
                        command.target_index = (int)target;
                    }
                    if (payload["seed"] != null || command.command == "set_seed")
                        command.seed = ReadUnsigned(payload, "seed");
                    if (command.command == "set_distractors")
                        command.enabled = ReadBool(payload, "enabled");
                }
                response.id = command.id;
                if (command.command == "status")
                    response.success = true;
                else if (command.episode_id != runtime.EpisodeId)
                    response.message = "episode_id does not match the current episode";
                else
                {
                    TriggerResponse result = command.command == "set_distractors"
                        ? runtime.SetTabletopDistractors(command.enabled)
                        : runtime.ExecuteOperatorCommand(
                            command.command, command.target_index, command.seed);
                    response.success = result.success;
                    response.message = result.message;
                }
            }
            catch (Exception error) when (error is ArgumentException || error is JsonException ||
                error is OverflowException || error is FormatException)
            {
                response.message = error.Message;
            }
            response.episode_id = runtime.EpisodeId;
            response.state = runtime.State.ToString().ToLowerInvariant();
            response.target_index = runtime.ActiveTargetIndex;
            response.seed = runtime.Seed;
            response.pause_requested = runtime.PauseRequested;
            response.delivery_completed = runtime.DeliveryCompleted;
            response.elapsed_sec = runtime.ElapsedTimeSeconds;
            if (runtime.ActiveTarget != null)
            {
                Vector3 position = runtime.ActiveTarget.transform.position;
                response.target_position_unity = new[] { position.x, position.y, position.z };
            }
            response.obstacle_layout_valid = runtime.ObstacleLayoutValid;
            response.obstacle_layout_attempts = runtime.ObstacleLayoutAttempts;
            Dictionary<string, float[]> obstaclePositions = runtime.CopyObstaclePositionsUnity();
            if (obstaclePositions.Count > 0)
            {
                response.obstacle_positions_unity = obstaclePositions;
            }
            response.tabletop_distractors_enabled = runtime.TabletopDistractorsEnabled;
            Dictionary<string, float[]> distractorPositions = runtime.CopyDistractorPositionsUnity();
            if (distractorPositions.Count > 0)
            {
                response.distractor_positions_unity = distractorPositions;
            }
            response.id = response.id ?? string.Empty;
            response.message = response.message ?? string.Empty;
            return JsonConvert.SerializeObject(response, Formatting.None);
        }

        static uint ReadUnsigned(JObject payload, string field)
        {
            JToken value = payload[field];
            if (value == null || value.Type != JTokenType.Integer ||
                !uint.TryParse(value.ToString(), out uint result))
                throw new ArgumentException(field + " must be an unsigned 32-bit integer");
            return result;
        }

        static bool ReadBool(JObject payload, string field)
        {
            JToken value = payload[field];
            if (value == null || value.Type != JTokenType.Boolean)
                throw new ArgumentException(field + " must be a boolean");
            return (bool)value;
        }

        void OnDisable()
        {
            StopListening();
        }

        void OnDestroy()
        {
            StopListening();
        }

        void StopListening()
        {
            shutdown?.Cancel();
            listener?.Stop();
            listener = null;
            IsListening = false;
            foreach (WebSocket socket in clients.Keys)
                socket.Abort();
            foreach (TcpClient client in connections.Keys)
                client.Dispose();
            while (pending.TryDequeue(out PendingCommand request))
                request.completion.TrySetCanceled();
            shutdown?.Dispose();
            shutdown = null;
        }
    }
}
