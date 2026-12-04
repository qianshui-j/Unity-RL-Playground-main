using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading.Tasks;
#if UNITY_5_3_OR_NEWER
using Unity.Profiling;
#endif
using static X02.Robotics.ROS2ZenohConnector.Zenoh.ZenohNative;

namespace X02.Robotics.ROS2ZenohConnector.Zenoh
{
    // Owns native resources only. The connection pumps callbacks on Unity's main
    // thread; native callbacks never call scene objects or deserialize messages.
    internal sealed class ZenohSession : IDisposable
    {
#if UNITY_5_3_OR_NEWER
        static readonly ProfilerMarker PumpMarker = new ProfilerMarker("Zenoh.Pump");
#endif
        readonly Owned session = new Owned(8, z_session_drop);
        readonly string id = Guid.NewGuid().ToString("N").TrimStart('0');
        readonly Dictionary<string, List<Owned>> registrations = new Dictionary<string, List<Owned>>();
        readonly Dictionary<string, Owned> publishers = new Dictionary<string, Owned>();
        readonly Dictionary<string, Subscription> subscriptions = new Dictionary<string, Subscription>();
        readonly ConcurrentQueue<Action> dispatch = new ConcurrentQueue<Action>();
        readonly ConcurrentQueue<Exception> errors = new ConcurrentQueue<Exception>();
        readonly HashSet<Request> requests = new HashSet<Request>();
        readonly object gate = new object();
        bool disposed;

        sealed class Subscription
        {
            internal volatile bool Active = true;
            internal volatile int Generation;
        }

        sealed class CallbackState
        {
            internal Action<IntPtr> Receive;
            internal Action Finished;
            internal ConcurrentQueue<Exception> Errors;
        }

        static readonly Callback receiveCallback = Receive;
        static readonly DropCallback dropCallback = Drop;

        internal ZenohSession(string endpoint)
        {
            if (IntPtr.Size != 8) throw new PlatformNotSupportedException("Zenoh requires a 64-bit Player.");
            if (string.IsNullOrEmpty(endpoint) || endpoint.IndexOfAny(new[] { '"', '\\', '\r', '\n' }) >= 0)
                throw new ArgumentException("Invalid Zenoh endpoint.", nameof(endpoint));
            using (var config = new Owned(2064, z_config_drop))
            {
                try
                {
                    Check(zc_config_from_str(config.Pointer,
                        $"{{id:\"{id}\",mode:\"client\",connect:{{endpoints:[\"{endpoint}\"]}},timestamping:{{enabled:true}},scouting:{{multicast:{{enabled:false}}}}}}"), "config");
                    Check(z_open(session.Pointer, config.Pointer, IntPtr.Zero), "open");
                }
                catch
                {
                    session.Dispose();
                    throw;
                }
            }
        }

        IntPtr Loan => z_session_loan(session.Pointer);

        internal bool IsConnected
        {
            get
            {
                lock (gate)
                {
                    if (disposed) return false;
                    bool found = false;
                    Closure closure = CreateClosure(_ => found = true);
                    Check(z_info_routers_zid(Loan, ref closure), "router status");
                    return found;
                }
            }
        }

        Closure CreateClosure(Action<IntPtr> receive, Action finished = null)
        {
            var handle = GCHandle.Alloc(new CallbackState { Receive = receive, Finished = finished, Errors = errors });
            return new Closure
            {
                Context = GCHandle.ToIntPtr(handle),
                Call = Marshal.GetFunctionPointerForDelegate(receiveCallback),
                Drop = Marshal.GetFunctionPointerForDelegate(dropCallback)
            };
        }

#if UNITY_5_3_OR_NEWER
        [AOT.MonoPInvokeCallback(typeof(Callback))]
#endif
        static void Receive(IntPtr value, IntPtr context)
        {
            var state = (CallbackState)GCHandle.FromIntPtr(context).Target;
            try { state.Receive(value); }
            catch (Exception error) { state.Errors.Enqueue(error); }
        }

#if UNITY_5_3_OR_NEWER
        [AOT.MonoPInvokeCallback(typeof(DropCallback))]
#endif
        static void Drop(IntPtr context)
        {
            var handle = GCHandle.FromIntPtr(context);
            var state = (CallbackState)handle.Target;
            try { state.Finished?.Invoke(); }
            catch (Exception error) { state.Errors.Enqueue(error); }
            finally { handle.Free(); }
        }

        internal void Pump()
        {
#if UNITY_5_3_OR_NEWER
            using (PumpMarker.Auto())
#endif
            {
                // Limit work per frame; a continuous sensor stream must not starve Unity.
                for (int i = 0; i < 256 && dispatch.TryDequeue(out Action action); ++i)
                    action();
                if (errors.TryDequeue(out Exception error))
                    throw new InvalidOperationException("Zenoh callback failed.", error);
            }
        }

        static Owned Key(string text)
        {
            var key = new Owned(32, z_keyexpr_drop);
            try { Check(z_keyexpr_from_str(key.Pointer, text), "key expression"); }
            catch { key.Dispose(); throw; }
            return key;
        }

        static Owned Bytes(byte[] payload)
        {
            var bytes = new Owned(40, z_bytes_drop);
            try { Check(z_bytes_copy_from_buf(bytes.Pointer, payload, (UIntPtr)payload.Length), "payload"); }
            catch { bytes.Dispose(); throw; }
            return bytes;
        }

        static byte[] CopyPayload(IntPtr bytes)
        {
            if (bytes == IntPtr.Zero) return Array.Empty<byte>();
            using (var slice = new Owned(32, z_slice_drop))
            {
                Check(z_bytes_to_slice(bytes, slice.Pointer), "read payload");
                IntPtr loan = z_slice_loan(slice.Pointer);
                ulong length = z_slice_len(loan).ToUInt64();
                if (length > 64 * 1024 * 1024) throw new InvalidOperationException("Zenoh payload exceeds 64 MiB.");
                var result = new byte[(int)length];
                Marshal.Copy(z_slice_data(loan), result, 0, result.Length);
                return result;
            }
        }

        Owned Announce(string kind, string topic, string type, int depth = 10, bool latch = false, bool reliable = true)
        {
            var token = new Owned(16, z_liveliness_token_drop);
            try
            {
                using (var key = Key(ZenohRosDiscovery.Token(id, kind, topic, type, depth, latch, reliable)))
                    Check(z_liveliness_declare_token(Loan, token.Pointer, z_keyexpr_loan(key.Pointer), IntPtr.Zero), "discovery token");
            }
            catch { token.Dispose(); throw; }
            return token;
        }

        internal void RegisterPublisher(string topic, string type, int depth, bool latch, bool reliable)
        {
            lock (gate)
            {
                ThrowIfDisposed();
                if (publishers.ContainsKey(topic)) return;
                var publisher = new Owned(248, ze_advanced_publisher_drop);
                try
                {
                    ze_advanced_publisher_options_default(out AdvancedPublisherOptions options);
                    options.Cache.Enabled = (byte)(latch ? 1 : 0);
                    options.Cache.MaxSamples = (UIntPtr)Math.Max(1, depth);
                    options.Detection = (byte)(latch ? 1 : 0);
                    options.Publisher.Express = 1;
                    string messageType = ZenohRosDiscovery.Type(type, false);
                    bool bulk = messageType == "sensor_msgs/msg/Image"
                        || messageType == "sensor_msgs/msg/CompressedImage"
                        || messageType == "sensor_msgs/msg/PointCloud2";
                    // Bulk frames must not fill the same Zenoh transmission
                    // queue as control feedback. Reliable control is not dropped
                    // silently when the image stream saturates its own queue.
                    options.Publisher.Priority = bulk ? PriorityDataLow : PriorityInteractiveHigh;
                    options.Publisher.CongestionControl =
                        !bulk && reliable ? CongestionBlock : CongestionDrop;
                    using (var key = Key(ZenohRosDiscovery.Key(topic)))
                        Check(ze_declare_advanced_publisher(Loan, publisher.Pointer, z_keyexpr_loan(key.Pointer), ref options), "publisher");
                    var token = Announce("MP", topic, type, depth, latch, reliable);
                    registrations.Add("MP" + topic, new List<Owned> { publisher, token });
                    publishers.Add(topic, publisher);
                }
                catch { publisher.Dispose(); throw; }
            }
        }

        internal void Publish(string topic, byte[] payload)
        {
            lock (gate)
            {
                ThrowIfDisposed();
                using (var bytes = Bytes(payload))
                    Check(ze_advanced_publisher_put(ze_advanced_publisher_loan(publishers[topic].Pointer), bytes.Pointer, IntPtr.Zero), "publish");
            }
        }

        internal void Subscribe(string topic, string type, Action<byte[]> callback, bool reliable = false,
            bool latch = false, int depth = 10)
        {
            lock (gate)
            {
                ThrowIfDisposed();
                if (registrations.ContainsKey("MS" + topic)) return;
                var subscriber = latch
                    ? new Owned(176, ze_advanced_subscriber_drop) : new Owned(56, z_subscriber_drop);
                var lifetime = new Subscription();
                try
                {
                    Closure closure = CreateClosure(sample =>
                    {
                        int generation = lifetime.Generation;
                        byte[] payload = CopyPayload(z_sample_payload(sample));
                        dispatch.Enqueue(() =>
                        {
                            if (lifetime.Active && lifetime.Generation == generation) callback(payload);
                        });
                    });
                    using (var key = Key(ZenohRosDiscovery.Key(topic)))
                    {
                        if (latch)
                        {
                            ze_advanced_subscriber_options_default(out AdvancedSubscriberOptions options);
                            options.History.Enabled = 1;
                            options.History.DetectLatePublishers = 1;
                            options.History.MaxSamples = (UIntPtr)Math.Max(1, depth);
                            Check(ze_declare_advanced_subscriber(Loan, subscriber.Pointer,
                                z_keyexpr_loan(key.Pointer), ref closure, ref options), "subscribe with history");
                        }
                        else
                            Check(z_declare_subscriber(Loan, subscriber.Pointer,
                                z_keyexpr_loan(key.Pointer), ref closure, IntPtr.Zero), "subscribe");
                    }
                    var token = Announce("MS", topic, type, depth, latch, reliable);
                    registrations.Add("MS" + topic, new List<Owned> { subscriber, token });
                    subscriptions.Add(topic, lifetime);
                }
                catch { subscriber.Dispose(); throw; }
            }
        }

        internal void RegisterServiceClient(string topic, string type)
        {
            lock (gate)
            {
                ThrowIfDisposed();
                if (!registrations.ContainsKey("SC" + topic))
                    registrations.Add("SC" + topic, new List<Owned> { Announce("SC", topic, type) });
            }
        }

        internal Task<byte[]> Call(string topic, byte[] payload, ulong timeoutMilliseconds)
        {
            lock (gate)
            {
                ThrowIfDisposed();
                var completion = new TaskCompletionSource<byte[]>(TaskCreationOptions.RunContinuationsAsynchronously);
                Closure closure = CreateClosure(reply =>
                {
                    if (z_reply_is_ok(reply))
                        completion.TrySetResult(CopyPayload(z_sample_payload(z_reply_ok(reply))));
                    else
                        completion.TrySetException(new InvalidOperationException($"Zenoh service {topic} returned an error."));
                }, () => completion.TrySetException(new TimeoutException($"Zenoh service {topic} completed without a reply.")));
                using (var key = Key(ZenohRosDiscovery.Key(topic)))
                using (var bytes = Bytes(payload))
                {
                    z_get_options_default(out GetOptions options);
                    options.Payload = bytes.Pointer;
                    options.TimeoutMilliseconds = timeoutMilliseconds;
                    options.Priority = PriorityInteractiveHigh;
                    options.CongestionControl = CongestionBlock;
                    Check(z_get(Loan, z_keyexpr_loan(key.Pointer), "", ref closure, ref options), "service request");
                }
                return completion.Task;
            }
        }

        internal void ImplementService(string topic, string type, Func<byte[], Task<byte[]>> handler)
        {
            lock (gate)
            {
                ThrowIfDisposed();
                if (registrations.ContainsKey("SS" + topic)) return;
                var queryable = new Owned(56, z_queryable_drop);
                try
                {
                    Closure closure = CreateClosure(query =>
                    {
                        var request = new Request(query, topic);
                        lock (requests) requests.Add(request);
                        dispatch.Enqueue(() => HandleRequest(request, handler));
                    });
                    z_queryable_options_default(out QueryableOptions options);
                    options.Complete = 1;
                    using (var key = Key(ZenohRosDiscovery.Key(topic)))
                        Check(z_declare_queryable(Loan, queryable.Pointer, z_keyexpr_loan(key.Pointer), ref closure, ref options), "service");
                    var token = Announce("SS", topic, type);
                    registrations.Add("SS" + topic, new List<Owned> { queryable, token });
                }
                catch { queryable.Dispose(); throw; }
            }
        }

        async void HandleRequest(Request request, Func<byte[], Task<byte[]>> handler)
        {
            try
            {
                if (!disposed) request.Reply(await handler(request.Payload));
            }
            catch (Exception error)
            {
                errors.Enqueue(error);
                request.Fail(error.Message);
            }
            finally
            {
                request.Dispose();
                lock (requests) requests.Remove(request);
            }
        }

        sealed class Request : IDisposable
        {
            readonly Owned query = new Owned(144, z_query_drop);
            readonly string topic;
            internal readonly byte[] Payload;

            internal Request(IntPtr loan, string topic)
            {
                this.topic = topic;
                z_query_clone(query.Pointer, loan);
                try { Payload = CopyPayload(z_query_payload(loan)); }
                catch { query.Dispose(); throw; }
            }

            internal void Reply(byte[] payload)
            {
                lock (query)
                {
                    if (query.Pointer == IntPtr.Zero) return;
                    using (var key = Key(ZenohRosDiscovery.Key(topic)))
                    using (var bytes = Bytes(payload))
                        Check(z_query_reply(z_query_loan(query.Pointer), z_keyexpr_loan(key.Pointer), bytes.Pointer, IntPtr.Zero), "reply");
                }
            }

            internal void Fail(string message)
            {
                lock (query)
                {
                    if (query.Pointer == IntPtr.Zero) return;
                    using (var bytes = Bytes(Encoding.UTF8.GetBytes(message)))
                        z_query_reply_err(z_query_loan(query.Pointer), bytes.Pointer, IntPtr.Zero);
                }
            }

            public void Dispose() { lock (query) query.Dispose(); }
        }

        internal void Remove(string kind, string topic)
        {
            lock (gate)
            {
                if (!registrations.TryGetValue(kind + topic, out List<Owned> resources)) return;
                if (kind == "MS" && subscriptions.TryGetValue(topic, out Subscription subscription))
                {
                    subscription.Active = false;
                    subscriptions.Remove(topic);
                }
                for (int i = resources.Count - 1; i >= 0; --i) resources[i].Dispose();
                registrations.Remove(kind + topic);
                if (kind == "MP") publishers.Remove(topic);
            }
        }

        internal void DiscardSubscriberMessages(string topic)
        {
            lock (gate)
                if (subscriptions.TryGetValue(topic, out Subscription subscription)) subscription.Generation++;
        }

        void ThrowIfDisposed()
        {
            if (disposed) throw new ObjectDisposedException(nameof(ZenohSession));
        }

        public void Dispose()
        {
            lock (gate)
            {
                if (disposed) return;
                disposed = true;
                foreach (Subscription subscription in subscriptions.Values) subscription.Active = false;
                subscriptions.Clear();
                foreach (var resources in registrations.Values)
                    for (int i = resources.Count - 1; i >= 0; --i) resources[i].Dispose();
                registrations.Clear();
                publishers.Clear();
                lock (requests)
                {
                    foreach (Request request in requests) request.Dispose();
                    requests.Clear();
                }
                session.Dispose();
                while (dispatch.TryDequeue(out _)) { }
            }
        }
    }
}
