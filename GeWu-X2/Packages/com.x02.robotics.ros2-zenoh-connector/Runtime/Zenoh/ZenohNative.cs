using System;
using System.Runtime.InteropServices;

namespace X02.Robotics.ROS2ZenohConnector.Zenoh
{
    // ABI pinned to the official zenoh-c 1.10.1 x86_64 builds, including
    // Z_FEATURE_UNSTABLE_API. Verified against both platform headers.
    internal static class ZenohNative
    {
        const string Library = "zenohc";
        internal const int CongestionBlock = 0;
        internal const int CongestionDrop = 1;
        internal const int PriorityInteractiveHigh = 2;
        internal const int PriorityDataLow = 6;
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void Callback(IntPtr value, IntPtr context);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate void DropCallback(IntPtr context);

        [StructLayout(LayoutKind.Sequential)]
        internal struct Closure
        {
            internal IntPtr Context;
            internal IntPtr Call;
            internal IntPtr Drop;
        }

        [StructLayout(LayoutKind.Sequential)]
        internal struct GetOptions
        {
            internal int Target, Consolidation;
            internal IntPtr Payload, Encoding;
            internal int CongestionControl;
            internal byte Express;
            internal int Destination, AcceptReplies, Priority;
            internal IntPtr SourceInfo, Attachment;
            internal ulong TimeoutMilliseconds;
            internal IntPtr CancellationToken;
        }

        [StructLayout(LayoutKind.Sequential)]
        internal struct QueryableOptions
        {
            internal byte Complete;
            internal int Origin;
        }

        [StructLayout(LayoutKind.Sequential)]
        internal struct PublisherOptions
        {
            internal IntPtr Encoding;
            internal int CongestionControl, Priority;
            internal byte Express;
            internal int Reliability, Destination;
        }

        [StructLayout(LayoutKind.Sequential)]
        internal struct CacheOptions
        {
            internal byte Enabled;
            internal UIntPtr MaxSamples;
            internal int CongestionControl, Priority;
            internal byte Express;
        }

        [StructLayout(LayoutKind.Sequential)]
        internal struct MissOptions
        {
            internal byte Enabled;
            internal int HeartbeatMode;
            internal ulong HeartbeatPeriod;
        }

        [StructLayout(LayoutKind.Sequential)]
        internal struct AdvancedPublisherOptions
        {
            internal PublisherOptions Publisher;
            internal CacheOptions Cache;
            internal MissOptions MissDetection;
            internal byte Detection;
            internal IntPtr Metadata;
        }

        [StructLayout(LayoutKind.Sequential)]
        internal struct SubscriberHistoryOptions
        {
            internal byte Enabled, DetectLatePublishers;
            internal UIntPtr MaxSamples;
            internal ulong MaxAgeMilliseconds;
        }

        [StructLayout(LayoutKind.Sequential)]
        internal struct SubscriberMissOptions
        {
            internal byte Enabled;
            internal ulong PeriodMilliseconds;
        }

        [StructLayout(LayoutKind.Sequential)]
        internal struct SubscriberRecoveryOptions
        {
            internal byte Enabled;
            internal SubscriberMissOptions MissDetection;
        }

        [StructLayout(LayoutKind.Sequential)]
        internal struct AdvancedSubscriberOptions
        {
            internal int AllowedOrigin;
            internal SubscriberHistoryOptions History;
            internal SubscriberRecoveryOptions Recovery;
            internal ulong QueryTimeoutMilliseconds;
            internal byte Detection;
            internal IntPtr Metadata;
        }

        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void ze_advanced_subscriber_options_default(out AdvancedSubscriberOptions options);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte ze_declare_advanced_subscriber(IntPtr session, IntPtr subscriber,
            IntPtr key, ref Closure callback, ref AdvancedSubscriberOptions options);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void ze_advanced_subscriber_drop(IntPtr subscriber);

        internal sealed class Owned : IDisposable
        {
            internal IntPtr Pointer { get; private set; }
            readonly Action<IntPtr> drop;

            internal Owned(int size, Action<IntPtr> drop)
            {
                Pointer = Marshal.AllocHGlobal(size);
                Marshal.Copy(new byte[size], 0, Pointer, size);
                this.drop = drop;
            }

            public void Dispose()
            {
                if (Pointer == IntPtr.Zero) return;
                drop?.Invoke(Pointer);
                Marshal.FreeHGlobal(Pointer);
                Pointer = IntPtr.Zero;
            }
        }

        internal static void Check(int result, string operation)
        {
            if (result < 0)
                throw new InvalidOperationException($"Zenoh {operation} failed ({result}).");
        }

        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte zc_config_from_str(IntPtr config, [MarshalAs(UnmanagedType.LPUTF8Str)] string json);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void z_config_drop(IntPtr config);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte z_open(IntPtr session, IntPtr config, IntPtr options);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr z_session_loan(IntPtr session);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void z_session_drop(IntPtr session);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte z_info_routers_zid(IntPtr session, ref Closure callback);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte z_keyexpr_from_str(IntPtr key, [MarshalAs(UnmanagedType.LPUTF8Str)] string text);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr z_keyexpr_loan(IntPtr key);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void z_keyexpr_drop(IntPtr key);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte z_bytes_copy_from_buf(IntPtr bytes, byte[] data, UIntPtr length);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void z_bytes_drop(IntPtr bytes);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte z_bytes_to_slice(IntPtr bytes, IntPtr slice);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr z_slice_loan(IntPtr slice);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr z_slice_data(IntPtr slice);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern UIntPtr z_slice_len(IntPtr slice);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void z_slice_drop(IntPtr slice);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte z_liveliness_declare_token(IntPtr session, IntPtr token, IntPtr key, IntPtr options);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void z_liveliness_token_drop(IntPtr token);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte z_declare_subscriber(IntPtr session, IntPtr subscriber, IntPtr key, ref Closure callback, IntPtr options);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void z_subscriber_drop(IntPtr subscriber);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr z_sample_payload(IntPtr sample);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void z_queryable_options_default(out QueryableOptions options);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte z_declare_queryable(IntPtr session, IntPtr queryable, IntPtr key, ref Closure callback, ref QueryableOptions options);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void z_queryable_drop(IntPtr queryable);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void z_query_clone(IntPtr destination, IntPtr query);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr z_query_loan(IntPtr query);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr z_query_payload(IntPtr query);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void z_query_drop(IntPtr query);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte z_query_reply(IntPtr query, IntPtr key, IntPtr payload, IntPtr options);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte z_query_reply_err(IntPtr query, IntPtr payload, IntPtr options);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void z_get_options_default(out GetOptions options);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte z_get(IntPtr session, IntPtr key, [MarshalAs(UnmanagedType.LPUTF8Str)] string parameters, ref Closure callback, ref GetOptions options);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        [return: MarshalAs(UnmanagedType.I1)]
        internal static extern bool z_reply_is_ok(IntPtr reply);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr z_reply_ok(IntPtr reply);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void ze_advanced_publisher_options_default(out AdvancedPublisherOptions options);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte ze_declare_advanced_publisher(IntPtr session, IntPtr publisher, IntPtr key, ref AdvancedPublisherOptions options);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr ze_advanced_publisher_loan(IntPtr publisher);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern sbyte ze_advanced_publisher_put(IntPtr publisher, IntPtr payload, IntPtr options);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void ze_advanced_publisher_drop(IntPtr publisher);
    }
}
