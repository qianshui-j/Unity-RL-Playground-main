using System;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;
using X02.Robotics.ROS2ZenohConnector.Zenoh;

// Compiled with the production transport sources to exercise the pinned native ABI.
internal static class NativeRosProbe
{
    static byte[] Cdr(params long[] values)
    {
        byte[] payload = new byte[4 + values.Length * 8];
        payload[1] = 1;
        for (int i = 0; i < values.Length; ++i)
            Array.Copy(BitConverter.GetBytes(values[i]), 0, payload, 4 + i * 8, 8);
        return payload;
    }

    public static int Main(string[] args)
    {
        ZenohBridgeProcess bridge = null;
        try
        {
            using (bridge = ZenohBridgeProcess.Start(args[0], "127.0.0.1", 17448))
            {
                bridge.WaitUntilReady().GetAwaiter().GetResult();
                using (var session = new ZenohSession("tcp/127.0.0.1:17448"))
                {
                    bool received = false;
                    bool served = false;
                    var clock = Stopwatch.StartNew();
                    double firstRosSample = double.PositiveInfinity;
                    session.Subscribe("/x02_zenoh/to_unity", "std_msgs/Int32",
                        bytes =>
                        {
                            received = BitConverter.ToInt32(bytes, 4) == 43;
                            firstRosSample = Math.Min(firstRosSample, clock.Elapsed.TotalSeconds);
                        }, reliable: true);
                    session.RegisterPublisher("/x02_zenoh/from_unity", "std_msgs/Int32", 1, false, true);
                    session.RegisterPublisher("/x02_zenoh/latched", "std_msgs/Int32", 1, true, true);
                    session.ImplementService("/x02_zenoh/unity_add", "example_interfaces/AddTwoInts", bytes =>
                    {
                        long sum = BitConverter.ToInt64(bytes, 4) + BitConverter.ToInt64(bytes, 12);
                        served = sum == 42;
                        return Task.FromResult(Cdr(sum));
                    });
                    session.RegisterServiceClient("/x02_zenoh/ros_add", "example_interfaces/AddTwoInts");
                    session.Publish("/x02_zenoh/latched", new byte[] { 0, 1, 0, 0, 99, 0, 0, 0 });
                    Console.WriteLine("PROBE_READY");
                    Task<byte[]> response = null;
                    while (clock.Elapsed.TotalSeconds < 35)
                    {
                        bridge.CheckAlive();
                        session.Pump();
                        session.Publish("/x02_zenoh/from_unity", new byte[] { 0, 1, 0, 0, 42, 0, 0, 0 });
                        // Topic and service discovery arrive independently. As in the
                        // upstream integration tests, allow service routes to settle.
                        if (received && clock.Elapsed.TotalSeconds - firstRosSample >= 2 && response == null)
                            response = session.Call("/x02_zenoh/ros_add", Cdr(19, 23), 10000);
                        if (received && served && response != null && response.IsCompleted)
                        {
                            if (BitConverter.ToInt64(response.GetAwaiter().GetResult(), 4) != 42)
                                throw new Exception("ROS service returned the wrong sum.");
                            var missing = session.Call("/x02_zenoh/missing", Cdr(), 300);
                            try
                            {
                                missing.GetAwaiter().GetResult();
                                throw new Exception("Missing service unexpectedly succeeded.");
                            }
                            catch (TimeoutException) { }
                            Console.WriteLine("PASS native C#: DDS topics, service client/server, missing-service timeout.");
                            return 0;
                        }
                        Thread.Sleep(50);
                    }
                    throw new TimeoutException($"DDS exchange incomplete: received={received}, served={served}, response={response?.Status}\n{bridge.ReadDiagnostics()}");
                }
            }
        }
        catch (Exception error)
        {
            Console.Error.WriteLine(error);
            Console.Error.WriteLine(bridge?.ReadDiagnostics());
            return 1;
        }
    }
}
