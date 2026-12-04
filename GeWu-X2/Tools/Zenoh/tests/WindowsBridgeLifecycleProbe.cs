using System;
using System.IO;
using System.Net;
using System.Net.Sockets;
using X02.Robotics.ROS2ZenohConnector.Zenoh;

internal static class WindowsBridgeLifecycleProbe
{
    public static int Main(string[] args)
    {
        try
        {
            var listener = new TcpListener(IPAddress.Loopback, 17449);
            listener.Start();
            try
            {
                try
                {
                    using (ZenohBridgeProcess.Start(args[0], "127.0.0.1", 17449))
                        throw new Exception("Occupied port was accepted.");
                }
                catch (SocketException) { Console.WriteLine("PASS occupied port rejected."); }
            }
            finally { listener.Stop(); }

            try
            {
                using (ZenohBridgeProcess.Start(Path.Combine(args[0], "missing"), "127.0.0.1", 17449))
                    throw new Exception("Missing executable was accepted.");
            }
            catch (System.ComponentModel.Win32Exception)
            {
                Console.WriteLine("PASS missing native executable rejected.");
            }

            using (var bridge = ZenohBridgeProcess.Start(args[0], "127.0.0.1", 17449))
            {
                bridge.WaitUntilReady().GetAwaiter().GetResult();
                Console.WriteLine("NATIVE_BRIDGE_READY");
                Console.ReadLine();
            }
            Console.WriteLine("PASS graceful native bridge cleanup.");
            return 0;
        }
        catch (Exception error)
        {
            Console.Error.WriteLine(error);
            return 1;
        }
    }
}
