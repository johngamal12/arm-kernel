// CAN <-> TCP gateway for Renode (replaces the Linux-only SocketCAN bridge, so it works on Windows).
// It is a node on a CANHub. Frames the firmware sends are queued with the virtual time they arrived;
// a client (the Python bridge) drains them and injects frames over a plain-text TCP protocol on 127.0.0.1.
//   Usage (monitor / .resc):  include @platform/CanGateway.cs
//                             machine CreateCanGateway "canGw" 5555
//                             canGw Attach sysbus.fdcan1          (repeat for more controllers)
//   The gateway talks to the controllers directly, not through a CANHub: Renode's hub schedules deliveries in the
//   time domain and drops frames that arrive while the machine is paused, which is exactly when a lock-step bridge injects.
//   Frames from an attached controller are queued with their virtual time; frames from the client go to every attached controller.
//   Protocol (one request per line, replies end with \n):
//     INJ <id_hex> <ext 0|1> <data_hex>   -> OK            deliver a frame to the machine, synchronously
//     DRAIN                               -> N <count>     then <count> lines: F <t_us> <id_hex> <ext> <data_hex>
//     PEEK                                -> N <count>     number of queued frames, queue untouched
//     SYNC <period_us>                    -> OK            lock-step mode: from now on the EMULATION is paused every <period_us> of virtual
//                                                          time and the gateway sends  TICK <t_us> <n>  followed by n  F ...  lines (frames
//                                                          the firmware sent since the last tick). The client answers with any number of
//                                                          INJ <id_hex> <ext> <data_hex>  lines (no reply to each) and then  GO  (continue)
//                                                          or  STOP  (leave lock-step mode, reply OK). Start the machine with the monitor
//                                                          command  start  and end it with  pause. No RunFor round trips, so it runs at
//                                                          full emulation speed between ticks.
//     QUIT                                -> BYE
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.CAN;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals;
using Antmicro.Renode.Peripherals.Network;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.CAN
{
    public class CanGateway : ICAN, IDisposable
    {
        public CanGateway(int port)
        {
            listener = new TcpListener(IPAddress.Loopback, port);
            listener.Start();
            acceptThread = new Thread(AcceptLoop) { IsBackground = true, Name = "CanGateway" };
            acceptThread.Start();
            this.Log(LogLevel.Info, "CAN gateway listening on 127.0.0.1:{0}", port);
        }

        public IMachine Machine { get; set; }

        public event Action<CANMessageFrame> FrameSent;

        // Monitor command: canGw Attach sysbus.fdcan1
        public void Attach(ICAN controller)
        {
            lock(sync) { if(targets.Contains(controller)) return; targets.Add(controller); }
            controller.FrameSent += OnFrameReceived;           // what the firmware transmits ends up in our queue
        }

        // A frame appeared on the bus (the firmware sent it).
        public void OnFrameReceived(CANMessageFrame frame)
        {
            long t = -1;
            try { t = (long)EmulationManager.Instance.CurrentEmulation.MasterTimeSource.ElapsedVirtualTime.TotalMicroseconds; } catch (Exception) { }
            var line = string.Format(CultureInfo.InvariantCulture, "F {0} {1:X} {2} {3}", t, frame.Id, frame.ExtendedFormat ? 1 : 0, ToHex(frame.Data));
            lock(sync) { outbox.Enqueue(line); }
        }

        public void Reset() { lock(sync) { outbox.Clear(); } }

        public void Dispose()
        {
            stop = true;
            try { listener.Stop(); } catch (Exception) { }
        }

        private void AcceptLoop()
        {
            while(!stop)
            {
                TcpClient client = null;
                try { client = listener.AcceptTcpClient(); } catch (Exception) { return; }
                try { Serve(client); } catch (Exception e) { this.Log(LogLevel.Warning, "client error: {0}", e.Message); }
                finally { try { client.Close(); } catch (Exception) { } }
            }
        }

        private void Serve(TcpClient client)
        {
            client.NoDelay = true;
            var stream = client.GetStream();
            var reader = new StreamReader(stream, Encoding.ASCII);
            var writer = new StreamWriter(stream, new ASCIIEncoding()) { NewLine = "\n", AutoFlush = true };
            string req;
            while((req = reader.ReadLine()) != null)
            {
                var p = req.Trim().Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
                if(p.Length == 0) continue;
                switch(p[0].ToUpperInvariant())
                {
                    case "INJ":
                        try { InjectFrame(p); writer.WriteLine("OK"); }
                        catch (Exception e) { writer.WriteLine("ERR " + e.Message.Replace('\n', ' ')); }
                        break;
                    case "SYNC":
                        if(Machine == null) { writer.WriteLine("ERR gateway has no machine"); break; }
                        syncPeriodUs = ulong.Parse(p[1], CultureInfo.InvariantCulture);
                        syncReader = reader; syncWriter = writer;
                        stream.ReadTimeout = 60000;                       // a dead client must not freeze the emulation forever
                        syncDone = new ManualResetEventSlim(false);
                        writer.WriteLine("OK");
                        Machine.ScheduleAction(TimeInterval.FromMicroseconds(syncPeriodUs), SyncTick, "canGwSync");
                        syncDone.Wait();                                  // the tick handler owns the stream until the session ends
                        stream.ReadTimeout = System.Threading.Timeout.Infinite;
                        break;
                    case "DRAIN":
                        string[] lines;
                        lock(sync) { lines = outbox.ToArray(); outbox.Clear(); }
                        writer.WriteLine("N " + lines.Length);
                        foreach(var l in lines) writer.WriteLine(l);
                        break;
                    case "PEEK":
                        int n; lock(sync) { n = outbox.Count; }
                        writer.WriteLine("N " + n);
                        break;
                    case "QUIT":
                        writer.WriteLine("BYE");
                        return;
                    default:
                        writer.WriteLine("ERR unknown command");
                        break;
                }
            }
        }

        private void InjectFrame(string[] p)
        {
            var id = uint.Parse(p[1], NumberStyles.HexNumber, CultureInfo.InvariantCulture);
            var ext = p[2] == "1";
            var data = ParseHex(p.Length > 3 ? p[3] : "");
            var frame = new CANMessageFrame(id, data, ext, false, false, false);
            ICAN[] list; lock(sync) { list = targets.ToArray(); }
            if(list.Length == 0 && FrameSent == null) throw new InvalidOperationException("no controller attached (canGw Attach sysbus.fdcan1)");
            foreach(var t in list) t.OnFrameReceived(frame);     // synchronous: done before the reply
            var handler = FrameSent;                              // only used when the gateway sits on a CANHub
            if(handler != null) handler(frame);
        }

        // Runs on the emulation thread at every lock-step tick; blocks until the client says GO.
        private void SyncTick(TimeInterval unused)
        {
            if(syncDone == null || syncDone.IsSet) return;
            try
            {
                long t = (long)EmulationManager.Instance.CurrentEmulation.MasterTimeSource.ElapsedVirtualTime.TotalMicroseconds;
                string[] lines; lock(sync) { lines = outbox.ToArray(); outbox.Clear(); }
                var sb = new StringBuilder();
                sb.Append("TICK ").Append(t).Append(' ').Append(lines.Length).Append('\n');
                foreach(var l in lines) sb.Append(l).Append('\n');
                syncWriter.Write(sb.ToString()); syncWriter.Flush();
                string line;
                while((line = syncReader.ReadLine()) != null)
                {
                    var p = line.Trim().Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
                    if(p.Length == 0) continue;
                    var cmd = p[0].ToUpperInvariant();
                    if(cmd == "GO") break;
                    if(cmd == "INJ") { InjectFrame(p); continue; }
                    if(cmd == "STOP") { syncWriter.WriteLine("OK"); syncDone.Set(); return; }
                }
                if(line == null) { syncDone.Set(); return; }
                Machine.ScheduleAction(TimeInterval.FromMicroseconds(syncPeriodUs), SyncTick, "canGwSync");
            }
            catch (Exception e)
            {
                this.Log(LogLevel.Error, "lock-step session ended: {0}", e.Message);
                syncDone.Set();
            }
        }

        private static string ToHex(byte[] data)
        {
            var sb = new StringBuilder();
            if(data != null) foreach(var b in data) sb.Append(b.ToString("X2", CultureInfo.InvariantCulture));
            return sb.ToString();
        }

        private static byte[] ParseHex(string s)
        {
            if(s.Length % 2 != 0) throw new ArgumentException("odd number of hex digits");
            var b = new byte[s.Length / 2];
            for(var i = 0; i < b.Length; i++) b[i] = byte.Parse(s.Substring(2 * i, 2), NumberStyles.HexNumber, CultureInfo.InvariantCulture);
            return b;
        }

        private readonly TcpListener listener;
        private readonly Thread acceptThread;
        private readonly List<ICAN> targets = new List<ICAN>();
        private readonly Queue<string> outbox = new Queue<string>();
        private readonly object sync = new object();
        private volatile bool stop;
        private ulong syncPeriodUs;
        private StreamReader syncReader;
        private StreamWriter syncWriter;
        private ManualResetEventSlim syncDone;
    }

    public static class CanGatewayExtensions
    {
        public static void CreateCanGateway(this IMachine machine, string name, int port = 5555)
        {
            var gateway = new CanGateway(port) { Machine = machine };
            machine.RegisterAsAChildOf(machine.SystemBus, gateway, NullRegistrationPoint.Instance);
            machine.SetLocalName(gateway, name);
        }
    }
}
