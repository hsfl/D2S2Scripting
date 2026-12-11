using System;
using System.Collections.Concurrent;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Net.Sockets;
using System.Text;
using System.Threading;

namespace D2S2.Testing
{
    public class SimGenClient
    {
        private const int Port = 15650;

        private TcpClient client;
        private NetworkStream stream;

        // Background thread that reads every SimGEN reply, so
        // unread replies never back up into SimGEN.
        private Thread readerThread;
        private volatile bool running;
        private volatile int lastStatus = -1;
        private long replyCount;

        // Replies with data or errors in them, for logging.
        public readonly ConcurrentQueue<string> Notable =
            new ConcurrentQueue<string>();

        // Optional progress log (set by the bridge).
        public Action<string> Log;

        // Newest status from any SimGEN reply.
        public int LastStatus
        {
            get { return lastStatus; }
        }

        public void Connect(string ipAddress)
        {
            client = new TcpClient();

            // Disable Nagle so MOTQs are not held back and
            // then sent in bursts.
            client.NoDelay = true;

            client.Connect(
                ipAddress,
                Port
            );

            stream = client.GetStream();

            // No ReadTimeout: the reader thread blocks in Read.
            stream.WriteTimeout = 5000;

            running = true;

            readerThread =
                new Thread(ReadLoop);

            readerThread.IsBackground = true;
            readerThread.Start();
        }


        public void Close()
        {
            running = false;

            if (stream != null)
            {
                stream.Close();
                stream = null;
            }

            if (client != null)
            {
                client.Close();
                client = null;
            }

            if (readerThread != null)
            {
                readerThread.Join(1000);
                readerThread = null;
            }
        }


        public void Send(string command)
        {
            if (stream == null)
            {
                throw new Exception(
                    "SimGEN connection is not open.");
            }

            byte[] data =
                Encoding.ASCII.GetBytes(command);

            stream.Write(
                data,
                0,
                data.Length
            );

            stream.Flush();
        }


        // Runs on the reader thread. Splits the byte stream
        // into replies, assuming each reply ends in </msg>.
        private void ReadLoop()
        {
            NetworkStream s =
                stream;

            byte[] buffer =
                new byte[4096];

            StringBuilder pending =
                new StringBuilder();

            try
            {
                while (running)
                {
                    int bytesRead =
                        s.Read(
                            buffer,
                            0,
                            buffer.Length
                        );

                    if (bytesRead <= 0)
                    {
                        return;
                    }

                    pending.Append(
                        Encoding.ASCII.GetString(
                            buffer,
                            0,
                            bytesRead
                        )
                    );

                    while (true)
                    {
                        string text =
                            pending.ToString();

                        int end =
                            text.IndexOf("</msg>");

                        if (end < 0)
                        {
                            // Fallback if replies are not
                            // wrapped in <msg>.
                            if (text.IndexOf("<msg>") < 0 &&
                                text.IndexOf("</status>") >= 0)
                            {
                                HandleReply(text);
                                pending.Length = 0;
                            }

                            break;
                        }

                        end += "</msg>".Length;

                        HandleReply(
                            text.Substring(0, end));

                        pending.Remove(0, end);
                    }
                }
            }
            catch (IOException)
            {
                // Connection closed.
            }
            catch (ObjectDisposedException)
            {
                // Connection closed.
            }
        }


        private void HandleReply(
            string reply)
        {
            int status;

            if (int.TryParse(
                    GetTag(reply, "status").Trim(),
                    NumberStyles.Integer,
                    CultureInfo.InvariantCulture,
                    out status))
            {
                lastStatus = status;
            }

            if (GetTag(reply, "data").Trim().Length > 0 ||
                reply.IndexOf("error", StringComparison.OrdinalIgnoreCase) >= 0)
            {
                Notable.Enqueue(reply.Trim());
            }

            Interlocked.Increment(
                ref replyCount);
        }


        private string GetTag(
            string text,
            string tag)
        {
            string start =
                "<" + tag + ">";

            string end =
                "</" + tag + ">";

            int startIndex =
                text.IndexOf(start);

            if (startIndex < 0)
            {
                return "";
            }

            startIndex +=
                start.Length;

            int endIndex =
                text.IndexOf(
                    end,
                    startIndex
                );

            if (endIndex < 0)
            {
                return "";
            }

            return text.Substring(
                startIndex,
                endIndex - startIndex
            );
        }


        public int GetStatus()
        {
            long before =
                Interlocked.Read(ref replyCount);

            Send("NULL\r");

            // Wait for a reply that arrived after the NULL.
            Stopwatch waited =
                Stopwatch.StartNew();

            while (Interlocked.Read(ref replyCount) == before)
            {
                if (waited.ElapsedMilliseconds > 5000)
                {
                    throw new Exception(
                        "No reply from SimGEN to NULL within 5 s " +
                        "(last status " + lastStatus + "). " +
                        "Check the SimGEN window for an error dialog.");
                }

                Thread.Sleep(5);
            }

            return lastStatus;
        }


        public void SetTriggerMode()
        {
            Send("TR,0\r");
        }


        public void SetStartTime(
            DateTime time)
        {
            DateTime start =
                time;

            int remainder =
                start.Second % 6;

            if (remainder != 0)
            {
                start =
                    start.AddSeconds(
                        6 - remainder
                    );
            }

            string month =
                start.ToString(
                    "MMM",
                    CultureInfo.InvariantCulture
                ).ToUpperInvariant();

            string timestamp =
                string.Format(
                    CultureInfo.InvariantCulture,

                    "{0:00}-{1}-{2:0000} " +
                    "{3:00}:{4:00}:{5:00}",

                    start.Day,
                    month,
                    start.Year,

                    start.Hour,
                    start.Minute,
                    start.Second
                );

            string command =
                "START_TIME," +
                timestamp +
                ",1 00:00:00\r";

            Send(command);
        }


        // Initial position of the remote vehicle. Must be sent
        // before the run, with timestamp "-". Without it SimGEN
        // stops with "Remote motion before initial position
        // has been specified".
        //
        // Latitude/longitude: degrees. Height: metres.
        public void SetInitialPosition(
            double latitudeDegrees,
            double longitudeDegrees,
            double height)
        {
            Send(
                string.Format(
                    CultureInfo.InvariantCulture,
                    "-,INIT_POS,v1_m1,{0:R},{1:R},{2:R}\r",
                    latitudeDegrees,
                    longitudeDegrees,
                    height
                )
            );
        }


        public void Arm()
        {
            Send("AR_NOWAIT\r");
        }


        public void Run()
        {
            Send("RU\r");
        }


        // "-,EN,1" ends the scenario immediately (format:
        // <timestamp>,EN[,<ending_type>...]).
        public void End()
        {
            Send("-,EN,1\r");
        }

        public void Rewind()
        {
            Send("RW\r");
        }


        public void WaitForStatus(
            int wantedStatus)
        {
            Stopwatch waited =
                Stopwatch.StartNew();

            while (true)
            {
                int status =
                    GetStatus();

                // Log replies with data/errors while waiting.
                string reply;

                while (Notable.TryDequeue(out reply))
                {
                    LogMessage(
                        "SimGEN reply: " +
                        reply);
                }

                if (status == wantedStatus)
                {
                    return;
                }

                // 7 = Ended: the run stopped (e.g. a fatal
                // error) and will never reach the wanted status.
                if (status == 7)
                {
                    throw new Exception(
                        "SimGEN ended while waiting for status " +
                        wantedStatus + ".");
                }

                if (waited.ElapsedMilliseconds > 60000)
                {
                    throw new Exception(
                        "SimGEN did not reach status " +
                        wantedStatus + " within 60 s (last status " +
                        status + ").");
                }

                Thread.Sleep(50);
            }
        }


        private void LogMessage(
            string message)
        {
            if (Log != null)
            {
                Log(message);
            }
        }


        // ----------------------------------------------------
        // MOTQ
        //
        // Position:
        //   WGS84 ECEF, metres
        //
        // Velocity:
        //   WGS84 ECEF, metres/second
        //
        // Quaternion:
        //   q0 = scalar
        //   q1 = X
        //   q2 = Y
        //   q3 = Z
        //
        // The quaternion describes vehicle attitude relative
        // to the local geodetic NED frame.
        //
        // Acceleration:
        //   WGS84 ECEF, metres/second^2
        //
        // Jerk is currently set to zero.
        // Angular-rate fields are omitted from the end.
        // ----------------------------------------------------
        public void SendMotionQuaternion(
            double elapsedSeconds,

            double x,
            double y,
            double z,

            double vx,
            double vy,
            double vz,

            double ax,
            double ay,
            double az,

            double q0,
            double q1,
            double q2,
            double q3)
        {
            long totalMilliseconds =
                (long)Math.Round(
                    elapsedSeconds * 1000.0);

            int milliseconds =
                (int)(
                    totalMilliseconds % 1000);

            long totalSeconds =
                totalMilliseconds / 1000;

            int seconds =
                (int)(
                    totalSeconds % 60);

            long totalMinutes =
                totalSeconds / 60;

            int minutes =
                (int)(
                    totalMinutes % 60);

            long hours =
                totalMinutes / 60;


            string motionTime =
                string.Format(
                    CultureInfo.InvariantCulture,

                    "{0:00}:{1:00}:{2:00}.{3:000}",

                    hours,
                    minutes,
                    seconds,
                    milliseconds
                );


            // MOTQ requires acceleration and jerk fields
            // before the quaternion. For now we explicitly
            // send zero for jerk.
            string command =
                string.Format(
                    CultureInfo.InvariantCulture,

                    "{0},MOTQ,v1_m1," +

                    // ECEF position
                    "{1:R},{2:R},{3:R}," +

                    // ECEF velocity
                    "{4:R},{5:R},{6:R}," +

                    // ECEF acceleration
                    "{7:R},{8:R},{9:R}," +

                    // ECEF jerk
                    "0,0,0," +

                    // Quaternion
                    "{10:R},{11:R},{12:R},{13:R}\r",

                    motionTime,

                    x,
                    y,
                    z,

                    vx,
                    vy,
                    vz,

                    ax,
                    ay,
                    az,

                    q0,
                    q1,
                    q2,
                    q3
                );


            Send(command);
        }
    }
}