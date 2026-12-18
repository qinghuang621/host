using System.IO.Ports;

namespace GamepadSpeedController
{
    /// <summary>一帧 Neo 位姿遥测（0x01，5 Hz）。协议见 CrawlerBot-ROS2/docs/Neo数传协议.md §3.1。</summary>
    public class NeoFrame
    {
        public byte Seq;                // 0~255 循环递增，用于丢帧统计
        // ---- flags 位域 ----
        public bool Valid;              // bit0：位置/朝向/距离可用
        public bool Active;             // bit1：已设起点，正在巡检
        public bool NewOrigin;          // bit2：坐标系被替换，旧轨迹不能续接
        public bool Partial;            // bit3：段内发生过定位中断
        public bool AxesBody;           // bit4：1=起点车体轴 0=镜头轴/IMU 原始轴
        // ---- 状态与位姿 ----
        public byte State;              // 0=offline 1=connecting 2=waiting 3=valid 4=error
        public byte Segment;            // 轨迹分段号，失锁/复位后递增
        public double Xm, Ym, Zm;       // 起点坐标系坐标（m，X 前 Y 左 Z 上）
        public double YawDeg;           // 朝向角（-180~+180°，逆时针为正）
        public double DistanceM;        // 到起点三维直线距离（m）
        public double MetersM;          // 本次巡检累计行程（m）
        public int Confidence = -1;     // 0~100；255 → -1（未知）

        public static string StateText(byte s) => s switch
        {
            0 => "离线",
            1 => "连接中",
            2 => "等待定位",
            3 => "定位有效",
            4 => "设备异常",
            _ => $"未知({s})",
        };
    }

    /// <summary>一帧 Neo 状态扩展（0x02，1 Hz）。协议见 Neo数传协议.md §3.2。</summary>
    public class NeoStatus
    {
        public byte Seq;
        public byte VioState;           // 0=stopped 1=starting 2=running 3=stopping 4=restarting 5=未知
        public byte Tracking;           // 0=invalid 1=initializing 2=valid 3=未知
        public bool CalibrationRequired; // alarm bit0：相机-IMU 标定缺失/失效
        public bool Warning;             // alarm bit1：其他非致命警告
        public bool Error;               // alarm bit2：板端 VIO 错误
        public int AgeMs = -1;           // 最新位姿样本年龄；-1 = 未知（65535）
        public int Landmarks;            // 当前环境点数量（体素去重后，≤3200）

        public static string VioStateText(byte v) => v switch
        {
            0 => "已停止",
            1 => "启动中",
            2 => "运行中",
            3 => "停止中",
            4 => "重启中",
            _ => "未知",
        };

        public static string TrackingText(byte t) => t switch
        {
            0 => "跟踪丢失",
            1 => "初始化中",
            2 => "跟踪有效",
            _ => "未知",
        };
    }

    /// <summary>
    /// Neo 数传帧解析器（车端 → 地面站，单向）。
    ///
    /// 发送节奏（协议 §1）：0x01 按 5 Hz 采样，攒 2 帧合并成一次串口写入（0.4 s/包）；
    /// 0x02 约 1.2 s 一帧，附在同一包内。**一次 read 可能包含 2~3 个完整帧**，
    /// 解析器是逐字节状态机，一次 Feed 会连续处理完所有完整帧。
    ///
    /// 帧结构：AA 55 | type | seq | len | payload(len) | crc16(小端)
    ///   0x01：len=18，总长 25；0x02：len=7，总长 14。seq 每种帧各自独立计数。
    /// CRC16-Modbus：多项式 0xA001（反向 0x8005）、初值 0xFFFF，
    /// 范围 = type~payload 末尾（共 3+len 字节，不含 AA 55）。
    ///
    /// 逐字节状态机：丢字节 / 错位后靠 AA 55 重新同步。
    /// 与串口解耦，便于离线用样例帧回归测试。
    /// </summary>
    public class NeoFrameParser
    {
        public const int LinkTimeoutMs = 1000;  // 位姿帧 5 Hz，协议建议 1 秒无完整帧判链路中断
        public const int PosePayloadLen = 18;
        public const int StatusPayloadLen = 7;
        public const int PoseFrameLen = PosePayloadLen + 7;     // 25
        public const int StatusFrameLen = StatusPayloadLen + 7; // 14

        private enum Rx { H1, H2, Type, Seq, Len, Body }
        private Rx _st = Rx.H1;
        private readonly byte[] _buf = new byte[3 + 255 + 2];   // type..payload..crc，最大 260
        private int _pos;
        private byte _type;
        private int _len;
        private int _poseSeq = -1, _statusSeq = -1;

        // ---- 最近一帧（后台线程写、UI 线程读，读写都走 Gate）----
        public readonly object Gate = new();
        public NeoFrame LastPose = new();
        public NeoStatus LastStatus = new();
        public byte[] LastPoseFrame = Array.Empty<byte>();
        public byte[] LastStatusFrame = Array.Empty<byte>();
        public DateTime LastPoseAt = DateTime.MinValue;
        public DateTime LastStatusAt = DateTime.MinValue;

        public int LastPoseSeq => _poseSeq;
        public int LastStatusSeq => _statusSeq;

        // ---- 统计 ----
        public long TotalBytes;
        public long ValidPoseFrames;
        public long ValidStatusFrames;
        public long BadCrc;
        public long BadType;       // 帧头对但 type 非法 / len 与 type 不匹配
        public long PoseSeqLoss;   // 0x01 seq 不连续累计（u8 回绕感知）
        public long StatusSeqLoss; // 0x02 seq 不连续累计

        private readonly byte[] _rawRing = new byte[512];
        private int _rawWritePos;

        public bool IsLinkLost
        {
            get
            {
                if (LastPoseAt == DateTime.MinValue) return false;
                return (DateTime.UtcNow - LastPoseAt).TotalMilliseconds > LinkTimeoutMs;
            }
        }

        public void Feed(byte[] data, int count)
        {
            for (int i = 0; i < count; i++) Feed(data[i]);
        }

        /// <summary>逐字节状态机：AA → 55 → type → seq → len → payload+crc。</summary>
        public void Feed(byte b)
        {
            TotalBytes++;
            _rawRing[_rawWritePos] = b;
            _rawWritePos = (_rawWritePos + 1) % _rawRing.Length;

            switch (_st)
            {
                case Rx.H1:
                    if (b == 0xAA) _st = Rx.H2;
                    break;

                case Rx.H2:
                    if (b == 0x55)
                    {
                        _st = Rx.Type;
                    }
                    else
                    {
                        // AA 后不是 55：这个 AA 作废；若 b 本身是 AA（AA AA 55…）可续接
                        _st = b == 0xAA ? Rx.H2 : Rx.H1;
                    }
                    break;

                case Rx.Type:
                    _type = b;
                    _len = b switch
                    {
                        0x01 => PosePayloadLen,
                        0x02 => StatusPayloadLen,
                        _ => -1,
                    };
                    if (_len < 0) { BadType++; Resync(b); return; }
                    _buf[0] = b;
                    _pos = 1;
                    _st = Rx.Seq;
                    break;

                case Rx.Seq:
                    _buf[1] = b;
                    _pos = 2;
                    _st = Rx.Len;
                    break;

                case Rx.Len:
                    if (b != _len) { BadType++; Resync(b); return; }
                    _buf[2] = b;
                    _pos = 3;
                    _st = Rx.Body;
                    break;

                case Rx.Body:
                    _buf[_pos++] = b;
                    int total = 3 + _len + 2;
                    if (_pos < total) return;

                    _st = Rx.H1;
                    ushort crcGot = (ushort)(_buf[total - 2] | (_buf[total - 1] << 8));
                    if (Crc16Modbus(_buf, 0, total - 2) != crcGot) { BadCrc++; return; }

                    Publish(_buf, total);
                    break;
            }
        }

        /// <summary>同步失败后重新对齐：当前字节若是 AA，可能是新帧头的第一个字节。</summary>
        private void Resync(byte b) => _st = b == 0xAA ? Rx.H2 : Rx.H1;

        private void Publish(byte[] buf, int total)
        {
            int seq = buf[1];
            var raw = new byte[total + 2];
            raw[0] = 0xAA;
            raw[1] = 0x55;
            Buffer.BlockCopy(buf, 0, raw, 2, total);

            if (_type == 0x01)
            {
                PoseSeqLoss += CountLoss(ref _poseSeq, seq);
                ValidPoseFrames++;
                var f = ParsePose(buf);
                f.Seq = (byte)seq;
                lock (Gate)
                {
                    LastPose = f;
                    LastPoseFrame = raw;
                    LastPoseAt = DateTime.UtcNow;
                }
            }
            else
            {
                StatusSeqLoss += CountLoss(ref _statusSeq, seq);
                ValidStatusFrames++;
                var s = ParseStatus(buf);
                s.Seq = (byte)seq;
                lock (Gate)
                {
                    LastStatus = s;
                    LastStatusFrame = raw;
                    LastStatusAt = DateTime.UtcNow;
                }
            }
        }

        /// <summary>u8 seq 不连续 → 丢帧数；按 256 回绕取最短方向，跳变 &gt;128 视为复位不计数。</summary>
        private static int CountLoss(ref int last, int seq)
        {
            int loss = 0;
            if (last >= 0)
            {
                int delta = (seq - last + 256) % 256;
                if (delta > 1 && delta < 128) loss = delta - 1;
            }
            last = seq;
            return loss;
        }

        /// <summary>0x01 payload → NeoFrame（全部小端）。</summary>
        private static NeoFrame ParsePose(byte[] buf)
        {
            // buf: [0]=type [1]=seq [2]=len [3]=flags [4]=state [5]=segment
            //      [6..7]=x [8..9]=y [10..11]=z [12..13]=yaw [14..15]=dist [16..19]=meters [20]=conf
            var f = new NeoFrame
            {
                Valid = (buf[3] & 0x01) != 0,
                Active = (buf[3] & 0x02) != 0,
                NewOrigin = (buf[3] & 0x04) != 0,
                Partial = (buf[3] & 0x08) != 0,
                AxesBody = (buf[3] & 0x10) != 0,
                State = buf[4],
                Segment = buf[5],
                Xm = S16(buf, 6) / 100.0,
                Ym = S16(buf, 8) / 100.0,
                Zm = S16(buf, 10) / 100.0,
                DistanceM = U16(buf, 14) / 100.0,
                MetersM = U32(buf, 16) / 100.0,
                Confidence = buf[20] == 255 ? -1 : buf[20],
            };
            // yaw 0.01°，int16 在 ±327.68° 回绕 → 归一化到 -180~+180（协议 §4）
            double yaw = S16(buf, 12) * 0.01;
            f.YawDeg = ((yaw + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
            return f;
        }

        /// <summary>0x02 payload → NeoStatus（全部小端）。</summary>
        private static NeoStatus ParseStatus(byte[] buf)
        {
            // buf: [3]=vio_state [4]=tracking [5]=alarm [6..7]=age_ms [8..9]=landmarks
            byte alarm = buf[5];
            int age = U16(buf, 6);
            return new NeoStatus
            {
                VioState = buf[3],
                Tracking = buf[4],
                CalibrationRequired = (alarm & 0x01) != 0,
                Warning = (alarm & 0x02) != 0,
                Error = (alarm & 0x04) != 0,
                AgeMs = age == 0xFFFF ? -1 : age,
                Landmarks = U16(buf, 8),
            };
        }

        private static short S16(byte[] b, int off) =>
            (short)(b[off] | (b[off + 1] << 8));

        private static ushort U16(byte[] b, int off) =>
            (ushort)(b[off] | (b[off + 1] << 8));

        private static uint U32(byte[] b, int off) =>
            (uint)(b[off] | (b[off + 1] << 8) | (b[off + 2] << 16) | (b[off + 3] << 24));

        /// <summary>Modbus CRC16（多项式 0xA001 反向、初值 0xFFFF）。</summary>
        public static ushort Crc16Modbus(byte[] data, int off, int len)
        {
            ushort crc = 0xFFFF;
            for (int i = off; i < off + len; i++)
            {
                crc ^= data[i];
                for (int k = 0; k < 8; k++)
                    crc = (crc & 1) != 0 ? (ushort)((crc >> 1) ^ 0xA001) : (ushort)(crc >> 1);
            }
            return crc;
        }

        public void Reset()
        {
            TotalBytes = ValidPoseFrames = ValidStatusFrames = BadCrc = BadType = 0;
            PoseSeqLoss = StatusSeqLoss = 0;
            _poseSeq = _statusSeq = -1;
            lock (Gate)
            {
                LastPose = new NeoFrame();
                LastStatus = new NeoStatus();
                LastPoseFrame = Array.Empty<byte>();
                LastStatusFrame = Array.Empty<byte>();
                LastPoseAt = DateTime.MinValue;
                LastStatusAt = DateTime.MinValue;
            }
            _rawWritePos = 0;
            _st = Rx.H1;
            _pos = 0;
        }

        /// <summary>原始字节 hex dump（最近 N 字节，排障用）。</summary>
        public string DumpRaw(int max)
        {
            int total = Math.Min(max, _rawRing.Length);
            var sb = new System.Text.StringBuilder();
            for (int i = 0; i < total; i++)
            {
                int idx = (_rawWritePos - total + i + _rawRing.Length * 2) % _rawRing.Length;
                sb.Append($"{_rawRing[idx]:X2} ");
                if ((i + 1) % 16 == 0) sb.Append('\n');
            }
            return sb.ToString();
        }
    }

    /// <summary>
    /// Neo 数传串口读取器：只负责打开端口、把字节喂给 <see cref="NeoFrameParser"/>。
    /// 解析逻辑全部在 Parser 里，可脱离串口用样例帧测试。
    /// </summary>
    public class NeoReader : IDisposable
    {
        public const int DefaultBaud = 9600;   // 车端固定 9600 8N1

        private readonly SerialPort _port;
        public readonly NeoFrameParser Parser = new();

        public NeoReader(string portName, int baud = DefaultBaud)
        {
            _port = new SerialPort(portName, baud, Parity.None, 8, StopBits.One)
            {
                ReadBufferSize = 4096,
                ReadTimeout = 500,
            };
            _port.Open();
            try { _port.DiscardInBuffer(); } catch { }
        }

        /// <summary>由轮询线程调用：把串口 buffer 里的字节全部喂给状态机（约 139 B/s，100ms tick 足够）。</summary>
        public void Poll()
        {
            int avail;
            try { avail = _port.BytesToRead; }
            catch { return; }
            if (avail <= 0) return;

            var tmp = new byte[avail];
            try
            {
                int n = _port.Read(tmp, 0, avail);
                Parser.Feed(tmp, n);
            }
            catch (TimeoutException) { }
        }

        public void Dispose()
        {
            try { _port.Dispose(); } catch { }
        }

        /// <summary>丢弃驱动缓冲区里积压的字节（自检前清场用）。</summary>
        public void DiscardInput()
        {
            try { _port.DiscardInBuffer(); } catch { }
        }
    }
}
