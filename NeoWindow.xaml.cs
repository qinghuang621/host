using System.IO.Ports;
using System.Linq;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;

namespace GamepadSpeedController
{
    /// <summary>
    /// Neo 数传窗口：解析车端 → 地面站的 Neo 视觉定位遥测
    /// （0x01 位姿帧 5 Hz + 0x02 状态帧 1 Hz，协议见 CrawlerBot-ROS2/docs/Neo数传协议.md）。
    ///
    /// 与 GPS 窗口同类：**只读传感器**，不参与电机控制，无需宿主接口注入；
    /// 端口不做 COM 号冲突限制（可能只接一个适配器）。
    /// 数传模块是透明传输 —— 上位机直接看到车端发的原始帧。
    /// </summary>
    public partial class NeoWindow : Window
    {
        private NeoReader? _neo;
        private bool _enabled;
        private CancellationTokenSource? _cts;

        // 实时轮询与自检互斥：串口和解析器都不是线程安全的，两边同时读会把帧撕裂
        private readonly object _pollLock = new();
        private volatile bool _selfTestActive;

        public NeoWindow()
        {
            InitializeComponent();
            Loaded += NeoWindow_Loaded;
        }

        private void NeoWindow_Loaded(object sender, RoutedEventArgs e)
        {
            CbNeoPort.ItemsSource = SerialPort.GetPortNames().OrderBy(p => p).ToList();
            if (CbNeoPort.Items.Count > 0) CbNeoPort.SelectedIndex = 0;

            // 车端串口固定 9600 8N1；数传为透明传输，串口侧波特率不随空中速率变
            CbNeoBaud.ItemsSource = new[] { 2400, 4800, 9600, 19200, 38400, 57600, 115200 };
            CbNeoBaud.SelectedItem = NeoReader.DefaultBaud;
        }

        // ==================== 启用 / 停用 ====================

        private void ChkNeoEnable_Checked(object sender, RoutedEventArgs e)
        {
            if (CbNeoPort.SelectedItem is not string portName || string.IsNullOrEmpty(portName))
            {
                ChkNeoEnable.IsChecked = false;
                Log("请先选择数传模块所在串口。");
                MessageBox.Show(this, "请先在端口下拉里选一个 COM 号。",
                    "未选端口", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            int baud = CbNeoBaud.SelectedItem is int b ? b : NeoReader.DefaultBaud;

            try
            {
                _neo = new NeoReader(portName, baud);
                _enabled = true;
                TxtNeoState.Text = "读取中";
                TxtNeoState.Foreground = Brushes.Green;
                Log($"Neo 数传已启用：{portName} @ {baud} 8N1（0x01 位姿 5Hz 采样、2 帧/包；0x02 状态约 1.2s 一帧；CRC16-Modbus）");

                _cts = new CancellationTokenSource();
                Task.Run(() => NeoPollLoop(_cts.Token), _cts.Token);
            }
            catch (Exception ex)
            {
                ChkNeoEnable.IsChecked = false;
                _enabled = false;
                _neo?.Dispose();
                _neo = null;
                Log($"[串口错误] 打开数传串口失败：{ex.Message}\n" +
                    "可能原因：端口被占用 / 端口选错 / 驱动未装 / 波特率不被适配器支持");
                MessageBox.Show(this, $"打开数传串口失败：{ex.Message}",
                    "串口错误", MessageBoxButton.OK, MessageBoxImage.Error);
            }
        }

        private void ChkNeoEnable_Unchecked(object sender, RoutedEventArgs e)
        {
            _enabled = false;
            _cts?.Cancel();
            Thread.Sleep(20);
            _cts?.Dispose();
            _cts = null;
            _neo?.Dispose();
            _neo = null;

            TxtNeoState.Text = "未启用";
            TxtNeoState.Foreground = Brushes.Gray;
            Log("Neo 数传已停用。");
        }

        // ==================== 轮询循环（独立后台线程） ====================

        /// <summary>约 139 B/s 的数据流，100ms tick 足够；位姿帧 5Hz 同时负责链路超时判定。</summary>
        private void NeoPollLoop(CancellationToken token)
        {
            while (!token.IsCancellationRequested && _neo != null)
            {
                try
                {
                    // 自检期间暂停实时轮询，避免两个线程同时读同一个串口
                    var reader = _neo;
                    if (reader != null && !_selfTestActive)
                        lock (_pollLock) reader.Poll();
                }
                catch (Exception ex) { Log($"Neo 读错误: {ex.Message}"); continue; }

                try
                {
                    var p = _neo.Parser;
                    NeoFrame f;
                    NeoStatus s;
                    string poseHex, statusHex;
                    double poseAgeMs, statusAgeMs;
                    lock (p.Gate)
                    {
                        f = p.LastPose;
                        s = p.LastStatus;
                        poseHex = Hex(p.LastPoseFrame);
                        statusHex = Hex(p.LastStatusFrame);
                        poseAgeMs = p.LastPoseAt == DateTime.MinValue
                            ? -1 : (DateTime.UtcNow - p.LastPoseAt).TotalMilliseconds;
                        statusAgeMs = p.LastStatusAt == DateTime.MinValue
                            ? -1 : (DateTime.UtcNow - p.LastStatusAt).TotalMilliseconds;
                    }

                    int poseSeq = p.LastPoseSeq, statusSeq = p.LastStatusSeq;
                    long validPose = p.ValidPoseFrames, validStatus = p.ValidStatusFrames;
                    long badCrc = p.BadCrc, poseLoss = p.PoseSeqLoss, statusLoss = p.StatusSeqLoss;
                    long totalBytes = p.TotalBytes;
                    bool linkLost = p.IsLinkLost;

                    Dispatcher.BeginInvoke(new Action(() => UpdateUi(
                        f, s, poseSeq, statusSeq, validPose, validStatus, badCrc,
                        poseLoss, statusLoss, totalBytes, poseAgeMs, statusAgeMs,
                        linkLost, poseHex, statusHex)));
                }
                catch (Exception ex)
                {
                    Log($"NeoPollLoop 异常（已忽略）: {ex.Message}");
                }

                Thread.Sleep(100);
            }
        }

        private static string Hex(byte[] b) =>
            b.Length == 0 ? "--" : BitConverter.ToString(b).Replace('-', ' ');

        // ==================== UI 刷新 ====================

        private void UpdateUi(NeoFrame f, NeoStatus s, int poseSeq, int statusSeq,
            long validPose, long validStatus, long badCrc, long poseLoss, long statusLoss,
            long totalBytes, double poseAgeMs, double statusAgeMs, bool linkLost,
            string poseHex, string statusHex)
        {
            // ---- 链路统计 ----
            TxtNBytes.Text = totalBytes.ToString();
            TxtNPoseFrames.Text = validPose.ToString();
            TxtNStatusFrames.Text = validStatus.ToString();
            TxtNBadCrc.Text = badCrc.ToString();
            TxtNPoseLoss.Text = poseLoss.ToString();
            TxtNStatusLoss.Text = statusLoss.ToString();

            // ---- 0x01 位姿状态 ----
            TxtNSeq.Text = poseSeq >= 0 ? poseSeq.ToString() : "--";
            TxtNAge.Text = poseAgeMs < 0 ? "--" : $"{poseAgeMs / 1000.0:F1}s";
            TxtNAge.Foreground = linkLost ? Brushes.OrangeRed : Brushes.Black;

            TxtNState.Text = linkLost && poseAgeMs >= 0 ? "链路中断" : NeoFrame.StateText(f.State);
            TxtNState.Foreground = linkLost && poseAgeMs >= 0
                ? Brushes.OrangeRed
                : f.State switch
                {
                    3 => Brushes.Green,
                    0 => Brushes.Gray,
                    4 => Brushes.OrangeRed,
                    _ => Brushes.DarkOrange,
                };

            SetBadge(BdValid, TxtNValid, f.Valid, Brushes.Green);
            SetBadge(BdActive, TxtNActive, f.Active, Brushes.SeaGreen);
            SetBadge(BdNewOrigin, TxtNNewOrigin, f.NewOrigin, Brushes.OrangeRed);
            SetBadge(BdPartial, TxtNPartial, f.Partial, Brushes.DarkOrange);
            SetBadge(BdAxes, TxtNAxes, f.AxesBody, Brushes.RoyalBlue);

            // ---- 位姿：VALID=0 时坐标必须忽略（协议 §4）----
            bool show = f.Valid && !linkLost;
            TxtNX.Text = show ? $"{f.Xm:+0.00;-0.00;0.00} m" : "--";
            TxtNY.Text = show ? $"{f.Ym:+0.00;-0.00;0.00} m" : "--";
            TxtNZ.Text = show ? $"{f.Zm:+0.00;-0.00;0.00} m" : "--";
            TxtNYaw.Text = show ? $"{f.YawDeg:F1}°" : "--";
            TxtNDist.Text = show ? $"{f.DistanceM:F2} m" : "--";
            TxtNMeters.Text = show ? $"{f.MetersM:F2} m" : "--";
            TxtNSeg.Text = show ? f.Segment.ToString() : "--";
            TxtNConf.Text = show && f.Confidence >= 0 ? $"{f.Confidence} %" : "--";
            TxtNConf.Foreground = f.Confidence is >= 0 and < 60 ? Brushes.OrangeRed : Brushes.Black;

            // ---- 0x02 板端状态 ----
            TxtStatusSeq.Text = statusSeq >= 0 ? statusSeq.ToString() : "--";
            TxtStatusAge.Text = statusAgeMs < 0 ? "--" : $"{statusAgeMs / 1000.0:F1}s";
            TxtVioState.Text = NeoStatus.VioStateText(s.VioState);
            TxtVioState.Foreground = s.VioState switch
            {
                2 => Brushes.Green,
                1 or 3 or 4 => Brushes.DarkOrange,
                _ => Brushes.Gray,
            };
            TxtTracking.Text = NeoStatus.TrackingText(s.Tracking);
            TxtTracking.Foreground = s.Tracking switch
            {
                2 => Brushes.Green,
                1 => Brushes.DarkOrange,
                0 => Brushes.OrangeRed,
                _ => Brushes.Gray,
            };
            TxtSampleAge.Text = s.AgeMs < 0 ? "--" : $"{s.AgeMs} ms";
            TxtSampleAge.Foreground = s.AgeMs < 0
                ? Brushes.Gray
                : s.AgeMs > 1000 ? Brushes.OrangeRed
                : s.AgeMs > 300 ? Brushes.DarkOrange : Brushes.Black;
            TxtLandmarks.Text = statusSeq < 0 ? "--" : s.Landmarks.ToString();
            TxtLandmarks.Foreground = s.Landmarks > 0 ? Brushes.Black : Brushes.Gray;

            SetBadge(BdCalib, TxtCalib, s.CalibrationRequired, Brushes.OrangeRed);
            SetBadge(BdWarning, TxtWarning, s.Warning, Brushes.DarkOrange);
            SetBadge(BdError, TxtError, s.Error, Brushes.Red);

            TxtStatusHint.Text =
                statusSeq < 0 ? "尚未收到 0x02 状态帧" :
                s.CalibrationRequired ? "⚠ 相机-IMU 标定缺失/失效，需要重新标定" :
                s.Error ? "⚠ 板端 VIO 报错" :
                s.VioState == 0 ? "VIO 已停止" :
                s.Tracking == 0 ? "跟踪丢失，当前位姿不可用" :
                s.Tracking == 1 ? "跟踪初始化中" : "";

            // ---- 提示行 ----
            TxtNHint.Text =
                linkLost && poseAgeMs >= 0 ? "⚠ 超过 1 秒未收到 0x01 位姿帧" :
                f.NewOrigin ? "⚠ 坐标系已替换：请长按 R3 重设起点，旧轨迹作废" :
                f.State == 0 ? "Neo 未连接 / 未上电（车端仍在发离线帧）" :
                f.Partial ? "当前段内发生过定位中断，轨迹应断开" : "";

            TxtNRawPose.Text = "0x01: " + poseHex;
            TxtNRawStatus.Text = "0x02: " + statusHex;
        }

        private static void SetBadge(Border bd, TextBlock tb, bool on, Brush onColor)
        {
            bd.Background = on ? onColor : Brushes.LightGray;
            tb.Foreground = on ? Brushes.White : Brushes.DimGray;
        }

        // ==================== 连接自检（3 秒） ====================

        /// <summary>自检 3 秒：分别统计 0x01 / 0x02 帧、CRC、丢帧，并给出诊断结论。</summary>
        private async void BtnNeoTest_Click(object sender, RoutedEventArgs e)
        {
            if (CbNeoPort.SelectedItem is not string portName || string.IsNullOrEmpty(portName))
            {
                Log("请先选择数传端口。");
                MessageBox.Show(this, "请先在端口下拉里选一个 COM 号。",
                    "未选端口", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            int baud = CbNeoBaud.SelectedItem is int b ? b : NeoReader.DefaultBaud;

            BtnNeoTest.IsEnabled = false;
            BtnNeoTest.Content = "测试中...";

            bool ownsReader = false;
            NeoReader? r = _neo;
            if (r == null)
            {
                try
                {
                    r = new NeoReader(portName, baud);
                    ownsReader = true;
                }
                catch (Exception ex)
                {
                    Log($"[串口错误] 打开失败：{ex.Message}");
                    MessageBox.Show(this, $"打开串口失败：{ex.Message}", "串口错误",
                        MessageBoxButton.OK, MessageBoxImage.Error);
                    BtnNeoTest.IsEnabled = true;
                    BtnNeoTest.Content = "测试连接";
                    return;
                }
            }

            bool pausedLive = false;
            try
            {
                if (!ownsReader)
                {
                    // 实时轮询与自检不能同时读同一个串口：
                    // 先让实时循环停下（它每 100ms 检查一次标志），清掉积压字节，再独占 3 秒。
                    _selfTestActive = true;
                    pausedLive = true;
                    await Task.Delay(150);
                    lock (_pollLock) r.DiscardInput();
                }

                var p = r.Parser;
                p.Reset();

                DateTime start = DateTime.UtcNow;
                await Task.Run(() =>
                {
                    while ((DateTime.UtcNow - start).TotalMilliseconds < 3000)
                    {
                        lock (_pollLock) r.Poll();
                        Thread.Sleep(20);
                    }
                });

                NeoFrame f;
                NeoStatus s;
                lock (p.Gate)
                {
                    f = p.LastPose;
                    s = p.LastStatus;
                }

                long poseSent = p.ValidPoseFrames + p.PoseSeqLoss;
                double poseLossRate = poseSent > 0 ? (double)p.PoseSeqLoss / poseSent : 0;

                var sb = new StringBuilder();
                sb.AppendLine($"===== Neo 数传自检结果（{portName} @ {baud}，3 秒）=====");
                sb.AppendLine($"  总字节:     {p.TotalBytes}");
                sb.AppendLine($"  0x01 位姿帧: {p.ValidPoseFrames}（5Hz 时约 15 帧）");
                sb.AppendLine($"  0x02 状态帧: {p.ValidStatusFrames}（约 1.2s 一帧，3 秒约 2~3 帧）");
                sb.AppendLine($"  CRC 失败:   {p.BadCrc}");
                sb.AppendLine($"  类型/长度错误: {p.BadType}（帧头对但 type/len 不匹配）");
                sb.AppendLine($"  丢帧:       {p.PoseSeqLoss}（位姿） / {p.StatusSeqLoss}（状态）");
                sb.AppendLine($"  位姿丢帧率: {poseLossRate:P1}（丢 {p.PoseSeqLoss} / 发 {poseSent}）");
                sb.AppendLine($"  定位状态:   {NeoFrame.StateText(f.State)}，置信度 " +
                              $"{(f.Confidence >= 0 ? f.Confidence + "%" : "未知")}");
                sb.AppendLine($"  flags:      {(f.Valid ? "VALID " : "")}{(f.Active ? "ACTIVE " : "")}" +
                              $"{(f.NewOrigin ? "NEW_ORIGIN " : "")}{(f.Partial ? "PARTIAL " : "")}" +
                              $"{(f.AxesBody ? "AXES_BODY" : "")}");
                sb.AppendLine($"  VIO:        {NeoStatus.VioStateText(s.VioState)}，" +
                              $"跟踪 {NeoStatus.TrackingText(s.Tracking)}，" +
                              $"样本年龄 {(s.AgeMs < 0 ? "未知" : s.AgeMs + " ms")}，" +
                              $"环境点 {s.Landmarks}");
                sb.AppendLine($"  告警:       {(s.CalibrationRequired ? "需标定 " : "")}" +
                              $"{(s.Warning ? "警告 " : "")}{(s.Error ? "VIO错误 " : "")}" +
                              $"{(s.CalibrationRequired || s.Warning || s.Error ? "" : "无")}");
                sb.AppendLine();

                string verdict;
                MessageBoxImage icon;
                if (p.TotalBytes == 0)
                {
                    verdict = "❌ 完全没收到字节\n\n可能原因：\n" +
                              "  1. 数传模块未上电 / 未接（车端串口 → 数传 → 地面数传 → USB-TTL）\n" +
                              "  2. USB-TTL TX/RX 接反（车端 TX → 转换器 RX，要交叉）\n" +
                              "  3. GND 未共地\n" +
                              "  4. 车端 cam4_stream 未启动（停止时不发帧）";
                    icon = MessageBoxImage.Error;
                }
                else if (p.ValidPoseFrames == 0 && p.ValidStatusFrames == 0 && p.BadCrc == 0 && p.BadType == 0)
                {
                    verdict = $"❌ 收到 {p.TotalBytes} 字节但 0 个 AA 55 帧头\n\n" +
                              $"通常为波特率不匹配（车端固定 9600）或收到了别的设备数据。\n\n" +
                              $"── 原始字节 hex dump（前 128 字节）──\n{p.DumpRaw(128)}" +
                              $"────────────────────────────";
                    icon = MessageBoxImage.Error;
                }
                else if (p.ValidPoseFrames == 0 && p.ValidStatusFrames == 0)
                {
                    verdict = $"⚠️ 收到 {p.BadCrc} 帧 CRC 失败、{p.BadType} 帧类型/长度错误\n\n" +
                              $"帧头能同步说明波特率正确，CRC 失败多为链路误码（空中速率过高 / 信号差）。\n\n" +
                              $"── 原始字节 hex dump（前 128 字节）──\n{p.DumpRaw(128)}" +
                              $"────────────────────────────";
                    icon = MessageBoxImage.Warning;
                }
                else if (p.ValidPoseFrames == 0)
                {
                    verdict = $"⚠️ 只收到 0x02 状态帧（{p.ValidStatusFrames} 帧），没有 0x01 位姿帧\n\n" +
                              $"位姿发送可能异常，请检查车端 cam4_stream / neo_telemetry 日志。";
                    icon = MessageBoxImage.Warning;
                }
                else
                {
                    bool degraded = p.BadCrc > 0 || poseLossRate >= 0.10;
                    if (degraded)
                    {
                        verdict = "⚠️ 链路可用，但质量不佳\n\n" +
                                  $"  3 秒内 CRC 失败 {p.BadCrc} 次，位姿丢帧 {p.PoseSeqLoss}/{poseSent}（{poseLossRate:P0}）\n" +
                                  (p.BadCrc > 0 ? "  • CRC 失败：字节被破坏/截断（缓冲溢出、空口误码）\n" : "") +
                                  (poseLossRate >= 0.10 ? "  • 丢帧偏高：整帧未到达（空口丢包、发送时序冲突）\n" : "") +
                                  "  建议检查车端 STATUS_GAP / 空中速率 / 天线与供电。\n" +
                                  (f.Valid
                                      ? $"  位置 ({f.Xm:F2}, {f.Ym:F2}, {f.Zm:F2}) m，yaw {f.YawDeg:F1}°"
                                      : "  （VALID=0：未设起点，坐标列 -- 属正常）");
                        icon = MessageBoxImage.Warning;
                    }
                    else
                    {
                        string head = f.Valid ? "✅ 遥测链路正常，定位数据有效" : "✅ 遥测链路正常";
                        string body = f.Valid
                            ? $"\n  位置 ({f.Xm:F2}, {f.Ym:F2}, {f.Zm:F2}) m，yaw {f.YawDeg:F1}°"
                            : "\n  （VALID=0：未设起点或定位无效，坐标列显示 -- 属正常）";
                        verdict = head + body;
                        if (p.ValidStatusFrames == 0)
                            verdict += "\n  ⚠ 3 秒内未收到 0x02 状态帧（约 1.2s 一帧时应 2~3 帧）";
                        icon = MessageBoxImage.Information;
                    }
                }
                sb.Append(verdict);

                Log(sb.ToString());
                MessageBox.Show(this, sb.ToString(), "Neo 数传自检", MessageBoxButton.OK, icon);
            }
            finally
            {
                if (pausedLive) _selfTestActive = false;
                if (ownsReader) r?.Dispose();
                BtnNeoTest.IsEnabled = true;
                BtnNeoTest.Content = "测试连接";
            }
        }

        // ==================== 日志 ====================

        private int _logLines;
        private void Log(string msg)
        {
            Dispatcher.BeginInvoke(new Action(() =>
            {
                TxtLog.AppendText($"[{DateTime.Now:HH:mm:ss.fff}] {msg}\n");
                _logLines++;
                if (_logLines > 200)
                {
                    var text = TxtLog.Text;
                    int keep = text.LastIndexOf('\n', text.Length / 2);
                    if (keep > 0) TxtLog.Text = text.Substring(keep + 1);
                    _logLines = TxtLog.Text.Count(c => c == '\n');
                }
                TxtLog.ScrollToEnd();
            }));
        }

        protected override void OnClosing(System.ComponentModel.CancelEventArgs e)
        {
            if (_enabled) ChkNeoEnable.IsChecked = false;
            base.OnClosing(e);
        }
    }
}
