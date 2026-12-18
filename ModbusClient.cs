using System.Diagnostics;
using System.IO;
using System.IO.Ports;
using System.Text;
using System.Threading;

namespace GamepadSpeedController
{
    /// <summary>
    /// Modbus RTU 主站 - 使用最简串口读写方式，对齐 Modbus Poll 的行为。
    /// </summary>
    public class ModbusClient : IDisposable
    {
        private const byte SlaveId = 1;
        private const ushort RegEnable   = 0x0000;
        /* 电机 1~4 清错（接口文档.md §5.1）。
         * 🔴 固件是**纯上升沿**触发：只有 0 → 非 0 才发一帧 CAN 清错命令
         *    （0x201~0x204，FF FF FF FF FF FF FF FB），且发完**不清零寄存器**。
         *    ⇒ 连续两次写 1 只有第一次有效；必须先写回 0 才有下一次边沿。
         *    ClearMotorErrors() 内部固定做 0→1→0，调用方只需点一次。 */
        private const ushort RegClearErr = 0x0004;
        private const ushort RegMotorVel = 0x000A;
        /* 车体速度命令块的**起始地址**（协议地址 20 = 0x0014）。
         * ⚠️ 命名说明：0x0014 在固件里是 **VY_HI**（前后轴），不是 VX_HI。
         * 6 个寄存器依次为 VY 高/低、VX 高/低、WZ 高/低，占 0x0014~0x0019。
         * 因此这里命名为"速度块基址"，避免与固件的 VX（0x0016）混淆。
         * 详见 接口文档.md §5.1「电机控制区」。 */
        private const ushort RegBodyVelBase = 0x0014;
        private const ushort RegMotorStat = 0x0064;

        // IMU 姿态输出区起始地址（0x0150 = 336）。共 16 只：roll/pitch/yaw/gyro_xyz/auto_duty/status/temp。
        // 详见 接口文档.md §6.6「IMU 姿态输出区」。
        private const ushort RegImu = 0x0150;

        // ========== IST8310 磁力计 / 九轴融合（接口文档.md §6.4 / §6.9，2026-09-23） ==========
        // 0x014A 磁力计使能（读写，断电保持）：0=强制六轴，1=允许九轴
        // 0x014B 融合状态（只读）：0=六轴运行，1=九轴运行
        private const ushort RegMagEnable = 0x014A;
        // 0x017C 初始化错误码（0=成功，0x40=WHO_AM_I 失败，1~4=配置寄存器校验失败）
        private const ushort RegMagInitErr = 0x017C;
        // 0x017E 起 6 只：MAG_X/Y/Z（float32 μT，高字在前，未校准）
        private const ushort RegMagX       = 0x017E;

        // ========== 【临时诊断 2026-09-23】磁力计 I2C 链路健康度 0x0184~0x018C（只读） ==========
        // 为什么要读这一段：0x014B MAG_STATUS 报 0（回退六轴）时有三种原因 ——
        //   ① 被 0x014A 关掉  ② 硬件离线（0x017C≠0）  ③ **I2C 连续读失败自动降级**。
        // 只看 0x014B 无法区分 ③，而 ③ 恰恰是 09-23/09-29 反复出现的那类故障
        //（400kHz 下随机毛刺 → 外设卡 BUSY 且不自愈 → MAG_OK 冻结、喂冻结向量给 Mahony）。
        // 本段就是它的判读窗口，判读表见固件 bsp_modbus.c 的 REG_MAG_RAW_X 上方注释。
        //
        // 🔴 2026-11-12：固件已按原计划删除【磁力计临时诊断区 0x0184~0x018C】
        //   （固件提交 cbc867a "refactor: 清理死代码（USART3 / 风机状态机 / 磁诊断区）"），
        //   本节 9 个常量与 ImuData 的 9 个诊断字段**已同步删除**。
        //   0x0184~0x018F 现在是**保留空洞**（读回来恒 0），窗口必须读回来但不能解析，
        //   因为 0x0190 起的运动控制区还在这块读窗里。
        //
        //   ⚠️ 别再按"MAG_OK 不涨"判卡死 —— 它恒 0，会永久误报「六轴(I2C 卡死)」。
        //      现行判据见 AttitudeWindow.xaml.cs::UpdateMagDiag()，只用固件仍在维护的：
        //        · 0x014B MAG_STATUS（固件侧三条件：present && enable && fail_streak<3）
        //        · 0x017C MAG_INIT_ERR
        //        · 0x017E~0x0183 MAG_X/Y/Z（补 / 补"读数冻结"盲区）

        // ========== 运动控制输出区 0x0190~0x01A7（2026-09-30 新增 · 接口文档.md §6.10）==========
        // 上位机 ROS2 要的四组量里的另两组（角速度 0x0156~、四元数 0x0174~ 已在姿态区）。
        //   ACCEL_*：机体系**比力**（含重力、固件**不减**）。静止水平时 ACCEL_Z ≈ +9.8 m/s²。
        //     固件不减重力的理由：ROS2 sensor_msgs/Imu.linear_acceleration 本身就是比力；
        //     减重力必须依赖姿态，会把姿态误差耦合进加速度。
        //   ORI_COV：3×3 float32，**行主序**、单位 rad²、顺序 (roll, pitch, yaw)。
        //     **只有对角三项非 0**，非对角恒 0。对角 = (σ_度 × π/180)²，
        //     其中 σ 由固件可写寄存器 0x00C0~0x00C5 决定（默认 1.0 / 1.0 / 10.0 度，断电保持）。
        //     🔴 升级固件后必须先写一次 0x00C0~0x00C5，否则旧镜像里的 0 会被加载 ⇒ 全 0 协方差
        //        （ROS2 惯例视为"姿态不可信"）。
        private const ushort RegImuAccelX  = 0x0190; // float32 ×3 → 0x0190 / 0x0192 / 0x0194
        private const ushort RegImuOriCov  = 0x0196; // float32 ×9 → 0x0196~0x01A7（本工程只用对角）

        /// <summary>
        /// ReadImu() 的单次 FC03 读长：0x014A~0x01A7 共 <b>94</b> 只。
        /// 58 = 0x014A~0x0183（正式区）；+9 = 0x0184~0x018C（临时诊断区）；
        /// +18 = 0x0190~0x01A7（运动控制输出区，2026-09-30 新增）。
        /// ⚠️ 0x018D~0x018F 是三只未分配空洞，夹在中间无法跳过 —— 一并读回、不解析。
        /// 上限核对：固件对 FC03 的规则是 qty &gt; 125 → 异常码 0x03（bsp_modbus.c 已修），
        /// 94 远低于该限；响应 5+2×94 = <b>193 B</b> &lt; 固件 256 B 发送缓冲，安全。
        /// </summary>
        private const ushort RegImuBlockLen = 94;

        // ========== ADS1256 负压采集输出区 0x01A8~0x01C3（只读 · 接口文档.md §6.11）==========
        // 由固件 AdcTask 更新（SPI2 四路轮流采样，约 12~16 ms/轮）；写这些地址固件**静默忽略**。
        // 28 只布局（相对偏移）：
        //    0  ADS_STATUS   uint16   0=正常 1=DRDY 超时 2=初始化失败 3=SPI 错误
        //    1  ADS_SCAN_SEQ uint16   每次成功扫描 +1；**故障时停住**
        //    2  V0~V3        float32×4 → 偏移 2/4/6/8，单位 V（固件已按 V=code×5/8388608 换算）
        //   10  RAW0~RAW3    int32 ×4 → 偏移 10/12/14/16，24bit 符号扩展后的原始码
        //   18  V_5V         float32  预留，当前恒 0
        //   20  P0~P3        float32×4 → 偏移 20/22/24/26，预留恒 0（压力换算放上位机做）
        // 🔴 判据铁律：ADS_STATUS≠0 时 SEQ 停住、V0~V3 **保持最后一次成功值** ——
        //    不能只看电压为 0 就认为负压为 0（AdsWindow 里做了"SEQ 停住"检测）。
        private const ushort RegAdsBase     = 0x01A8;
        private const ushort RegAdsBlockLen = 28;

        // ========== 风机子系统寄存器（接口文档.md §6） ==========
        // 4 路手动占空比（自动模式下只保存不驱动）
        private const ushort RegFanDutyBase   = 0x0100; // 0x0100~0x0103 (4 只)
        // 4 路状态起：每路 10 只，间隔 10 (0x0110 / 0x011A / 0x0124 / 0x012E)
        private const ushort RegFanStatusBase = 0x0110; // 共 40 只 → 0x0110~0x0137
        // 风机自动模式参数区（0x0140~0x014F，16 只）
        private const ushort RegFanMode       = 0x0140; // 0=手动 1=线性 2=查表
        private const ushort RegFanAutoEn     = 0x0141; // 自动总开关
        private const ushort RegDutyMin       = 0x0143; // 必须 > 0，否则 θ=0 时掉壁
        private const ushort RegPitchOffset   = 0x0148; // 俯仰零位偏置（int16 整数度）
        private const ushort RegRollOffset    = 0x0149; // 横滚零位偏置
        // LUT 查表区（0x0160~0x016D，14 只 = 13 格 + 魔数）
        private const ushort RegLutBase       = 0x0160; // 0x0160~0x016C (13 格) + 0x016D (MAGIC)
        private const ushort RegLutMagic      = 0x016D; // 0xA5C3
        // 实时倾角 θ 与自动输出占空比（在 IMU 区里，但风机界面要用）
        private const ushort RegTiltTheta     = 0x016E; // float32, 0~180°
        private const ushort RegAutoDuty      = 0x015C; // float32, 自动模式当前输出占空比
        private const ushort RegImuStatus     = 0x015E; // uint16, 0=离线 1=加热 2=运行 3=错误

        private readonly SerialPort _port;
        private readonly object _lock = new();

        /// <summary>调试日志输出事件</summary>
        public event Action<string>? DebugLog;

        public bool IsOpen => _port.IsOpen;

        public ModbusClient(string portName, int baudRate = 115200)
        {
            _port = new SerialPort(portName, baudRate, Parity.None, 8, StopBits.One);
            _port.ReadTimeout = 500;
            _port.WriteTimeout = 500;
            _port.Open();
            Log($"Opened {portName} @ {baudRate}");
        }

        private void Log(string msg) => DebugLog?.Invoke(msg);

        /// <summary>
        /// 下发车体速度（功能码 0x10，写 0x0014~0x0019 共 6 个寄存器）。
        /// 坐标约定与固件 running/kinematics.c 完全一致：
        ///     x = 右+, y = 前+, wz = 逆时针+
        /// 上位机与固件用**同一套**约定，不需要做任何坐标交换。
        /// </summary>
        public void SendVelocity(float vx, float vy, float wz)
        {
            ushort[] regs = new ushort[6];
            WriteFloat(regs, 0, vy);   // → 0x0014 = VY_HI  前后轴（前+），驱动电机 2/4
            WriteFloat(regs, 2, vx);   // → 0x0016 = VX_HI  左右轴（右+），驱动电机 1/3
            WriteFloat(regs, 4, wz);   // → 0x0018 = WZ_HI  自转（逆时针+）
            WriteMultipleRegisters(RegBodyVelBase, regs);
        }

        public void SetMotorsEnabled(bool enabled)
        {
            ushort v = (ushort)(enabled ? 1 : 0);
            WriteMultipleRegisters(RegEnable, new ushort[] { v, v, v, v });
        }

        /// <summary>
        /// 给四路电机发清错命令（0x0004~0x0007，接口文档.md §5.1）。
        ///
        /// 🔴 固件只在**上升沿**（0 → 非 0）发一帧 CAN 清错，且发完不清零寄存器，
        /// 所以这里固定做 `0 → 1 → 0`：既保证产生一次边沿，也把寄存器留在 0，
        /// 让下一次调用仍能触发。中间留 15 ms，确保 ModbusTask（约 10 ms 一轮）
        /// 能看到每个中间值。
        ///
        /// ⚠️ 清错只是清标志 + 让电机回到**失能**；过温/过压/欠压这类保护是实时检测的，
        /// 条件没消失时会立刻重新置位 —— 调用方应先确认温度/电压已恢复。
        /// </summary>
        public void ClearMotorErrors()
        {
            WriteMultipleRegisters(RegClearErr, new ushort[] { 0, 0, 0, 0 });
            Thread.Sleep(15);
            WriteMultipleRegisters(RegClearErr, new ushort[] { 1, 1, 1, 1 });
            Thread.Sleep(15);
            WriteMultipleRegisters(RegClearErr, new ushort[] { 0, 0, 0, 0 });
        }

        public void EmergencyStop()
        {
            try { SendVelocity(0f, 0f, 0f); } catch { }
            Thread.Sleep(30);
            try { SetMotorsEnabled(false); } catch { }
        }

        public float[] ReadMotorVelocities()
        {
            ushort[] regs = ReadHoldingRegisters(RegMotorVel, 8);
            float[] result = new float[4];
            for (int i = 0; i < 4; i++)
                result[i] = ReadFloat(regs[i * 2], regs[i * 2 + 1]);
            return result;
        }

        public MotorState[] ReadMotorStates()
        {
            ushort[] regs = ReadHoldingRegisters(RegMotorStat, 40);
            MotorState[] result = new MotorState[4];
            for (int i = 0; i < 4; i++)
            {
                int off = i * 10;
                result[i] = new MotorState
                {
                    Err       = regs[off + 0],
                    Pos       = ReadFloat(regs[off + 2], regs[off + 3]),
                    Vel       = ReadFloat(regs[off + 4], regs[off + 5]),
                    Torque    = ReadFloat(regs[off + 6], regs[off + 7]),
                    TempMos   = regs[off + 8],
                    TempRotor = regs[off + 9],
                };
            }
            return result;
        }

        /// <summary>
        /// 读 IMU 姿态块 + 实时 θ + 姿态四元数 + 运动控制输出区。
        /// 一条 FC03 读 0x014A 起 <see cref="RegImuBlockLen"/> 只（0x014A~0x01A7），各段布局：
        ///   0x014A~0x014F ( 6 只起) 磁力计使能/状态（前 3 只）+ 风机参数尾部（跳过）
        ///   0x0150~0x015F (16 只)  IMU 姿态 + 温度
        ///   0x0160~0x016D (14 只)  LUT 表 + 魔数（只读无害，直接跳过）
        ///   0x016E~0x016F ( 2 只)  实时总倾角 θ（float32）
        ///   0x0170~0x0173 ( 4 只)  空白（断电保持区尾部，恒 0）
        ///   0x0174~0x017B ( 8 只)  姿态四元数 (w, x, y, z)
        ///   0x017C         ( 1 只)  磁力计初始化错误码
        ///   0x017D         ( 1 只)  对齐填充，恒 0
        ///   0x017E~0x0183 ( 6 只)  磁力计 MAG_X/Y/Z（3×float32 μT，未校准）
        ///   0x0184~0x018F (12 只)  **保留空洞**（原磁诊断区 + 未分配，一并读回、不解析）
        ///   0x0190~0x0195 ( 6 只)  线加速度 ACCEL_X/Y/Z（3×float32 m/s²，**比力含重力**）
        ///   0x0196~0x01A7 (18 只)  姿态协方差 3×3 float32（行主序 rad²，**只取对角**）
        /// 字段口径与固件 components/algorithm/ins_task.h::ins_snapshot_t 及
        /// 接口文档.md §6.4、§6.6、§6.7、§6.8、§6.9 完全一致。
        /// ⚠️ 0x0184~0x018F 必须读回来（中间有空洞会把 0x0190 之后的偏移全算错），但不解析。
        /// </summary>
        public ImuData ReadImu()
        {
            ushort[] regs = ReadHoldingRegisters(RegMagEnable, RegImuBlockLen);
            var imu = new ImuData
            {
                // ---- 磁力计使能/状态（0x014A/0x014B，相对偏移 0/1）----
                MagEnable  = regs[0],                          // 0x014A
                MagActive  = regs[1],                          // 0x014B
                // ---- IMU 姿态块（0x0150 起，相对偏移 6）----
                Roll     = ReadFloat(regs[6],  regs[7]),      // 0x0150
                Pitch    = ReadFloat(regs[8],  regs[9]),      // 0x0152
                Yaw      = ReadFloat(regs[10], regs[11]),     // 0x0154
                GyroX    = ReadFloat(regs[12], regs[13]),     // 0x0156
                GyroY    = ReadFloat(regs[14], regs[15]),     // 0x0158
                GyroZ    = ReadFloat(regs[16], regs[17]),     // 0x015A
                AutoDuty = ReadFloat(regs[18], regs[19]),     // 0x015C
                Status   = regs[20],                          // 0x015E
                TempX10  = (short)regs[21],                   // 0x015F
                // 倾斜角：车体 z 轴与竖直向上的夹角，0~180°（0x016E → 偏移 36）
                TiltTheta = ReadFloat(regs[36], regs[37]),
                // 四元数：0x0174 起 8 只 → 偏移 42，顺序 (w, x, y, z)
                Qw = ReadFloat(regs[42], regs[43]),
                Qx = ReadFloat(regs[44], regs[45]),
                Qy = ReadFloat(regs[46], regs[47]),
                Qz = ReadFloat(regs[48], regs[49]),
                // ---- IST8310 磁力计诊断（0x017C 起，相对偏移 50）----
                MagInitErr = regs[50],                        // 0x017C
                // regs[51] = 0x017D 对齐填充恒 0，跳过
                MagX = ReadFloat(regs[52], regs[53]),         // 0x017E
                MagY = ReadFloat(regs[54], regs[55]),         // 0x0180
                MagZ = ReadFloat(regs[56], regs[57]),         // 0x0182
                // ---- 0x0184~0x018F 是保留空洞（原磁诊断区，固件已删）----
                // 夹在读窗口中间**必须读回来**（否则 0x0190 之后的偏移全错），但**不解析**。
                // ---- 运动控制输出区（0x0190 起 = 相对偏移 70）----
                AccelX = ReadFloat(regs[70], regs[71]),       // 0x0190
                AccelY = ReadFloat(regs[72], regs[73]),       // 0x0192
                AccelZ = ReadFloat(regs[74], regs[75]),       // 0x0194
                // 协方差行主序 ⇒ 元素 [i] 落在偏移 76+2i；只存对角 [0]/[4]/[8]
                CovRoll  = ReadFloat(regs[76], regs[77]),     // [0] 0x0196
                CovPitch = ReadFloat(regs[84], regs[85]),     // [4] 0x019E
                CovYaw   = ReadFloat(regs[92], regs[93]),     // [8] 0x01A6
            };
            // 非对角 6 项固件保证恒 0 ⇒ 取 |·| 最大值做**契约自检**
            //（读到非 0 说明地址/字序错位，而不是传感器问题）
            imu.CovOffDiagMax = MathF.Max(
                MathF.Max(MathF.Abs(ReadFloat(regs[78], regs[79])), MathF.Abs(ReadFloat(regs[80], regs[81]))),
                MathF.Max(MathF.Abs(ReadFloat(regs[82], regs[83])), MathF.Abs(ReadFloat(regs[86], regs[87]))));
            imu.CovOffDiagMax = MathF.Max(imu.CovOffDiagMax,
                MathF.Max(MathF.Abs(ReadFloat(regs[88], regs[89])), MathF.Abs(ReadFloat(regs[90], regs[91]))));
            imu.MagNorm = MathF.Sqrt(imu.MagX * imu.MagX
                                   + imu.MagY * imu.MagY
                                   + imu.MagZ * imu.MagZ);
            return imu;
        }

        // ========== ADS1256 负压采集（0x01A8 起 28 只，一条 FC03） ==========

        /// <summary>
        /// 读 ADS1256 采集卡输出区（接口文档.md §6.11）。
        /// 响应 5+2×28 = 61 B，115200 下约 5.3 ms —— 与风机(48 只)/IMU(94 只) 错峰即可。
        /// 电压由固件换算好（ACOM=0V 单端、BUFEN=0、0~5V 量程），本方法只负责拆包：
        /// 同时带回**原始码**，是为了区分"量程/接线问题"和"换算问题"
        /// （例：V=0 且 RAW=0 → 真的短地；V=0 且 RAW=0xFFFFFF → 负向饱和）。
        /// </summary>
        public AdsSnapshot ReadAds()
        {
            // verbose:false —— 这是 5Hz 周期轮询，逐帧 hex dump 会把主窗口日志刷没；
            // 失败仍抛异常，由调用方记一行 "ADS read error"。
            ushort[] r = ReadHoldingRegisters(RegAdsBase, RegAdsBlockLen, verbose: false);

            var ads = new AdsSnapshot
            {
                Status = r[0],
                Seq    = r[1],
                // 结构体默认数组引用为 null，这里显式分配（调用方可以放心按 4 路取）
                Volts  = new float[4],
                Raw    = new int[4],
                Press  = new float[4],
                V5     = ReadFloat(r[18], r[19]),
            };
            for (int i = 0; i < 4; i++)
            {
                ads.Volts[i] = ReadFloat(r[2 + i * 2], r[3 + i * 2]);   // 0x01AA + 2i
                // int32 高字在前 → 先拼成 uint32 再按有符号解释
                ads.Raw[i]   = (int)((uint)((r[10 + i * 2] << 16) | r[11 + i * 2]));
                ads.Press[i] = ReadFloat(r[20 + i * 2], r[21 + i * 2]); // 0x01BC + 2i（固件预留恒 0）
            }
            return ads;
        }

        // ========== 风机子系统：4 路 + LUT 模式前置条件 ==========

        /// <summary>
        /// 读 4 路风机状态（0x0110~0x0137 共 40 只，每路 10 只）。
        /// 字段口径与接口文档.md §6.2 一致：
        ///   +0 FAN_RUN(uint16) +2/+3 FAN_PULSE(float32 ABCD) +4/+5 FAN_RPM(float32)
        ///   +6/+7 FAN_DUTY_FB(float32, 取实际 CCR 值, 非 0x0100 寄存器值)
        /// 风机 3/4 共用 PWM7，二者反馈恒同值，正常现象。
        /// </summary>
        public FanState[] ReadFanStates()
        {
            ushort[] regs = ReadHoldingRegisters(RegFanStatusBase, 40);
            FanState[] result = new FanState[4];
            for (int i = 0; i < 4; i++)
            {
                int off = i * 10;
                result[i] = new FanState
                {
                    Run    = regs[off + 0],
                    Pulse  = ReadFloat(regs[off + 2], regs[off + 3]),
                    Rpm    = ReadFloat(regs[off + 4], regs[off + 5]),
                    DutyFb = ReadFloat(regs[off + 6], regs[off + 7]),
                };
            }
            return result;
        }

        /// <summary>
        /// 读风机自动模式参数区（0x0140~0x014F，16 只）。
        /// 仅取与 LUT 前置条件相关的字段；其余参数（如 KP_PITCH/MAG_*)固件预留或只读，不解析。
        /// </summary>
        public FanParams ReadFanParams()
        {
            ushort[] regs = ReadHoldingRegisters(RegFanMode, 16);
            return new FanParams
            {
                Mode        = regs[0],   // 0x0140
                AutoEn      = regs[1],   // 0x0141
                DutyFlat    = regs[2],   // 0x0142
                DutyMin     = regs[3],   // 0x0143
                DutyMax     = regs[4],   // 0x0144
                SlopeGain   = regs[5],   // 0x0145
                PitchOffset = (short)regs[8],  // 0x0148
                RollOffset  = (short)regs[9],  // 0x0149
                HeaterPwm   = regs[15],        // 0x014F
            };
        }

        /// <summary>
        /// 读 LUT 13 格占空比表 + 魔数（0x0160~0x016D，14 只，一条 FC03）。
        /// </summary>
        public (ushort[] lut, ushort magic) ReadLut()
        {
            ushort[] regs = ReadHoldingRegisters(RegLutBase, 14);
            ushort[] lut = new ushort[13];
            Array.Copy(regs, 0, lut, 0, 13);
            return (lut, regs[13]);
        }

        /// <summary>
        /// 一次性读取 LUT 模式前置条件所需全部寄存器。
        /// 一次 FC03 读 0x0140 起 48 只（0x0140~0x016F），覆盖：
        ///   0x0140~0x014F (16) 风机参数
        ///   0x0150~0x015F (16) IMU 姿态+状态（其中 0x015C AUTO_DUTY / 0x015E IMU_STATUS 要用）
        ///   0x0160~0x016D (14) LUT + 魔数
        ///   0x016E~0x016F ( 2) 实时倾角 θ
        /// CommLoop 每 200ms 调用一次，单帧 ≈ 100 字节响应，~10ms 传输。
        /// </summary>
        public FanPreCheck ReadFanPreCheck()
        {
            ushort[] regs = ReadHoldingRegisters(RegFanMode, 48);
            var lut = new ushort[13];
            Array.Copy(regs, 32, lut, 0, 13); // 0x0160~0x016C → 偏移 32..44

            return new FanPreCheck
            {
                Params = new FanParams
                {
                    Mode        = regs[0],             // 0x0140
                    AutoEn      = regs[1],             // 0x0141
                    DutyFlat    = regs[2],             // 0x0142
                    DutyMin     = regs[3],             // 0x0143
                    DutyMax     = regs[4],             // 0x0144
                    SlopeGain   = regs[5],             // 0x0145
                    PitchOffset = (short)regs[8],     // 0x0148
                    RollOffset  = (short)regs[9],      // 0x0149
                    HeaterPwm   = regs[15],            // 0x014F
                },
                // 0x015C~0x015D AUTO_DUTY float32 → 偏移 0x1C=28
                AutoDuty  = ReadFloat(regs[28], regs[29]),
                // 0x015E IMU_STATUS uint16 → 偏移 0x1E=30
                ImuStatus = regs[30],
                // 0x016D LUT_MAGIC → 偏移 0x2D=45
                LutMagic  = regs[45],
                Lut       = lut,
                // 0x016E~0x016F TILT_THETA float32 → 偏移 0x2E=46
                TiltTheta = ReadFloat(regs[46], regs[47]),
            };
        }

        /// <summary>
        /// 一次写 4 路手动占空比（0x0100~0x0103，一条 FC10）。
        /// 自动模式下只保存不驱动，输出被 fan_auto_update 每 5ms 覆盖。
        /// </summary>
        public void WriteFanDuties(ushort d1, ushort d2, ushort d3, ushort d4)
        {
            // 钳位 0~100
            d1 = (ushort)Math.Clamp(d1, (ushort)0, (ushort)100);
            d2 = (ushort)Math.Clamp(d2, (ushort)0, (ushort)100);
            d3 = (ushort)Math.Clamp(d3, (ushort)0, (ushort)100);
            d4 = (ushort)Math.Clamp(d4, (ushort)0, (ushort)100);
            WriteMultipleRegisters(RegFanDutyBase, new ushort[] { d1, d2, d3, d4 });
        }

        /// <summary>
        /// 切换风机模式（0x0140 FAN_MODE + 0x0141 FAN_AUTO_EN，一条 FC10）。
        /// ⚠️ 接口文档.md §6.5/§6.7 操作铁律：必须先写参数（LUT/OFFSET/DUTY_MIN）→ 最后切自动。
        /// 调用方应先用 ReadFanPreCheck() 确认前置条件满足再切。
        /// </summary>
        public void WriteFanMode(ushort mode, ushort autoEn)
        {
            WriteMultipleRegisters(RegFanMode, new ushort[] { mode, autoEn });
        }

        /// <summary>
        /// 写磁力计使能寄存器 0x014A（接口文档.md §6.4）：
        ///   enable=1 → 允许九轴融合（IST8310 在线且读数健康时进入九轴路径，yaw 不累积漂移）
        ///   enable=0 → 强制六轴融合（仅陀螺+加速度，yaw 由陀螺积分会漂）
        /// 寄存器为断电保持：写入后断电重启仍生效。
        /// ⚠️ 写 1 只是"允许"，真正走九轴需要三个条件同时成立，否则自动降级到六轴：
        ///     ① MagInitErr==0（IST8310 自检通过）
        ///     ② 本寄存器 =1
        ///     ③ 读数健康（2026-09-29 起：连续读失败 ≥3 次即降级，见 0x0188 MAG_OK）
        ///     ⇒ MagActive(0x014B) 现在可信：它 =1 就确实在跑九轴。
        /// ⚠️ 本寄存器在断电保持区，写入会触发一次 128KB 扇区擦除：
        ///     2s 去抖 + 1~2s 阻塞，期间**所有** Modbus 请求都会超时（预期行为）。
        ///     调用方应在 4~5 秒内把超时当作"落盘期"而非故障
        ///     （AttitudeWindow 用 MagCommitBusy 标志处理，见该类注释）。
        /// </summary>
        public void WriteMagEnable(ushort enable)
        {
            WriteMultipleRegisters(RegMagEnable, new ushort[] { enable });
        }

        /// <summary>
        /// 一次写 LUT 13 格 + 魔数（0x0160~0x016D，一条 FC10）。
        /// ⚠️ 写 LUT 区会立刻触发一次 fan_auto_update 重算。
        /// </summary>
        public void WriteLut(ushort[] lut13, ushort magic = 0xA5C3)
        {
            if (lut13 == null || lut13.Length != 13)
                throw new ArgumentException("LUT 必须是 13 个值", nameof(lut13));
            ushort[] regs = new ushort[14];
            Array.Copy(lut13, 0, regs, 0, 13);
            regs[13] = magic;
            WriteMultipleRegisters(RegLutBase, regs);
        }

        /// <summary>
        /// 写俯仰/横滚零位偏置（0x0148/0x0149，int16 整数度，一条 FC10）。
        /// ⚠️ OFFSET 标错会让整张 LUT 整体偏移。
        /// </summary>
        public void WriteOffsets(short pitchOffset, short rollOffset)
        {
            WriteMultipleRegisters(RegPitchOffset, new ushort[]
            {
                (ushort)pitchOffset,
                (ushort)rollOffset,
            });
        }

        /// <summary>
        /// 风机紧急停止：写 0x0100~0x0103 = 0、再切回手动 0x0140=0/0x0141=0。
        /// 任何一步失败都不抛异常，仅记日志，确保紧急路径可靠。
        /// </summary>
        public void FanEStop()
        {
            try { WriteFanDuties(0, 0, 0, 0); } catch (Exception ex) { Log($"FanEStop duty: {ex.Message}"); }
            Thread.Sleep(20);
            try { WriteFanMode(0, 0); } catch (Exception ex) { Log($"FanEStop mode: {ex.Message}"); }
        }

        // ========== 核心通信：对齐 Modbus Poll 的最简实现 ==========

        /// <summary>
        /// 读保持寄存器。verbose=false 时不打印逐帧诊断（hex dump / chunk 时间戳）——
        /// 只给**周期性轮询**用（如 5Hz 的 ADS1256 读），失败仍会抛异常由调用方记一行日志；
        /// 默认 true 保持原有排障输出不变。
        /// </summary>
        private ushort[] ReadHoldingRegisters(ushort startAddr, ushort count, bool verbose = true)
        {
            lock (_lock)
            {
                byte[] req = BuildReadRequest(startAddr, count);
                int expectedLen = 3 + count * 2 + 2;
                byte[] resp = SendAndReceive(req, expectedLen, verbose);
                if (resp == null)
                {
                    if (verbose)
                        Log($"  READ FAIL: null response (addr={startAddr}, count={count})");
                    throw new TimeoutException($"读超时: addr={startAddr} count={count}");
                }

                if (verbose)
                    Log($"  READ: addr={startAddr}, count={count}, respLen={resp.Length}");

                if (resp[0] != SlaveId || resp[1] != 0x03)
                {
                    Log($"  READ FAIL: slave={resp[0]} func={resp[1]} (expected {SlaveId}/0x03)");
                    throw new InvalidOperationException($"读响应错误: slave={resp[0]} func={resp[1]}");
                }

                // 长度校验：响应被截断时（总线冲突/电气干扰/从站中途停发）resp 会短于预期。
                // 不做这一步直接按 count 解析会抛 IndexOutOfRange，掩盖真正原因。
                if (resp.Length != expectedLen)
                {
                    Log($"  READ FAIL: short frame, got {resp.Length}/{expectedLen} bytes " +
                        $"(addr={startAddr}, count={count}) — 响应被截断（多主冲突/线缆/从站复位）");
                    throw new TimeoutException(
                        $"响应截断: addr={startAddr} count={count}, 收到 {resp.Length}/{expectedLen} 字节");
                }

                // CRC 校验
                ushort rxCrc = (ushort)(resp[resp.Length - 1] << 8 | resp[resp.Length - 2]);
                ushort calcCrc = Crc16(resp, 0, resp.Length - 2);
                if (rxCrc != calcCrc)
                {
                    Log($"  READ FAIL: CRC mismatch (rx=0x{rxCrc:X4}, calc=0x{calcCrc:X4})");
                    throw new InvalidOperationException("读 CRC 错误（字节被破坏：多主冲突/电气干扰）");
                }

                ushort[] result = new ushort[count];
                for (int i = 0; i < count; i++)
                    result[i] = (ushort)(resp[3 + 2 * i] << 8 | resp[3 + 2 * i + 1]);

                // 打印寄存器和 float 值用于调试
                if (verbose && count >= 4)
                {
                    Log($"  READ DATA: [{result[0]}, {result[1]}, {result[2]}, {result[3]}, ...]");
                    // 同时尝试解析 float
                    if (count >= 8 && startAddr == RegMotorVel)
                    {
                        // 这是命令速读取，打印 float
                        float f1 = ReadFloat(result[0], result[1]);
                        float f2 = ReadFloat(result[2], result[3]);
                        float f3 = ReadFloat(result[4], result[5]);
                        float f4 = ReadFloat(result[6], result[7]);
                        Log($"  CMD VEL: {f1:F3}, {f2:F3}, {f3:F3}, {f4:F3}");
                    }
                    else if (count >= 6 && startAddr == RegBodyVelBase)
                    {
                        // 顺序必须与寄存器一致：0x0014=VY、0x0016=VX、0x0018=WZ
                        // （原先这里把前两个标成了 vx/vy，与寄存器语义相反）
                        float vy = ReadFloat(result[0], result[1]);
                        float vx = ReadFloat(result[2], result[3]);
                        float wz = ReadFloat(result[4], result[5]);
                        Log($"  CMD: vx={vx:F3}(右+), vy={vy:F3}(前+), wz={wz:F3}");
                    }
                }

                return result;
            }
        }

        private void WriteMultipleRegisters(ushort startAddr, ushort[] regs)
        {
            lock (_lock)
            {
                byte[] req = BuildWriteRequest(startAddr, regs);
                byte[] resp = SendAndReceive(req, 8);
                if (resp == null)
                    throw new TimeoutException($"写超时: addr={startAddr} count={regs.Length}");

                if (resp.Length != 8)
                    throw new TimeoutException(
                        $"写响应截断: addr={startAddr}, 收到 {resp.Length}/8 字节（多主冲突/线缆）");

                if (resp[0] != SlaveId || resp[1] != 0x10)
                    throw new InvalidOperationException($"写响应错误: slave={resp[0]} func={resp[1]}");

                // CRC 校验
                ushort rxCrc = (ushort)(resp[7] << 8 | resp[6]);
                ushort calcCrc = Crc16(resp, 0, 6);
                if (rxCrc != calcCrc)
                    throw new InvalidOperationException($"写CRC错误");
            }
        }

        /// <summary>
        /// RS485 半双工通信：发 → 收 → 清残留。
        ///
        /// 2026-09-23 改动：发送后**立即**开始 ReadAvailable，不再 Thread.Sleep(30+ms)。
        /// 原因：原 Thread.Sleep 会让所有数据堆在 USB 串口驱动 buffer 里再一次性读出，
        ///   ReadAvailable 看到的 chunk 全是 t≈0ms，**无法分辨"固件中途停发"vs"传输完成但被踩坏"**。
        /// 现在让 ReadAvailable 实时记录每个 chunk 的到达时刻和字节间隙：
        ///   - 固件停发：到某字节后突然长 silence（lastByteAt 与 totalMs 之间有大缝）
        ///   - 数据被踩坏：所有字节按正常节奏到达，但 hex dump 显示内容异常/CRC 错
        /// ReadAvailable 内部 500ms 总超时已涵盖"等首字节+传输"全流程。
        /// </summary>
        private byte[] SendAndReceive(byte[] req, int expectedLen, bool verbose = true)
        {
            // 1. 清空输入缓冲
            _port.DiscardInBuffer();

            // 2. 发送（不需要 Flush —— USB 串口驱动会自动发完）
            _port.Write(req, 0, req.Length);

            // 3. 立即开始读响应（ReadAvailable 内部 500ms 总超时）
            byte[] rx = ReadAvailable(expectedLen, verbose);

            // 4. 读完全部响应后，丢弃可能残留的回声/垃圾字节
            try { _port.DiscardInBuffer(); } catch { }

            if (verbose)
            {
                if (rx == null)
                    Log($"TIMEOUT: expected {expectedLen} bytes, got 0");
                else
                    Log($"OK: {req.Length}→{rx.Length} bytes");
            }

            return rx;
        }

        /// <summary>
        /// 读取串口数据。只靠"读到足够字节"或"总超时"结束。
        /// 不再用"10ms没数据就截断"——这是大帧丢失的根因。
        ///
        /// 诊断日志（2026-09-23 新增）：
        ///   - 逐 chunk 记录到达时刻 + 累计字节 + hex
        ///   - 计算字节间最大间隔（maxGap），区分"固件中途停发"vs"数据被踩坏"
        ///   - 失败时打印最后字节到达时间和后续静默时长
        ///   - 完整 hex dump 用于人工核对帧内容
        /// </summary>
        private byte[] ReadAvailable(int expectedLen, bool verbose = true)
        {
            var ms = new MemoryStream();
            var sw = Stopwatch.StartNew();
            long firstByteMs = -1;
            long lastByteMs = 0;
            long maxGapMs = 0;
            int chunkCount = 0;
            var chunksLog = new StringBuilder();

            while (ms.Length < expectedLen)
            {
                int available;
                try { available = _port.BytesToRead; }
                catch { break; }

                if (available > 0)
                {
                    byte[] buf = new byte[available];
                    int n = _port.Read(buf, 0, available);
                    long nowMs = sw.ElapsedMilliseconds;

                    if (firstByteMs < 0) firstByteMs = nowMs;
                    if (lastByteMs > 0)
                    {
                        long gap = nowMs - lastByteMs;
                        if (gap > maxGapMs) maxGapMs = gap;
                    }
                    ms.Write(buf, 0, n);
                    lastByteMs = nowMs;
                    chunkCount++;

                    if (verbose)
                    {
                        chunksLog.Append($"[chunk#{chunkCount} t={nowMs}ms off={ms.Length - n}..{ms.Length} len={n}] ");
                        chunksLog.Append(BitConverter.ToString(buf, 0, n));
                        chunksLog.Append('\n');
                    }
                }

                if (ms.Length >= expectedLen) break;

                // 总超时 500ms
                if (sw.ElapsedMilliseconds > 500) break;

                Thread.Sleep(1);
            }
            sw.Stop();

            long totalMs = sw.ElapsedMilliseconds;
            byte[] all = ms.ToArray();
            bool isShort = all.Length < expectedLen;

            // ---- 诊断输出 ----
            if (verbose)
            {
                Log($"--- ReadAvailable: expected={expectedLen} got={all.Length} " +
                    $"time={totalMs}ms chunks={chunkCount} firstByteAt={firstByteMs}ms " +
                    $"lastByteAt={lastByteMs}ms maxGap={maxGapMs}ms ---");

                if (chunksLog.Length > 0)
                    Log(chunksLog.ToString());

                Log("[Full hex] " + BitConverter.ToString(all));

                if (isShort)
                {
                    Log($"  TIMEOUT: got {all.Length}/{expectedLen} bytes, " +
                        $"last byte at t={lastByteMs}ms, " +
                        $"then {(totalMs - lastByteMs)}ms silence — " +
                        $"(固件停发？还是 USB 缓冲未刷新？看 maxGap 和 silence 比例)");
                }
                else if (maxGapMs > 20)
                {
                    // 收齐了但中间有大缝——可能是 USB 批量传输抖动，也可能固件中段停顿
                    Log($"  WARN: maxGap={maxGapMs}ms (>20ms) — 传输过程中有停顿，但最终收齐");
                }
            }

            return all.Length > 0 ? all : null;
        }

        // ========== 帧构造 ==========

        private static byte[] BuildReadRequest(ushort addr, ushort count)
        {
            byte[] frame =
            {
                SlaveId, 0x03,
                (byte)(addr >> 8), (byte)(addr & 0xFF),
                (byte)(count >> 8), (byte)(count & 0xFF),
                0, 0
            };
            ushort crc = Crc16(frame, 0, 6);
            frame[6] = (byte)(crc & 0xFF);
            frame[7] = (byte)(crc >> 8);
            return frame;
        }

        private static byte[] BuildWriteRequest(ushort addr, ushort[] regs)
        {
            int n = regs.Length;
            byte[] frame = new byte[7 + n * 2 + 2];
            frame[0] = SlaveId;
            frame[1] = 0x10;
            frame[2] = (byte)(addr >> 8);
            frame[3] = (byte)(addr & 0xFF);
            frame[4] = (byte)(n >> 8);
            frame[5] = (byte)(n & 0xFF);
            frame[6] = (byte)(n * 2);
            for (int i = 0; i < n; i++)
            {
                frame[7 + 2 * i]     = (byte)(regs[i] >> 8);
                frame[7 + 2 * i + 1] = (byte)(regs[i] & 0xFF);
            }
            ushort crc = Crc16(frame, 0, 7 + n * 2);
            frame[7 + n * 2]     = (byte)(crc & 0xFF);
            frame[7 + n * 2 + 1] = (byte)(crc >> 8);
            return frame;
        }

        // ========== 工具方法 ==========

        private static ushort Crc16(byte[] data, int offset, int length)
        {
            ushort crc = 0xFFFF;
            for (int i = offset; i < offset + length; i++)
            {
                crc ^= data[i];
                for (int j = 0; j < 8; j++)
                {
                    if ((crc & 1) != 0)
                        crc = (ushort)((crc >> 1) ^ 0xA001);
                    else
                        crc >>= 1;
                }
            }
            return crc;
        }

        private static void WriteFloat(ushort[] buf, int idx, float f)
        {
            byte[] b = BitConverter.GetBytes(f);
            if (BitConverter.IsLittleEndian) Array.Reverse(b);
            buf[idx]     = (ushort)((b[0] << 8) | b[1]);
            buf[idx + 1] = (ushort)((b[2] << 8) | b[3]);
        }

        private static float ReadFloat(ushort hi, ushort lo)
        {
            // 组装大端 32 位值（与 STM32 寄存器存储顺序一致）
            uint u = ((uint)hi << 16) | lo;
            // 在 LE 系统上，GetBytes(u) 直接给出 float 的 LE 表示
            // 不需要 Reverse —— ToSingle 在 LE 系统上直接能正确解析
            byte[] b = BitConverter.GetBytes(u);
            return BitConverter.ToSingle(b, 0);
        }

        public void Dispose()
        {
            _port?.Dispose();
        }
    }

    public struct MotorState
    {
        public ushort Err;
        public float Pos;
        public float Vel;
        public float Torque;
        public ushort TempMos;
        public ushort TempRotor;
    }

    /// <summary>
    /// IMU 姿态块 + 姿态四元数 + IST8310 磁力计诊断解析结果。
    /// 字段口径与固件一致：roll/pitch/yaw 单位 deg，gyro 单位 rad/s，temp_x10 单位 ℃×10。
    /// 四元数 (Qw, Qx, Qy, Qz) 为 body→earth，已归一化；当 ‖q‖≈0 时应回退用欧拉角。
    /// 磁力计字段（2026-09-23 新增，接口文档.md §6.9）：MagX/Y/Z 为未校准原始磁场 μT，
    /// MagNorm 为本机算出的三轴模值（校准时观察其在各姿态下是否恒定）。
    /// ⚠️ 2026-11-12：原【临时诊断】区 MagRawX…MagRecover（0x0184~0x018C）已随固件
    /// 提交 cbc867a 一并删除。健康判据改用 MagActive + MagInitErr + MagX/Y/Z 是否变化，
    /// 见 AttitudeWindow.UpdateMagDiag()。
    /// </summary>
    public struct ImuData
    {
        public float Roll;      // deg, 右倾为正
        public float Pitch;     // deg, 抬头为正
        public float Yaw;       // deg, 逆时针为正（九轴不累积漂移；六轴会漂，见 MagActive）
        public float GyroX;     // rad/s
        public float GyroY;     // rad/s
        public float GyroZ;     // rad/s
        public float AutoDuty;  // %, 自动模式当前输出占空比
        public ushort Status;   // 0=离线 1=加热中 2=运行 3=错误
        public short TempX10;   // ℃×10，如 343 = 34.3℃
        public float TiltTheta; // 车体 z 轴与竖直向上的夹角，0~180°
        public float Qw;        // 四元数实部
        public float Qx;        // 四元数 X 分量
        public float Qy;        // 四元数 Y 分量
        public float Qz;        // 四元数 Z 分量
        // ---- IST8310 磁力计 / 九轴融合（§6.9）----
        public ushort MagEnable;  // 0x014A: 0=强制六轴 1=允许九轴（读写、断电保持）
        public ushort MagActive;  // 0x014B: 0=当前六轴运行 1=当前九轴运行
        public ushort MagInitErr; // 0x017C: 0=成功 0x40=WHO_AM_I 失败 1~4=配置校验失败
        public float MagX;        // μT, X 轴原始磁场（未做硬铁/软铁校准）
        public float MagY;        // μT, Y 轴
        public float MagZ;        // μT, Z 轴
        public float MagNorm;     // μT, √(x²+y²+z²)，本机计算

        // ---- 运动控制输出区（0x0190~0x01A7，2026-09-30 新增 · 接口文档.md §6.10）----
        public float AccelX;        // m/s², 机体系**比力** X（含重力，固件不减）
        public float AccelY;        // m/s²
        public float AccelZ;        // m/s², 静止水平时 ≈ +9.8
        public float CovRoll;       // rad², 姿态协方差对角 [0]（roll 的**方差**）
        public float CovPitch;      // rad², 对角 [4]
        public float CovYaw;        // rad², 对角 [8] —— 未标定前远大于前两项（默认 σ 10° vs 1°）
        public float CovOffDiagMax; // 非对角 6 项的 |·| 最大值。**契约自检**：固件保证恒 0，
                                    // 读到非 0 ⇒ 地址/字序错位（不是传感器问题）
    }

    /// <summary>
    /// ADS1256 采集卡快照（接口文档.md §6.11，0x01A8~0x01C3，只读）。
    /// 下标 0~3 对应 **AIN0~AIN3**；四路是**单 ADC 轮流切换采样**，不是同步采样
    /// （1kSPS + 丢弃切换后第一拍 ⇒ 每通道约 60~80 Hz）。
    /// ⚠️ Status≠0 时 Volts/Raw 是**最后一次成功值**，SEQ 不再递增 —— 判断"没数据"要看 SEQ，
    ///    不能看电压是否为 0。
    /// </summary>
    public struct AdsSnapshot
    {
        public ushort  Status;      // 0=正常 1=DRDY 超时 2=初始化失败 3=SPI 错误
        public ushort  Seq;         // 成功扫描计数，故障时停住
        public float[] Volts;       // V，AIN0~AIN3（固件换算：code×5/8388608，不加 2.5）
        public int[]   Raw;         // 24bit 符号扩展后的原始码；负向饱和=0x800000
        public float   V5;          // 5V 母线监测（预留，当前恒 0）
        public float[] Press;       // 工程量 P0~P3（固件预留，当前恒 0；换算在上位机做）
    }

    /// <summary>
    /// 单路风机状态（接口文档.md §6.2）。
    /// 字段口径：+0 FAN_RUN(uint16) +2/+3 FAN_PULSE(float32 ABCD)
    /// +4/+5 FAN_RPM(float32) +6/+7 FAN_DUTY_FB(float32, 取实际 CCR 值)
    /// 注意：风机无温度通道，+8/+9 恒 0，不解析。
    /// </summary>
    public struct FanState
    {
        public ushort Run;      // 运行标志：占空比>0 为 1，否则 0
        public float  Pulse;     // FG 脉冲累计计数（float32, 长时间运行精度会下降）
        public float  Rpm;       // 实测转速 RPM（约 60 RPM 分辨率，PPR 硬编码为 2）
        public float  DutyFb;    // 当前输出占空比 0~100（取实际 CCR 值，非 0x0100）
    }

    /// <summary>
    /// 风机自动模式参数区（0x0140~0x014F）的子集。
    /// 只取与 LUT 模式前置条件相关的字段，预留位（如 KP_*/MAG_*）不解析。
    /// </summary>
    public struct FanParams
    {
        public ushort Mode;         // 0x0140: 0=手动 1=线性 2=查表
        public ushort AutoEn;       // 0x0141: 自动总开关，与 Mode 同时非 0 才接管输出
        public ushort DutyFlat;     // 0x0142: 水平基准占空比（仅线性模式）
        public ushort DutyMin;      // 0x0143: 输出下限，必须 > 0（两模式都生效）
        public ushort DutyMax;      // 0x0144: 输出上限（两模式都生效）
        public ushort SlopeGain;    // 0x0145: 坡度增益（仅线性模式）
        public short  PitchOffset;  // 0x0148: 俯仰零位偏置（整数度）
        public short  RollOffset;   // 0x0149: 横滚零位偏置（整数度）
        public ushort HeaterPwm;   // 0x014F: 加热 PWM 诊断值 0~4500
    }

    /// <summary>
    /// LUT 模式前置条件检查结果（一次 FC03 0x0140~0x016F 读出）。
    /// UI 应据此刷 7 个红绿灯：IMU_STATUS==2 / LUT_MAGIC==0xA5C3 / LUT 13 格非全 0
    /// / FAN_AUTO_EN==1 / FAN_MODE==2 / DUTY_MIN>0 / OFFSET 已校（水平台面时 roll/pitch≈0）。
    /// </summary>
    public struct FanPreCheck
    {
        public ushort   ImuStatus;  // 0x015E
        public ushort   LutMagic;    // 0x016D
        public ushort[] Lut;         // 0x0160~0x016C, 13 只
        public FanParams Params;     // 0x0140~0x014F
        public float    TiltTheta;   // 0x016E 实时倾角 0~180°
        public float    AutoDuty;    // 0x015C 自动模式当前输出占空比（手动模式恒 0）
    }
}
