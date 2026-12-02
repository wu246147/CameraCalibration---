using System;
using BaslerCamera;

namespace MultiCameraCalibration
{
    /// <summary>
    /// 控制单台相机的 Line1 输出。海康等设备使用曝光事件和线路反相，
    /// 迈德威视 ChinaVision 固件使用 Out0 频闪和 GPIO 模式。
    /// 本对象借用已打开的 MVS 句柄，不负责关闭设备。相机组负责串行调用并在关闭前撤销手动输出。
    /// </summary>
    internal sealed class CameraLine1
    {
        /// <summary>借用的设备句柄，在相机组关闭前有效。</summary>
        private readonly MvCamera device;

        /// <summary>错误定位使用的相机编号和序列号。</summary>
        private readonly CameraInput input;

        /// <summary>该设备是否使用 ChinaVision 的 Out0 和 GPOut0 节点。</summary>
        private readonly bool mindVision;

        /// <summary>已进入或尝试进入手动输出，关闭前须将输出恢复为非激活状态。</summary>
        private bool manualOutput;

        /// <summary>
        /// 保存 Line1 控制所需的相机信息。构造时不访问设备，避免影响只使用取像功能的调用方。
        /// </summary>
        /// <param name="device">所属相机组持有的已打开设备，操作期间须保持有效。</param>
        /// <param name="input">用于标记设备错误的相机配置。</param>
        /// <param name="mindVision">为真时采用已识别的 ChinaVision 固件节点和枚举值。</param>
        internal CameraLine1(MvCamera device, CameraInput input, bool mindVision)
        {
            this.device = device;
            this.input = input;
            this.mindVision = mindVision;
        }

        /// <summary>
        /// 将 Line1 配置为随曝光输出，灯在曝光开始时打开。先撤销手动输出。
        /// ChinaVision 脉宽按设备当前曝光计算，海康频闪节点以零脉宽跟随曝光。
        /// 调用时须已完成曝光设置，且没有正在执行的触发。
        /// </summary>
        /// <exception cref="InvalidOperationException">设备不支持必需的输出参数，或 MVS 无法设置。</exception>
        internal void UseExposureSync()
        {
            ReleaseManualOutput();
            if (mindVision)
            {
                var duration = new MvCamera.MVCC_FLOATVALUE();
                Check(device.MV_CC_GetFloatValue_NET("ExposureTime", ref duration), "读取频闪所需的曝光时间");
                if (!(duration.fCurValue > 0) || float.IsInfinity(duration.fCurValue))
                    throw new InvalidOperationException($"相机 {input.Id} 的曝光时间无效，无法计算 Line1 频闪脉宽。");

                // 沿用参考工程的半自动频闪。该固件把第一路物理输出映射为 Out0。
                Check(device.MV_CC_SetEnumValue_NET("StrobeMode", 1), "设置 Line1 半自动频闪");
                Check(device.MV_CC_SetIntValueEx_NET("StrobeDelay", 0), "清零 Line1 频闪延时");
                Check(device.MV_CC_SetIntValueEx_NET("StrobeWidth", checked((long)Math.Ceiling(duration.fCurValue))),
                    "按曝光时间设置 Line1 频闪脉宽");
                Check(device.MV_CC_SetEnumValue_NET("Out0Mod", 0x9), "将 Line1 切到频闪输出");
                Check(device.MV_CC_SetEnumValue_NET("StrobeEnable", 1), "启用 Line1 频闪");
                return;
            }

            SelectLine1();
            Check(device.MV_CC_SetBoolValue_NET("LineInverter", false), "设置 Line1 为非反相输出");
            if (device.MV_CC_SetEnumValueByString_NET("LineSource", "ExposureActive") == MvCamera.MV_OK)
                return;

            // 海康的 ExposureStartActive 使用独立的频闪宽度和延迟节点。宽度为零时跟随曝光。
            Check(device.MV_CC_SetEnumValueByString_NET("LineSource", "ExposureStartActive"), "设置 Line1 曝光同步信号源");
            Check(device.MV_CC_SetIntValueEx_NET("StrobeLineDuration", 0), "设置 Line1 频闪跟随曝光时长");
            ResetDelay("StrobeLineDelay");
            ResetDelay("StrobeLinePreDelay");
            Check(device.MV_CC_SetBoolValue_NET("StrobeEnable", true), "启用 Line1 频闪");
        }

        /// <summary>
        /// 控制本机 Line1 常亮。ChinaVision 使用 GPOut0，其他支持的设备通过反相使曝光信号在空闲时有效。
        /// 关闭常亮会恢复本机曝光同步。调用方须保证手动点亮期间本机不进行取像。
        /// </summary>
        /// <param name="enabled">为真时独立点亮光源，为假时撤销手动输出并恢复曝光同步。</param>
        /// <exception cref="InvalidOperationException">MVS 无法切换输出模式或电平。</exception>
        internal void SetManual(bool enabled)
        {
            if (!enabled)
            {
                UseExposureSync();
                return;
            }

            if (mindVision)
            {
                // 设为通用输出后只控制 Out0，不改变其他线路的配置。
                Check(device.MV_CC_SetEnumValue_NET("Out0Mod", 0x8), "将 Line1 切到通用输出");
                manualOutput = true;
                Check(device.MV_CC_SetIntValueEx_NET("GPOut0", 1), "打开 Line1 手动输出");
            }
            else
            {
                UseExposureSync();
                // 当前设备只等待软件触发。反相令曝光信号在空闲时保持有效，采集前恢复正常极性。
                manualOutput = true;
                Check(device.MV_CC_SetBoolValue_NET("LineInverter", true), "打开 Line1 手动输出");
            }
        }

        /// <summary>
        /// 撤销可能残留的手动输出，用于采集前和关闭设备前。
        /// 只有 SDK 确认成功后才清除状态，失败时允许相机关闭流程再次尝试。
        /// </summary>
        /// <exception cref="InvalidOperationException">MVS 无法把 Line1 恢复为空闲状态。</exception>
        internal void ReleaseManualOutput()
        {
            if (!manualOutput)
                return;

            if (mindVision)
                Check(device.MV_CC_SetIntValueEx_NET("GPOut0", 0), "关闭 Line1 手动输出");
            else
            {
                SelectLine1();
                Check(device.MV_CC_SetBoolValue_NET("LineInverter", false), "关闭 Line1 手动输出");
            }
            manualOutput = false;
        }

        /// <summary>
        /// 将 GenICam 数字 I/O 选择器定位到 Line1。后续参数写入均作用于所选线路。
        /// </summary>
        /// <exception cref="InvalidOperationException">设备没有可选的 Line1 节点。</exception>
        private void SelectLine1()
        {
            Check(device.MV_CC_SetEnumValueByString_NET("LineSelector", "Line1"), "选择 Line1");
        }

        /// <summary>
        /// 清零设备提供的频闪偏移节点。只读且已为零的节点无需写入，设备明确未提供的节点可以跳过。
        /// 已提供的节点若不能读取或清零，则报告对应的 SDK 错误。
        /// </summary>
        /// <param name="node">Line1 的频闪延时或提前量节点名称，数值单位为微秒。</param>
        /// <exception cref="InvalidOperationException">有效节点无法读取或写入。</exception>
        private void ResetDelay(string node)
        {
            var value = new MvCamera.MVCC_INTVALUE_EX();
            int status = device.MV_CC_GetIntValueEx_NET(node, ref value);
            if (status == MvCamera.MV_E_SUPPORT || status == MvCamera.MV_E_GC_PROPERTY)
                return;
            if (status == MvCamera.MV_E_GC_ACCESS)
            {
                var access = MvCamera.MV_XML_AccessMode.AM_Undefined;
                if (device.MV_XML_GetNodeAccessMode_NET(node, ref access) == MvCamera.MV_OK &&
                    (access == MvCamera.MV_XML_AccessMode.AM_NI || access == MvCamera.MV_XML_AccessMode.AM_NA))
                    return;
            }
            Check(status, $"读取 Line1 的 {node}");
            if (value.nCurValue != 0)
                Check(device.MV_CC_SetIntValueEx_NET(node, 0), $"清零 Line1 的 {node}");
        }

        /// <summary>
        /// 将失败的 MVS 操作转换为带相机身份、操作描述和错误码的异常。
        /// </summary>
        /// <param name="status">SDK 返回值，仅 MV_OK 表示成功。</param>
        /// <param name="operation">用于定位输出配置错误的操作描述。</param>
        /// <exception cref="InvalidOperationException">SDK 返回非成功状态。</exception>
        private void Check(int status, string operation)
        {
            if (status != MvCamera.MV_OK)
                throw new InvalidOperationException($"相机 {input.Id}（{input.Serial}）{operation}失败，MVS 错误码 0x{status:X8}。");
        }
    }
}
