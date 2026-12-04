using System;
using BaslerCamera;

namespace MultiCameraCalibration
{
    /// <summary>
    /// 控制单台相机的 Line1 输出。手动开关使用静态电平，逐台取像前切换到曝光同步。
    /// 海康等设备使用线路反相，迈德威视 ChinaVision 固件使用 Out0 的 GPIO 和频闪模式。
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

        /// <summary>手动输出已激活或仍需清理，断开设备前应将该线路置为非激活电平。</summary>
        private bool manualOutput;

        /// <summary>通用设备的静态信号源原始电平。它决定手动输出熄灭时所需的 LineInverter 值。</summary>
        private bool manualIdleInverter;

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
        /// 将 Line1 配置为曝光同步。先关闭可能仍激活的手动电平，再选择曝光事件和启用频闪。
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
            {
                // 有的机型在 ExposureActive 下也保留独立的频闪开关，手动模式可能已关闭它。
                TrySetStrobeEnabled(true);
                return;
            }

            // 海康的 ExposureStartActive 使用独立的频闪宽度和延迟节点。宽度为零时跟随曝光。
            Check(device.MV_CC_SetEnumValueByString_NET("LineSource", "ExposureStartActive"), "设置 Line1 曝光同步信号源");
            Check(device.MV_CC_SetBoolValue_NET("StrobeEnable", true), "启用 Line1 频闪");
            Check(device.MV_CC_SetIntValueEx_NET("StrobeLineDuration", 0), "设置 Line1 频闪跟随曝光时长");
            ResetDelay("StrobeLineDelay");
            ResetDelay("StrobeLinePreDelay");
        }

        /// <summary>
        /// 将本机 Line1 切到静态电平输出，并按请求打开或关闭光源。海康设备关闭频闪并切换反相，
        /// ChinaVision 使用通用输出模式和低电平有效的 GPOut0。调用时该相机须处于空闲状态。
        /// </summary>
        /// <param name="enabled">为真时保持手动点亮，为假时保持手动熄灭。两种状态均保持静态电平模式。</param>
        /// <exception cref="InvalidOperationException">MVS 无法切换输出模式或电平。</exception>
        internal void SetManual(bool enabled)
        {
            if (mindVision)
            {
                // 设为通用输出后只控制 Out0，不改变其他线路的配置。
                Check(device.MV_CC_SetEnumValue_NET("Out0Mod", 0x8), "将 Line1 切到通用输出");
                manualOutput = true;
                Check(device.MV_CC_SetIntValueEx_NET("GPOut0", enabled ? 0 : 1), "设置 Line1 手动电平");
            }
            else
            {
                SelectLine1();
                manualIdleInverter = TrySetStrobeEnabled(false) ? false : SelectStaticSource();
                manualOutput = true;
                Check(device.MV_CC_SetBoolValue_NET("LineInverter", enabled != manualIdleInverter), "设置 Line1 电平反转");
            }
            manualOutput = enabled;
        }

        /// <summary>
        /// 在当前静态模式下关闭可能仍激活的手动输出，用于采集前和关闭设备前。
        /// 只有 SDK 确认成功后才清除待清理状态，失败时允许相机关闭流程再次尝试。
        /// </summary>
        /// <exception cref="InvalidOperationException">MVS 无法把 Line1 恢复为空闲状态。</exception>
        internal void ReleaseManualOutput()
        {
            if (!manualOutput)
                return;

            if (mindVision)
                Check(device.MV_CC_SetIntValueEx_NET("GPOut0", 1), "关闭 Line1 手动输出");
            else
            {
                SelectLine1();
                Check(device.MV_CC_SetBoolValue_NET("LineInverter", manualIdleInverter), "关闭 Line1 手动输出");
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
        /// 为没有独立频闪开关的 GenICam 设备选择静态用户输出信号。保留用户输出位的原值，
        /// 由 Line1 的反相位决定本线路电平，避免修改可能被其他线路使用的同一输出位。
        /// </summary>
        /// <returns>静态源的原始高低电平，也是在本线路熄灭时需要设置的反相值。</returns>
        /// <exception cref="InvalidOperationException">设备不支持读取或为当前线路选择静态用户输出。</exception>
        private bool SelectStaticSource()
        {
            Check(device.MV_CC_SetEnumValueByString_NET("UserOutputSelector", "UserOutput0"), "选择静态用户输出");
            bool level = false;
            Check(device.MV_CC_GetBoolValue_NET("UserOutputValue", ref level), "读取静态用户输出电平");
            Check(device.MV_CC_SetEnumValueByString_NET("LineSource", "UserOutput0"), "将 Line1 切到静态用户输出");
            return level;
        }

        /// <summary>切换已选 Line1 的独立频闪开关。开关存在时读回当前状态，只有需要切换时才写入。</summary>
        /// <param name="enabled">为真时启用频闪，为假时停止曝光事件驱动的输出。</param>
        /// <returns>开关可用且已达到所需状态时为真；该节点不可用时为假。</returns>
        /// <exception cref="InvalidOperationException">可用开关的读取或写入失败。</exception>
        private bool TrySetStrobeEnabled(bool enabled)
        {
            const string node = "StrobeEnable";
            bool current = false;
            int status = device.MV_CC_GetBoolValue_NET(node, ref current);
            if (IsNodeUnavailable(node, status))
                return false;
            Check(status, "读取 Line1 的频闪开关");
            if (current != enabled)
                Check(device.MV_CC_SetBoolValue_NET(node, enabled), enabled ? "启用 Line1 频闪" : "停用 Line1 频闪");
            return true;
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
            if (IsNodeUnavailable(node, status))
                return;
            Check(status, $"读取 Line1 的 {node}");
            if (value.nCurValue != 0)
                Check(device.MV_CC_SetIntValueEx_NET(node, 0), $"清零 Line1 的 {node}");
        }

        /// <summary>判断失败是否来自设备当前未实现或未提供的可选节点。其他 SDK 错误由调用方报告。</summary>
        /// <param name="node">发生读取失败的 GenICam 节点名称。</param>
        /// <param name="status">MVS 读取节点时返回的状态码。</param>
        /// <returns>确认可选节点不可用时为真，节点可用或原因未知时为假。</returns>
        private bool IsNodeUnavailable(string node, int status)
        {
            if (status == MvCamera.MV_E_SUPPORT || status == MvCamera.MV_E_GC_PROPERTY)
                return true;
            if (status != MvCamera.MV_E_GC_ACCESS)
                return false;

            var access = MvCamera.MV_XML_AccessMode.AM_Undefined;
            return device.MV_XML_GetNodeAccessMode_NET(node, ref access) == MvCamera.MV_OK &&
                (access == MvCamera.MV_XML_AccessMode.AM_NI || access == MvCamera.MV_XML_AccessMode.AM_NA);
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
