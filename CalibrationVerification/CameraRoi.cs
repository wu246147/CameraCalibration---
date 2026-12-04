using System;
using System.Xml.Linq;
using BaslerCamera;

namespace CalibrationVerification
{
    /// <summary>
    /// 保存 Param.xml 中与取像窗口有关的设置。行列偏移属于翻转后的完整图像坐标系，
    /// 用于将局部像素还原至内参使用的像素坐标。设置设备时另行换算翻转轴的硬件偏移。
    /// 实例构建后不可变，可在后台加载、设置或重建时读取。
    /// </summary>
    internal sealed class CameraRoi
    {
        /// <summary>期望的取像窗口宽度和高度，均为正整数像素。</summary>
        internal readonly int Width, Height;

        /// <summary>取像窗口左上角在内参坐标中的列、行，均为非负整数像素。</summary>
        internal readonly int OffsetX, OffsetY;

        /// <summary>是否翻转设备输出的对应轴，与参考工程保存参数时的坐标方向一致。</summary>
        private readonly bool reverseX, reverseY;

        /// <summary>已配置并在线读回核对的设备水平翻转，坐标偏移仍使用标定像素方向。</summary>
        internal bool DeviceReverseX => reverseX;

        /// <summary>已配置并在线读回核对的设备垂直翻转，坐标偏移仍使用标定像素方向。</summary>
        internal bool DeviceReverseY => reverseY;

        /// <summary>配置中的传感器最大宽高，单位为像素。缺少时为零，仅允许对应轴未翻转。</summary>
        private readonly int sensorWidth, sensorHeight;

        /// <summary>
        /// 解析有效的 CamParam 根节点并校验 ROI。会按传感器尺寸校验边界，
        /// 因为内参文件记录的图像尺寸可以小于设备允许的取像范围。
        /// </summary>
        /// <param name="settings">已有的 CamParam 根元素，包含宽高、偏移和可选翻转节点。</param>
        /// <exception cref="FormatException">必需的像素字段缺失、数值无效、窗口越界或翻转缺少传感器尺寸。</exception>
        private CameraRoi(XElement settings)
        {
            Width = ReadInt(settings, "SizeWidth", 1);
            Height = ReadInt(settings, "SizeHeight", 1);
            OffsetX = ReadInt(settings, "OffsetX", 0);
            OffsetY = ReadInt(settings, "OffsetY", 0);
            reverseX = (bool?)settings.Element("ReverseX") ?? false;
            reverseY = (bool?)settings.Element("ReverseY") ?? false;
            sensorWidth = settings.Element("WidthMax") == null ? 0 : ReadInt(settings, "WidthMax", 1);
            sensorHeight = settings.Element("HeightMax") == null ? 0 : ReadInt(settings, "HeightMax", 1);
            if ((sensorWidth != 0 && (long)OffsetX + Width > sensorWidth) || (reverseX && sensorWidth == 0))
                throw new FormatException("水平 ROI 超出 WidthMax，或启用 ReverseX 时缺少 WidthMax。");
            if ((sensorHeight != 0 && (long)OffsetY + Height > sensorHeight) || (reverseY && sensorHeight == 0))
                throw new FormatException("垂直 ROI 超出 HeightMax，或启用 ReverseY 时缺少 HeightMax。");
        }

        /// <summary>
        /// 从参考布局中的 Param.xml 读取取像 ROI 和关联的像素方向。本方法不读取设备绑定、曝光和增益字段。
        /// </summary>
        /// <param name="path">当前相机的 Param.xml 完整路径。</param>
        /// <returns>经校验的 ROI，其宽高和偏移均以像素为单位。</returns>
        /// <exception cref="System.IO.IOException">配置文件缺失或无法读取。</exception>
        /// <exception cref="System.Xml.XmlException">配置文件不符合 XML 格式。</exception>
        /// <exception cref="FormatException">根节点或 ROI 字段无效。</exception>
        internal static CameraRoi Load(string path)
        {
            XElement settings = XElement.Load(path);
            if (settings.Name != "CamParam")
                throw new FormatException("Param.xml 根节点应为 CamParam。");
            return new CameraRoi(settings);
        }

        /// <summary>
        /// 没有取像窗口配置时，连接阶段从设备核对尺寸、硬件偏移和翻转状态。
        /// 只接受与内参尺寸一致且从原生像素原点开始的图像，避免把未知裁剪起点或方向用于投影。
        /// </summary>
        /// <param name="device">当前线程独占使用的 MVS 设备，已打开但尚未启动采集流。</param>
        /// <param name="name">用于报告几何节点读取失败或窗口不匹配的相机名称。</param>
        /// <param name="width">内参使用的图像宽度，单位为像素，须为正数。</param>
        /// <param name="height">内参使用的图像高度，单位为像素，须为正数。</param>
        /// <exception cref="InvalidOperationException">硬件节点无法读取，或设备宽高、偏移、方向不符合默认取像条件。</exception>
        /// <remarks>只读取设备状态。使用此模式的内参须建立在原点为零且不翻转的图像上。</remarks>
        internal static void VerifyCalibrationWindow(MvCamera device, string name, int width, int height)
        {
            var window = ReadDeviceRoi(device, name);
            if (window.Width != width || window.Height != height || window.X != 0 || window.Y != 0 ||
                window.ReverseX || window.ReverseY)
                throw new InvalidOperationException($"{name} 当前取像为 {window.Width}×{window.Height}，" +
                    $"硬件偏移 X={window.X}、Y={window.Y}，水平翻转{(window.ReverseX ? "开启" : "关闭")}、垂直翻转{(window.ReverseY ? "开启" : "关闭")}。" +
                    $"默认采集要求内参尺寸 {width}×{height}、零偏移且无翻转。请恢复标定时的取像设置，或勾选「按 Param.xml 设置采集 ROI」。");
        }

        /// <summary>
        /// 在采集流启动前保存原设置并应用指定 ROI，向设备读回实际参数后才允许使用它重建。
        /// 如果设置部分生效后遇到错误，尝试恢复快照，同时保留原始错误和恢复错误。
        /// </summary>
        /// <param name="device">当前线程独占使用的 MVS 设备，已打开但尚未启动采集流。</param>
        /// <param name="name">用于定位设置错误的相机名称。</param>
        /// <returns>在停止采集后、关闭设备前恢复原设置的操作。设备原本匹配时返回空值。</returns>
        /// <exception cref="InvalidOperationException">无法读取、写入或确认设备参数，或翻转所需的传感器尺寸不一致。</exception>
        /// <exception cref="AggregateException">设置 ROI 和恢复原设置均失败。</exception>
        internal Action Apply(MvCamera device, string name)
        {
            if ((reverseX && ReadDeviceInt(device, name, "WidthMax") != sensorWidth) ||
                (reverseY && ReadDeviceInt(device, name, "HeightMax") != sensorHeight))
                throw new InvalidOperationException($"{name} 的传感器尺寸与 Param.xml 不一致，无法换算翻转后的 ROI 偏移。");

            var original = ReadDeviceRoi(device, name);
            // 参考工程用翻转后坐标保存 ROI，设备的 Offset 节点则使用翻转前的硬件起点。
            var target = (Width: (long)Width, Height: (long)Height,
                X: (long)(reverseX ? sensorWidth - Width - OffsetX : OffsetX),
                Y: (long)(reverseY ? sensorHeight - Height - OffsetY : OffsetY), ReverseX: reverseX, ReverseY: reverseY);
            if (original == target)
                return null;

            Action restore = () => WriteDeviceRoi(device, name, original);
            try
            {
                WriteDeviceRoi(device, name, target);
                return restore;
            }
            catch (Exception error)
            {
                try
                {
                    restore();
                }
                catch (Exception restoreError)
                {
                    throw new AggregateException(error, restoreError);
                }
                throw;
            }
        }

        /// <summary>
        /// 从 CamParam 读取必需的整数字段并校验最小值，保持 XML 数值的区域无关性。
        /// </summary>
        /// <param name="settings">CamParam 根元素。</param>
        /// <param name="node">必需的 ROI 子节点名称。</param>
        /// <param name="minimum">该字段允许的最小整数值。</param>
        /// <returns>校验后的整数，单位为像素。</returns>
        /// <exception cref="FormatException">节点缺失、格式无效或小于最小值。</exception>
        private static int ReadInt(XElement settings, string node, int minimum)
        {
            int? value = (int?)settings.Element(node);
            if (!value.HasValue || value.Value < minimum)
                throw new FormatException($"{node} 须为不小于 {minimum} 的整数像素值。");
            return value.Value;
        }

        /// <summary>
        /// 读取已打开相机的 ROI 快照。偏移是硬件坐标，翻转标志用于原样恢复设备取像方向。
        /// </summary>
        /// <param name="device">当前线程独占使用的已打开设备。</param>
        /// <param name="name">用于定位异常的相机名称。</param>
        /// <returns>实际宽高、硬件偏移和翻转标志。</returns>
        private static (long Width, long Height, long X, long Y, bool ReverseX, bool ReverseY) ReadDeviceRoi(MvCamera device, string name)
        {
            return (ReadDeviceInt(device, name, "Width"), ReadDeviceInt(device, name, "Height"),
                ReadDeviceInt(device, name, "OffsetX"), ReadDeviceInt(device, name, "OffsetY"),
                ReadReverse(device, name, "ReverseX"), ReadReverse(device, name, "ReverseY"));
        }

        /// <summary>
        /// 写入目标 ROI 并读回核对。翻转可能改变设备报告的硬件偏移，因此先设置方向，重新读取当前位置后再调整窗口。
        /// </summary>
        /// <param name="device">尚未启动或已停止采集的设备，调用期间须独占访问。</param>
        /// <param name="name">用于定位异常的相机名称。</param>
        /// <param name="target">目标宽高、硬件偏移及设备翻转标志。</param>
        /// <exception cref="InvalidOperationException">设备节点读写失败或实际 ROI 与目标不一致。</exception>
        private static void WriteDeviceRoi(MvCamera device, string name,
            (long Width, long Height, long X, long Y, bool ReverseX, bool ReverseY) target)
        {
            var current = ReadDeviceRoi(device, name);
            if (current.ReverseX != target.ReverseX)
                Check(device.MV_CC_SetBoolValue_NET("ReverseX", target.ReverseX), name, "设置 ReverseX");
            if (current.ReverseY != target.ReverseY)
                Check(device.MV_CC_SetBoolValue_NET("ReverseY", target.ReverseY), name, "设置 ReverseY");
            if (current.ReverseX != target.ReverseX || current.ReverseY != target.ReverseY)
                current = ReadDeviceRoi(device, name);

            WriteAxis(device, name, "Width", "OffsetX", current.Width, current.X, target.Width, target.X);
            WriteAxis(device, name, "Height", "OffsetY", current.Height, current.Y, target.Height, target.Y);
            if (ReadDeviceRoi(device, name) != target)
                throw new InvalidOperationException($"{name} 从设备读回的 ROI 或翻转方向与要求不一致。");
        }

        /// <summary>
        /// 更新设备的一条 ROI 轴。修改尺寸前将旧偏移归零，以免设备用旧偏移校验新宽高并拒绝合法窗口。
        /// </summary>
        /// <param name="device">当前线程持有的设备，采集流已停止。</param>
        /// <param name="name">相机名称，用于错误定位。</param>
        /// <param name="sizeNode">设备的 Width 或 Height 节点名称。</param>
        /// <param name="offsetNode">同一轴的 OffsetX 或 OffsetY 节点名称。</param>
        /// <param name="currentSize">设备当前尺寸，单位为像素。</param>
        /// <param name="currentOffset">设备当前硬件偏移，单位为像素。</param>
        /// <param name="targetSize">目标尺寸，单位为像素，须大于零。</param>
        /// <param name="targetOffset">目标硬件偏移，单位为像素，须为非负数。</param>
        private static void WriteAxis(MvCamera device, string name, string sizeNode, string offsetNode,
            long currentSize, long currentOffset, long targetSize, long targetOffset)
        {
            if (currentSize != targetSize)
            {
                if (currentOffset != 0)
                    Check(device.MV_CC_SetIntValueEx_NET(offsetNode, 0), name, $"复位 {offsetNode}");
                Check(device.MV_CC_SetIntValueEx_NET(sizeNode, targetSize), name, $"设置 {sizeNode}");
                currentOffset = ReadDeviceInt(device, name, offsetNode);
            }
            if (currentOffset != targetOffset)
                Check(device.MV_CC_SetIntValueEx_NET(offsetNode, targetOffset), name, $"设置 {offsetNode}");
        }

        /// <summary>读取一个设备几何节点，失败时报告 SDK 错误。</summary>
        /// <param name="device">已打开且保持有效的设备。</param>
        /// <param name="name">相机名称，用于错误定位。</param>
        /// <param name="node">设备的整数几何节点名称。</param>
        /// <returns>节点的当前值，单位为像素。</returns>
        private static long ReadDeviceInt(MvCamera device, string name, string node)
        {
            var value = new MvCamera.MVCC_INTVALUE_EX();
            Check(device.MV_CC_GetIntValueEx_NET(node, ref value), name, $"读取 {node}");
            return value.nCurValue;
        }

        /// <summary>
        /// 读取设备的翻转标志。无此功能的设备按原方向处理，其他访问错误仍由调用方处理。
        /// </summary>
        /// <param name="device">已打开且保持有效的设备。</param>
        /// <param name="name">相机名称，用于错误定位。</param>
        /// <param name="node">设备的 ReverseX 或 ReverseY 节点名称。</param>
        /// <returns>该轴实际翻转时返回真，设备不支持翻转或当前未翻转时返回假。</returns>
        private static bool ReadReverse(MvCamera device, string name, string node)
        {
            bool value = false;
            int status = device.MV_CC_GetBoolValue_NET(node, ref value);
            if (status != MvCamera.MV_E_SUPPORT && status != MvCamera.MV_E_GC_PROPERTY)
                Check(status, name, $"读取 {node}");
            return value;
        }

        /// <summary>将 MVS 节点状态转换为绑定到相机和操作的异常。</summary>
        /// <param name="status">SDK 返回码，MV_OK 表示成功。</param>
        /// <param name="name">发生错误的相机名称。</param>
        /// <param name="operation">读取、写入或复位节点的操作说明。</param>
        /// <exception cref="InvalidOperationException">SDK 返回非成功状态。</exception>
        private static void Check(int status, string name, string operation)
        {
            if (status != MvCamera.MV_OK)
                throw new InvalidOperationException($"{name} {operation}失败，MVS 错误码 0x{status:X8}。");
        }
    }
}
