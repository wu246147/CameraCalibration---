using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.RegularExpressions;
using HalconDotNet;

namespace CalibrationVerification
{
    /// <summary>
    /// 持有一台相机的设备绑定和重建所需的 HALCON 参数。所有坐标变换的平移单位为米。
    /// 序列号可在断开设备时编辑，曝光可在设备空闲时编辑。后台操作期间不得编辑该实例或释放其元组。
    /// </summary>
    internal sealed class VerificationCamera : IDisposable
    {
        /// <summary>用于配对设备设置和定位相机的正整数编号。</summary>
        internal readonly int Id;

        /// <summary>用于投影的内参、光平面到本机位姿，以及光平面到共同参考相机的矩阵。</summary>
        internal readonly HTuple Intrinsics, LightPose, LightToReference;

        /// <summary>光平面到本机相机坐标的矩阵，用于检查交点是否位于本机正向视线。</summary>
        internal readonly HTuple LightToCamera;

        /// <summary>本机到参考相机的 HALCON 行主序刚体矩阵，平移单位为米。</summary>
        internal readonly HTuple CameraToReference;

        /// <summary>原外参来源和光平面文件路径，供报告追溯。</summary>
        internal readonly string ExtrinsicPath, LightPath;

        /// <summary>固定内参的来源，可能是文件或主程序当前的二维标定结果。</summary>
        internal readonly string IntrinsicSource;

        /// <summary>读取内参时记录的标定图像宽高，单位为像素。</summary>
        internal readonly int Width, Height;

        /// <summary>启用 Param.xml 时读取的取像窗口。为空时图像尺寸采用内参记录。</summary>
        internal readonly CameraRoi Roi;

        /// <summary>该相机内参文件的完整路径，用于构造共享采集配置。</summary>
        internal readonly string IntrinsicPath;

        /// <summary>相机子目录名，用于离线图像匹配和界面显示。</summary>
        public string Name { get; }

        /// <summary>绑定硬件的序列号，保留前导零。离线验证允许留空。</summary>
        public string Serial { get; set; } = string.Empty;

        /// <summary>界面输入的手动曝光时间，以微秒为单位。空字符串表示保持设备当前曝光设置。</summary>
        public string ExposureText { get; set; } = string.Empty;

        /// <summary>本相机应输入的帧宽度，单位为像素。</summary>
        internal int FrameWidth => Roi?.Width ?? Width;

        /// <summary>本相机应输入的帧高度，单位为像素。</summary>
        internal int FrameHeight => Roi?.Height ?? Height;

        /// <summary>提供给相机列表和尺寸校验的预期取像尺寸，单位为像素。</summary>
        public string ImageSize => $"{FrameWidth}×{FrameHeight}";

        /// <summary>相机列表的尺寸提示。启用 ROI 时显示对应的标定像素起点。</summary>
        public string ImageSizeHint => Roi == null ? $"标定图像 {ImageSize}" :
            $"ROI {ImageSize}，起点 X={Roi.OffsetX}，Y={Roi.OffsetY}";

        /// <summary>
        /// 从文件或当前二维结果取得单台相机的内外参，读取光平面位姿并复合到参考相机的变换。
        /// 任一步失败时释放本实例已创建的 HALCON 元组。
        /// </summary>
        /// <param name="id">从目录名解析得到的正整数相机编号。</param>
        /// <param name="directory">包含 LightInCam.dat 和可选 Param.xml 的相机目录。</param>
        /// <param name="intrinsicPath">原生或兼容内参文件路径。传入内参元组时仅用于追溯和设备配置。</param>
        /// <param name="extrinsicPath">本机到参考相机的文件路径。传入位姿元组时改为来源描述。</param>
        /// <param name="readRoi">为真时要求目录包含有效的 Param.xml 以读取 ROI。</param>
        /// <param name="intrinsics">可为空。给定时使用副本，调用方负责源元组的生命周期。</param>
        /// <param name="cameraPose">可为空。给定时借用本机到参考相机的 HALCON 位姿，平移为米。</param>
        /// <exception cref="IOException">文件无法读取或格式无效，错误包含相机和文件信息。</exception>
        private VerificationCamera(int id, string directory, string intrinsicPath, string extrinsicPath, bool readRoi,
            HTuple intrinsics = null, HTuple cameraPose = null)
        {
            Id = id;
            Name = Path.GetFileName(directory);
            ExtrinsicPath = extrinsicPath;
            LightPath = Path.Combine(directory, "LightInCam.dat");
            IntrinsicPath = intrinsicPath;
            IntrinsicSource = intrinsics == null ? intrinsicPath : $"本轮二维标定（输入内参 {intrinsicPath}）";
            string path = IntrinsicSource;
            try
            {
                Intrinsics = intrinsics == null ? ReadIntrinsics(intrinsicPath) : new HTuple(intrinsics);
                string model = Intrinsics[0].S;
                if (!model.StartsWith("area_scan_", StringComparison.Ordinal) &&
                    !model.StartsWith("telecentric_area_scan_", StringComparison.Ordinal))
                    throw new FormatException($"不支持的面阵相机内参模型 {model}。");
                Width = Intrinsics[Intrinsics.Length - 2].I;
                Height = Intrinsics[Intrinsics.Length - 1].I;
                if (Width <= 0 || Height <= 0)
                    throw new FormatException("内参中的图像宽高须为正数。");

                if (readRoi)
                {
                    path = Path.Combine(directory, "Param.xml");
                    Roi = CameraRoi.Load(path);
                }

                path = LightPath;
                LightPose = ReadPose(path);
                HOperatorSet.PoseToHomMat3d(LightPose, out LightToCamera);
                path = extrinsicPath;
                using (HTuple filePose = cameraPose == null ? ReadPose(path) : null)
                {
                    HOperatorSet.PoseToHomMat3d(cameraPose ?? filePose, out CameraToReference);
                    // 先把光平面上的点转到本机，再从本机转到参考相机。
                    HOperatorSet.HomMat3dCompose(CameraToReference, LightToCamera, out LightToReference);
                }
            }
            catch (Exception ex)
            {
                Dispose();
                throw new IOException($"{Name} 读取参数失败（{path}）。{ex.Message}", ex);
            }
        }

        /// <summary>
        /// 装载点云验证参数。沿用参数目录中的 camparam.dat，在缺少该文件时读取同目录的 camparam.cal。
        /// 如未明确指定参考相机，使用整组唯一的公共外参文件名。
        /// </summary>
        /// <param name="root">相机参数组根目录。应包含至少两个相机子目录。</param>
        /// <param name="extrinsicRoot">外参批次根目录。为空时从相机参数组读取外参。</param>
        /// <param name="reference">可选的正整数参考相机 ID。为空时要求存在唯一的公共参考 ID。</param>
        /// <param name="readRoi">为真时从各 CamN 目录的 Param.xml 读取 ROI，默认沿用标定图像尺寸。</param>
        /// <returns>按 ID 升序排列的相机及参考 ID。调用方负责释放所有成功加载的相机。</returns>
        /// <exception cref="IOException">参数目录、文件、相机编号或公共参考关系不满足要求。</exception>
        internal static (VerificationCamera[] Cameras, int Reference) Load(string root, string extrinsicRoot, int? reference, bool readRoi = false) =>
            LoadDirectories(root, extrinsicRoot, reference, readRoi, false);

        /// <summary>从内存中的二维标定结果创建微调参数，避免为微调先导出内外参。</summary>
        /// <param name="id">二维会话的正整数相机 ID。</param>
        /// <param name="directory">本机已验收光平面和可选 ROI 的目录。</param>
        /// <param name="intrinsicPath">二维会话的起始内参路径，用于报告追溯。</param>
        /// <param name="intrinsics">本轮采用的内参，调用期间借用并复制。</param>
        /// <param name="cameraPose">本机到参考相机的位姿，平移以米为单位，调用期间借用。</param>
        /// <param name="readRoi">为真时读取并校验本机 Param.xml。</param>
        /// <returns>持有独立参数副本的相机，由调用方释放。</returns>
        internal static VerificationCamera FromCalibration(int id, string directory, string intrinsicPath,
            HTuple intrinsics, HTuple cameraPose, bool readRoi) =>
            new VerificationCamera(id, directory, intrinsicPath, "主程序本轮二维标定结果", readRoi, intrinsics, cameraPose);

        /// <summary>按编号加载 CamN 参数并推断公共参考相机。微调加载历史批次时优先取外参旁的配套内参。</summary>
        /// <param name="root">包含至少两个 CamN 相机参数目录的父目录。</param>
        /// <param name="extrinsicRoot">外参批次目录，空值表示从参数目录读取。</param>
        /// <param name="reference">可选的参考相机 ID，留空时要求各路唯一的公共参考。</param>
        /// <param name="readRoi">为真时从各 CamN 目录读取并校验 Param.xml。</param>
        /// <param name="preferPairedIntrinsics">为真时优先读取外参目录的配套内参，否则沿用验证程序的参数目录。</param>
        /// <returns>按 ID 升序排列的相机及参考 ID，由调用方释放各台相机。</returns>
        /// <exception cref="IOException">目录、参数文件或外参参考关系无效。</exception>
        internal static (VerificationCamera[] Cameras, int Reference) LoadDirectories(string root, string extrinsicRoot,
            int? reference, bool readRoi, bool preferPairedIntrinsics)
        {
            var entries = new SortedDictionary<int, string>();
            foreach (string directory in Directory.EnumerateDirectories(root))
            {
                Match match = Regex.Match(Path.GetFileName(directory), @"^Cam([0-9]+)$", RegexOptions.IgnoreCase);
                if (!match.Success || !int.TryParse(match.Groups[1].Value, NumberStyles.None, CultureInfo.InvariantCulture, out int id) || id <= 0)
                    continue;

                if (entries.ContainsKey(id))
                    throw new IOException($"相机编号 {id} 对应多个目录。");
                entries.Add(id, directory);
            }
            if (entries.Count < 2)
                throw new IOException("参数根目录中至少需要两个 CamN 子目录。");

            string poseRoot = string.IsNullOrWhiteSpace(extrinsicRoot) ? root : extrinsicRoot;
            string[] poseDirectories = entries.Values.Select(directory => Path.Combine(poseRoot, Path.GetFileName(directory))).ToArray();
            if (!reference.HasValue)
            {
                string[] candidates = Directory.GetFiles(poseDirectories[0], "CamInCam*.dat")
                    .Select(Path.GetFileName)
                    .Where(name => Regex.IsMatch(name, @"^CamInCam[1-9][0-9]*\.dat$", RegexOptions.IgnoreCase))
                    .Where(name => poseDirectories.All(directory => File.Exists(Path.Combine(directory, name))))
                    .ToArray();
                if (candidates.Length == 0)
                    throw new IOException("各相机目录没有共同的 CamInCamN.dat。可填写参考相机 ID 以定位缺少的文件。");
                if (candidates.Length > 1)
                    throw new IOException($"找到多个公共外参文件（{string.Join("、", candidates)}）。请填写参考相机 ID。");

                string digits = Path.GetFileNameWithoutExtension(candidates[0]).Substring("CamInCam".Length);
                if (!int.TryParse(digits, NumberStyles.None, CultureInfo.InvariantCulture, out int id))
                    throw new IOException($"外参文件 {candidates[0]} 的参考相机 ID 无效。");
                reference = id;
            }

            if (!entries.ContainsKey(reference.Value))
                throw new IOException($"配置中没有参考相机 Cam{reference.Value}。");
            string poseName = $"CamInCam{reference.Value.ToString(CultureInfo.InvariantCulture)}.dat";
            var cameras = new List<VerificationCamera>(entries.Count);
            try
            {
                foreach (var entry in entries)
                {
                    string poseDirectory = poseDirectories[cameras.Count];
                    string native = Path.Combine(entry.Value, "camparam.cal");
                    string compatible = Path.Combine(entry.Value, "camparam.dat");
                    string[] intrinsicPaths = preferPairedIntrinsics
                        ? new[] { Path.Combine(poseDirectory, "camparam.cal"), Path.Combine(poseDirectory, "camparam.dat"), native, compatible }
                        : new[] { compatible, native };
                    string intrinsic = intrinsicPaths.FirstOrDefault(File.Exists) ?? compatible;
                    cameras.Add(new VerificationCamera(entry.Key, entry.Value, intrinsic,
                        Path.Combine(poseDirectory, poseName), readRoi));
                }
                return (cameras.ToArray(), reference.Value);
            }
            catch
            {
                foreach (VerificationCamera camera in cameras)
                    camera.Dispose();
                throw;
            }
        }

        /// <summary>
        /// 优先读取 HALCON 原生内参。在 HALCON 判定文件不是序列化内参时，识别参考项目的
        /// Focus、Kappa 等键值文本，将其转换为 HALCON 的 area_scan_division 参数元组。
        /// </summary>
        /// <param name="path">内参文件完整路径，数值采用不依赖区域设置的格式。</param>
        /// <returns>可直接用于 HALCON 投影的内参元组，调用方负责释放。</returns>
        /// <exception cref="FormatException">参考格式参数缺失、重复或数值无效。</exception>
        /// <exception cref="HOperatorException">HALCON 无法读取，且文件也不属于参考项目的格式。</exception>
        private static HTuple ReadIntrinsics(string path)
        {
            try
            {
                HOperatorSet.ReadCamPar(path, out HTuple cameraParam);
                return cameraParam;
            }
            catch (HOperatorException ex) when (ex.GetErrorCode() == 5762)
            {
                var fields = File.ReadLines(path).Select(line => line.Trim())
                    .Where(line => line.Length != 0 && !line.StartsWith("#", StringComparison.Ordinal))
                    .Select(line => line.Split((char[])null, StringSplitOptions.RemoveEmptyEntries)).ToArray();
                if (!fields.Any(field => field[0] == "Focus"))
                    throw;
                if (fields.Any(field => field.Length != 2) ||
                    fields.Select(field => field[0]).Distinct(StringComparer.Ordinal).Count() != fields.Length)
                    throw new FormatException("键值内参文件包含重复或格式无效的参数。");

                var values = fields.ToDictionary(field => field[0], field => field[1], StringComparer.Ordinal);
                string[] keys = { "Focus", "Kappa", "Sx", "Sy", "Cx", "Cy", "ImageWidth", "ImageHeight" };
                if (keys.Any(key => !values.ContainsKey(key)))
                    throw new FormatException("键值内参缺少焦距、畸变、像元尺寸、主点或图像尺寸。");
                double[] numbers = keys.Take(6).Select(key => double.Parse(values[key], CultureInfo.InvariantCulture)).ToArray();
                if (numbers.Any(value => double.IsNaN(value) || double.IsInfinity(value)) ||
                    numbers[0] <= 0 || numbers[2] <= 0 || numbers[3] <= 0)
                    throw new FormatException("焦距及像元尺寸须为正数，畸变和主点须为有限数。");

                int width = int.Parse(values["ImageWidth"], CultureInfo.InvariantCulture);
                int height = int.Parse(values["ImageHeight"], CultureInfo.InvariantCulture);
                using (var model = new HTuple("area_scan_division"))
                using (var optics = new HTuple(numbers))
                using (var size = new HTuple(new[] { width, height }))
                using (HTuple parameters = model.TupleConcat(optics))
                    return parameters.TupleConcat(size);
            }
        }

        /// <summary>
        /// 读取一个 HALCON 位姿并检查旋转和平移是否为有限值，避免无效几何量进入重建。
        /// </summary>
        /// <param name="path">位姿文件完整路径，文件平移量约定为米。</param>
        /// <returns>HALCON 七元素位姿元组，由调用方负责释放。</returns>
        /// <exception cref="FormatException">位姿分量不是有限数。</exception>
        private static HTuple ReadPose(string path)
        {
            HOperatorSet.ReadPose(path, out HTuple pose);
            for (int i = 0; i < 6; i++)
            {
                if (double.IsNaN(pose[i].D) || double.IsInfinity(pose[i].D))
                {
                    pose.Dispose();
                    throw new FormatException("位姿含有非有限数值。");
                }
            }
            return pose;
        }

        /// <summary>
        /// 释放本相机持有的内参、位姿和变换矩阵。调用方须先结束所有读取这些参数的工作。
        /// </summary>
        public void Dispose()
        {
            CameraToReference?.Dispose();
            LightToReference?.Dispose();
            LightToCamera?.Dispose();
            LightPose?.Dispose();
            Intrinsics?.Dispose();
        }
    }
}
