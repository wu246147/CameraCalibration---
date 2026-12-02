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

        /// <summary>读取内参时记录的标定图像宽高，单位为像素。</summary>
        internal readonly int Width, Height;

        /// <summary>该相机内参文件的完整路径，用于构造共享采集配置。</summary>
        internal readonly string IntrinsicPath;

        /// <summary>相机子目录名，用于离线图像匹配和界面显示。</summary>
        public string Name { get; }

        /// <summary>绑定硬件的序列号，保留前导零。离线验证允许留空。</summary>
        public string Serial { get; set; } = string.Empty;

        /// <summary>界面输入的手动曝光时间，以微秒为单位。空字符串表示保持设备当前曝光设置。</summary>
        public string ExposureText { get; set; } = string.Empty;

        /// <summary>提供给相机列表的内参图像尺寸，单位为像素。</summary>
        public string ImageSize => $"{Width}×{Height}";

        /// <summary>
        /// 读取单台相机的内参、光平面位姿和多相机外参，并预先复合到参考相机的变换。
        /// 任何文件读取或校验失败时释放本次已创建的 HALCON 元组。
        /// </summary>
        /// <param name="id">从目录名解析得到的正整数相机编号。</param>
        /// <param name="directory">包含 camparam.dat 和 LightInCam.dat 的目录。</param>
        /// <param name="extrinsicPath">本机到共同参考相机的 HALCON 位姿文件完整路径。</param>
        /// <exception cref="IOException">文件无法读取或格式无效，错误包含相机和文件信息。</exception>
        private VerificationCamera(int id, string directory, string extrinsicPath)
        {
            Id = id;
            Name = Path.GetFileName(directory);
            IntrinsicPath = Path.Combine(directory, "camparam.dat");
            string path = IntrinsicPath;
            try
            {
                Intrinsics = ReadIntrinsics(path);
                string model = Intrinsics[0].S;
                if (!model.StartsWith("area_scan_", StringComparison.Ordinal) &&
                    !model.StartsWith("telecentric_area_scan_", StringComparison.Ordinal))
                    throw new FormatException($"不支持的面阵相机内参模型 {model}。");
                Width = Intrinsics[Intrinsics.Length - 2].I;
                Height = Intrinsics[Intrinsics.Length - 1].I;
                if (Width <= 0 || Height <= 0)
                    throw new FormatException("内参中的图像宽高须为正数。");

                path = Path.Combine(directory, "LightInCam.dat");
                LightPose = ReadPose(path);
                HOperatorSet.PoseToHomMat3d(LightPose, out LightToCamera);
                path = extrinsicPath;
                using (HTuple cameraPose = ReadPose(path))
                {
                    HOperatorSet.PoseToHomMat3d(cameraPose, out HTuple cameraToReference);
                    using (cameraToReference)
                    {
                        // 先把光平面上的点转到本机，再从本机转到参考相机。
                        HOperatorSet.HomMat3dCompose(cameraToReference, LightToCamera, out LightToReference);
                    }
                }
            }
            catch (Exception ex)
            {
                Dispose();
                throw new IOException($"{Name} 读取参数失败（{path}）。{ex.Message}", ex);
            }
        }

        /// <summary>
        /// 按相机编号装载 CamN 目录。整组必须使用同一个参考相机。
        /// 若没有显式指定参考 ID，从外参目录中查找所有相机共有的参考 ID。
        /// </summary>
        /// <param name="root">相机参数组根目录。应包含至少两个相机子目录。</param>
        /// <param name="extrinsicRoot">外参批次根目录。为空时从相机参数组读取外参。</param>
        /// <param name="reference">可选的正整数参考相机 ID。为空时要求存在唯一的公共参考 ID。</param>
        /// <returns>按 ID 升序排列的相机及参考 ID。调用方负责释放所有成功加载的相机。</returns>
        /// <exception cref="IOException">参数目录、文件、相机编号或公共参考关系不满足要求。</exception>
        internal static (VerificationCamera[] Cameras, int Reference) Load(string root, string extrinsicRoot, int? reference)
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

            string poseName = $"CamInCam{reference.Value.ToString(CultureInfo.InvariantCulture)}.dat";
            var cameras = new List<VerificationCamera>(entries.Count);
            try
            {
                foreach (var entry in entries)
                {
                    string posePath = Path.Combine(poseDirectories[cameras.Count], poseName);
                    cameras.Add(new VerificationCamera(entry.Key, entry.Value, posePath));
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
            LightToReference?.Dispose();
            LightToCamera?.Dispose();
            LightPose?.Dispose();
            Intrinsics?.Dispose();
        }
    }
}
