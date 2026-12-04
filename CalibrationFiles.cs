using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using HalconDotNet;

namespace MultiCameraCalibration
{
    /// <summary>
    /// 按相机 ID 和同名图像管理离线标定数据，并输出位姿和可选的优化后内参。
    /// 文件保存先写入独立临时目录，再发布完整目录，避免把写到一半的结果当成可用数据。
    /// </summary>
    internal static class CalibrationFiles
    {
        /// <summary>离线导入时识别的常用图像文件扩展名，比较时忽略大小写。</summary>
        private static readonly HashSet<string> ImageExtensions = new HashSet<string>(StringComparer.OrdinalIgnoreCase)
        {
            ".bmp", ".png", ".tif", ".tiff", ".jpg", ".jpeg", ".pgm", ".ppm", ".hobj"
        };

        /// <summary>
        /// 从已配置的相机子目录读取离线图像。合并各路文件基本名并排序，同名图像进入同一摆位，
        /// 缺图相机保留空索引。文件重名、目录歧义或已有图像读取失败时取消本次导入并释放图像。
        /// </summary>
        /// <param name="root">包含至少一个配置相机图像的已有目录。子目录名为相机 ID 或“ID (序列号)”。</param>
        /// <param name="cameras">按相机 ID 升序排列的当前配置。</param>
        /// <param name="firstNumber">分配给首个导入组的正整数编号，随后依次递增。</param>
        /// <returns>按基本名排序的图像组，每组至少有一张图。调用方接管图像的释放责任。</returns>
        /// <exception cref="InvalidOperationException">批次没有匹配的图像，或相机目录、序列号及文件名有歧义。</exception>
        /// <exception cref="IOException">目录枚举或已有图像读取失败。</exception>
        /// <exception cref="OverflowException">分配的图像组编号超过整数范围。</exception>
        public static List<ImageGroup> LoadImages(string root, IReadOnlyList<CameraInput> cameras, int firstNumber)
        {
            string[] directories = Directory.GetDirectories(root);
            var files = cameras.Select(camera => IndexImages(directories, camera)).ToArray();
            string[] keys = files.SelectMany(index => index.Keys).Distinct(StringComparer.OrdinalIgnoreCase)
                .OrderBy(key => key, StringComparer.OrdinalIgnoreCase).ToArray();
            if (keys.Length == 0)
                throw new InvalidOperationException("批次中没有与当前相机配置匹配的图像文件。");

            var groups = new List<ImageGroup>();
            try
            {
                for (int k = 0; k < keys.Length; k++)
                {
                    int number = checked(firstNumber + k);
                    var images = new HImage[cameras.Count];
                    try
                    {
                        for (int i = 0; i < cameras.Count; i++)
                        {
                            if (!files[i].TryGetValue(keys[k], out string path))
                                continue;
                            try
                            {
                                images[i] = new HImage(path);
                            }
                            catch (HalconException ex)
                            {
                                throw new IOException($"相机 {cameras[i].Id} 的图像无法读取：{path}。{ex.Message}", ex);
                            }
                        }
                        groups.Add(new ImageGroup(number, images));
                    }
                    catch
                    {
                        foreach (HImage image in images)
                            image?.Dispose();
                        throw;
                    }
                }
                return groups;
            }
            catch
            {
                foreach (ImageGroup group in groups)
                    group.Dispose();
                throw;
            }
        }

        /// <summary>
        /// 查找指定相机的图像目录，并以不带扩展名的文件名索引已有图像。该路目录缺失时返回空索引。
        /// 继续检查多目录、序列号冲突和同名文件，防止来自不同相机或批次的图像被错误配对。
        /// </summary>
        /// <param name="directories">导入根目录下的一级子目录路径。</param>
        /// <param name="camera">用于匹配相机 ID 和可选硬件序列号的配置。</param>
        /// <returns>以文件基本名索引的绝对路径，大小写不影响匹配。</returns>
        /// <exception cref="InvalidOperationException">同一 ID 对应多个目录、序列号冲突，或目录内有重名图像。</exception>
        private static Dictionary<string, string> IndexImages(string[] directories, CameraInput camera)
        {
            string id = camera.Id.ToString(CultureInfo.InvariantCulture);
            string[] matches = directories.Where(path =>
            {
                string name = Path.GetFileName(path);
                return name == id || (name.StartsWith(id + " (", StringComparison.Ordinal) && name.EndsWith(")", StringComparison.Ordinal));
            }).ToArray();
            var index = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
            if (matches.Length == 0)
                return index;
            if (matches.Length > 1)
                throw new InvalidOperationException($"相机 {camera.Id} 的图像目录应唯一，目录名使用“{id}”或“{id} (序列号)”。");
            string folderName = Path.GetFileName(matches[0]);
            if (folderName != id && camera.Serial.Length != 0 &&
                !folderName.Equals($"{id} ({camera.Serial})", StringComparison.OrdinalIgnoreCase))
                throw new InvalidOperationException($"相机 {camera.Id} 的配置序列号与目录“{folderName}”不一致。");

            foreach (string path in Directory.GetFiles(matches[0]).Where(path => ImageExtensions.Contains(Path.GetExtension(path))))
            {
                string key = Path.GetFileNameWithoutExtension(path);
                if (index.ContainsKey(key))
                    throw new InvalidOperationException($"相机 {camera.Id} 有多个基本名为 {key} 的图像文件。");
                index.Add(key, path);
            }
            return index;
        }

        /// <summary>
        /// 将选中组或全部图像按相机 ID 分目录保存为无损 PNG。每个摆位的已有图像共用相同文件名，
        /// 包括有图但检测未通过的观测。缺图的索引不写入占位文件，批次可直接重新导入。
        /// </summary>
        /// <param name="parent">用户选择的已有输出父目录。</param>
        /// <param name="cameras">按图像数组索引排列的相机配置。</param>
        /// <param name="groups">一组或多组待保存图像，编号应唯一。</param>
        /// <returns>新建的完整图像批次目录。</returns>
        /// <exception cref="IOException">写入或发布批次失败。</exception>
        /// <exception cref="HalconException">HALCON 无法写入源图像。</exception>
        /// <remarks>调用方在保存结束前保留图像所有权，不得并发释放或改动图像。</remarks>
        public static string SaveImages(string parent, IReadOnlyList<CameraInput> cameras, IReadOnlyList<ImageGroup> groups)
        {
            return WriteDirectory(parent, "标定图像", staging =>
            {
                for (int i = 0; i < cameras.Count; i++)
                {
                    ImageGroup[] available = groups.Where(group => group.Images[i] != null).ToArray();
                    if (available.Length == 0)
                        continue;
                    string folderName = cameras[i].Id.ToString(CultureInfo.InvariantCulture);
                    if (cameras[i].Serial.Length != 0 && cameras[i].Serial.IndexOfAny(Path.GetInvalidFileNameChars()) < 0)
                        folderName += $" ({cameras[i].Serial})";
                    string folder = Directory.CreateDirectory(Path.Combine(staging, folderName)).FullName;
                    foreach (ImageGroup group in available)
                    {
                        string name = "pose_" + group.Number.ToString("D6", CultureInfo.InvariantCulture) + ".png";
                        group.Images[i].WriteImage("png", 0, Path.Combine(folder, name));
                    }
                }
            });
        }

        /// <summary>
        /// 将各相机到参考相机的 HALCON 位姿保存到各自的 Cam&lt;相机 ID&gt; 子目录。
        /// 联调结果的内参与位姿写入同一个相机目录，批次说明记录模式、文件路径、变换方向和误差。
        /// </summary>
        /// <param name="parent">用户选择的已有输出父目录。</param>
        /// <param name="cameras">按外参数组索引排列的相机配置，ID 为互不重复的正整数，首项为参考相机。</param>
        /// <param name="result">成功求解的标定结果，位姿和可选的优化内参与相机配置逐项对应。</param>
        /// <returns>写入并发布后的完整批次目录路径。</returns>
        /// <exception cref="HalconException">HALCON 无法写入内参或位姿文件。</exception>
        /// <exception cref="IOException">创建、写入或发布目录时发生 I/O 错误。</exception>
        /// <exception cref="UnauthorizedAccessException">输出目录缺少所需的写入权限。</exception>
        /// <exception cref="AggregateException">写入或发布失败，且清理暂存目录时也发生异常。</exception>
        /// <remarks>所有文件先写入独立暂存目录。导出完成前，调用方须保持相机配置和结果有效，且不得并发修改或释放。</remarks>
        public static string SavePoses(string parent, IReadOnlyList<CameraInput> cameras, CalibrationResult result)
        {
            return WriteDirectory(parent, "相机外参", staging =>
            {
                string fileName = "CamInCam" + cameras[0].Id.ToString(CultureInfo.InvariantCulture) + ".dat";
                var notes = new List<string>
                {
                    $"参考相机 ID 为 {cameras[0].Id}。",
                    "每个位姿把对应相机坐标系中的点变换到参考相机坐标系。参考相机位姿为单位变换。",
                    "平移单位为米。旋转按 HALCON 位姿文件中的表示类型解释。",
                    result.OptimizedIntrinsics == null ? "标定模式为固定内参。" : "标定模式为内外参联调，内参与外参应配套使用。",
                    $"重投影均方根误差为 {result.Error.ToString("G17", CultureInfo.InvariantCulture)} 像素。",
                    ""
                };
                for (int i = 0; i < cameras.Count; i++)
                {
                    CameraInput camera = cameras[i];
                    string cameraName = "Cam" + camera.Id.ToString(CultureInfo.InvariantCulture);
                    string cameraDirectory = Directory.CreateDirectory(Path.Combine(staging, cameraName)).FullName;
                    string relativePath = Path.Combine(cameraName, fileName);
                    HOperatorSet.WritePose(result.Poses[i], Path.Combine(staging, relativePath));
                    notes.Add($"{relativePath}    相机 ID {camera.Id}    序列号 {camera.Serial}");
                    if (result.OptimizedIntrinsics != null)
                    {
                        SaveIntrinsics(cameraDirectory, result.OptimizedIntrinsics[i]);
                        notes.Add($"{Path.Combine(cameraName, "camparam.cal")}    {Path.Combine(cameraName, "camparam.dat")}");
                    }
                }
                File.WriteAllLines(Path.Combine(staging, "外参说明.txt"), notes, Encoding.UTF8);
            });
        }

        /// <summary>
        /// 导出同一份优化后内参。保留 HALCON 原生 camparam.cal，普通面阵除法模型另写一份下游软件可读的键值文本。
        /// 其他模型的 camparam.dat 使用 HALCON 原生格式，以完整保留模型类型及其参数。
        /// </summary>
        /// <param name="directory">已创建的单台相机暂存目录，写入失败由批次保存操作统一清理。</param>
        /// <param name="parameters">HALCON 求解返回的内参元组，借用至文件写入结束，调用方负责释放。</param>
        /// <exception cref="HalconException">HALCON 无法写入原生内参。</exception>
        /// <exception cref="IOException">写入或复制内参文件失败。</exception>
        /// <exception cref="UnauthorizedAccessException">输出目录缺少所需的写入权限。</exception>
        private static void SaveIntrinsics(string directory, HTuple parameters)
        {
            string nativePath = Path.Combine(directory, "camparam.cal");
            string dataPath = Path.Combine(directory, "camparam.dat");
            HOperatorSet.WriteCamPar(parameters, nativePath);
            if (parameters[0].S != "area_scan_division")
            {
                File.Copy(nativePath, dataPath);
                return;
            }

            // 除法模型的元组从索引 1 起依次为六个光学参数和两个整数像素尺寸。
            string[] keys = { "Focus", "Kappa", "Sx", "Sy", "Cx", "Cy", "ImageWidth", "ImageHeight" };
            var lines = new string[keys.Length];
            for (int i = 0; i < keys.Length; i++)
            {
                string value = i < 6 ? parameters[i + 1].D.ToString("G17", CultureInfo.InvariantCulture)
                    : parameters[i + 1].I.ToString(CultureInfo.InvariantCulture);
                lines[i] = $"{keys[i]} {value}";
            }
            File.WriteAllLines(dataPath, lines);
        }

        /// <summary>
        /// 在用户选择的父目录中创建本次独占的暂存目录。写入完成后原地改名发布，
        /// 异常时仅清理本次新建的目录，并保留可能的清理异常。
        /// </summary>
        /// <param name="parent">新目录所属的已有父目录。</param>
        /// <param name="prefix">结果目录名称前缀。</param>
        /// <param name="write">向暂存目录写入全部文件的操作。</param>
        /// <returns>已经发布的结果目录路径。</returns>
        private static string WriteDirectory(string parent, string prefix, Action<string> write)
        {
            string token = Guid.NewGuid().ToString("N");
            string final = Path.Combine(parent, $"{prefix}-{DateTime.Now:yyyyMMdd-HHmmss}-{token.Substring(0, 8)}");
            string staging = Directory.CreateDirectory(Path.Combine(parent, ".saving-" + token)).FullName;
            try
            {
                write(staging);
                Directory.Move(staging, final);
                return final;
            }
            catch (Exception error)
            {
                try
                {
                    Directory.Delete(staging, true);
                }
                catch (Exception cleanupError) when (cleanupError is IOException || cleanupError is UnauthorizedAccessException)
                {
                    throw new AggregateException(error, cleanupError);
                }
                throw;
            }
        }
    }
}
