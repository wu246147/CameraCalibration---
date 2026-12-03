using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using System.Text;
using System.Windows.Media.Media3D;
using HalconDotNet;

namespace CalibrationVerification
{
    /// <summary>
    /// 将验证窗口的一轮源图像和参考相机坐标系中的融合点云写入指定目录。
    /// 相机间共享图像编号，根目录中的 PLY 始终对应最后一次成功保存的图像组。
    /// 导出器借用窗口数据，并通过目录内的临时锁文件防止多个程序实例同时写入。
    /// </summary>
    internal static class VerificationExport
    {
        /// <summary>允许 Windows 在同一目录原子更新已有的点云文件。</summary>
        private const int MoveFileReplaceExisting = 0x1;

        /// <summary>
        /// 调用 Windows 文件重命名接口，在同一目录发布写完的文件。
        /// .NET Framework 的 File.Move 没有覆盖选项，使用此接口可在一次操作中更新目标文件。
        /// </summary>
        /// <param name="sourcePath">已关闭并写完的暂存文件完整路径。</param>
        /// <param name="destinationPath">与暂存文件同目录的最终文件完整路径。</param>
        /// <param name="flags">传入 MoveFileReplaceExisting 时允许覆盖同名文件。</param>
        /// <returns>发布成功返回真，失败返回假，调用方应立即读取 Windows 错误码。</returns>
        [DllImport("kernel32.dll", EntryPoint = "MoveFileExW", ExactSpelling = true, CharSet = CharSet.Unicode, SetLastError = true)]
        [return: MarshalAs(UnmanagedType.Bool)]
        private static extern bool MoveFileEx(string sourcePath, string destinationPath, int flags);

        /// <summary>
        /// 从各相机现有的数字命名 PNG 中找出最大编号，再为本轮使用同一个递增编号。
        /// 所有文件写入成功后才发布，先提交各相机图片，最后更新同目录下的融合点云。
        /// </summary>
        /// <param name="root">用户选择的已存在的输出目录完整路径，须有创建、移动及删除文件的权限。</param>
        /// <param name="cameras">本轮相机配置，目录名唯一，顺序与源图像和重建结果一致。</param>
        /// <param name="images">各相机的非空 HALCON 源图像，由调用方持有，导出期间须保持有效且不得修改。</param>
        /// <param name="results">对应的重建结果，点坐标已统一到参考相机且以毫米为单位，点集合允许为空。</param>
        /// <returns>本轮各相机 PNG 共用的正整数编号。文件名最少保留三位数字。</returns>
        /// <exception cref="IOException">目录正被其他导出占用、编号用尽，或图片和点云无法写入或发布。</exception>
        /// <exception cref="UnauthorizedAccessException">没有访问输出文件或目录的权限。</exception>
        /// <exception cref="AggregateException">写入或发布失败，且清理本轮文件时也发生异常。</exception>
        /// <remarks>可在后台线程调用。失败时清理本轮暂存文件和已发布的图片，已存在的图片不会被覆盖。</remarks>
        internal static int Save(string root, IReadOnlyList<VerificationCamera> cameras,
            IReadOnlyList<HImage> images, IReadOnlyList<LaserResult> results)
        {
            string lockPath = Path.Combine(root, ".verification-export.lock");
            using (new FileStream(lockPath, FileMode.CreateNew, FileAccess.Write, FileShare.None, 4096, FileOptions.DeleteOnClose))
            {
                string[] folders = cameras.Select(camera => Directory.CreateDirectory(Path.Combine(root, camera.Name)).FullName).ToArray();
                int lastNumber = 0;
                foreach (string folder in folders)
                {
                    foreach (string file in Directory.EnumerateFiles(folder, "*.png"))
                    {
                        if (Path.GetExtension(file).Equals(".png", StringComparison.OrdinalIgnoreCase) &&
                            int.TryParse(Path.GetFileNameWithoutExtension(file), NumberStyles.None, CultureInfo.InvariantCulture, out int number))
                            lastNumber = Math.Max(lastNumber, number);
                    }
                }
                if (lastNumber == int.MaxValue)
                    throw new IOException("当前目录的图片编号已用尽，请选择其他保存目录。");

                int nextNumber = lastNumber + 1;
                string imageName = nextNumber.ToString("D3", CultureInfo.InvariantCulture) + ".png";
                string[] imagePaths = folders.Select(folder => Path.Combine(folder, imageName)).ToArray();
                string token = ".saving-" + Guid.NewGuid().ToString("N");
                string[] temporaryImages = cameras.Select(camera => Path.Combine(root, token + "-" + camera.Name + ".png")).ToArray();
                string temporaryCloud = Path.Combine(root, token + ".ply");
                string cloudPath = Path.Combine(root, "mulPointCloud.ply");
                int publishedImages = 0;

                try
                {
                    for (int i = 0; i < images.Count; i++)
                    {
                        try
                        {
                            images[i].WriteImage("png", 0, temporaryImages[i]);
                        }
                        catch (HalconException error)
                        {
                            throw new IOException($"{cameras[i].Name} 无法保存原图到 {imagePaths[i]}。{error.Message}", error);
                        }
                    }
                    WritePointCloud(temporaryCloud, results);

                    // 图片用不覆盖的移动操作发布，点云最后替换，避免写入中断时只剩半个 PLY 文件。
                    for (; publishedImages < imagePaths.Length; publishedImages++)
                        File.Move(temporaryImages[publishedImages], imagePaths[publishedImages]);
                    if (!MoveFileEx(temporaryCloud, cloudPath, MoveFileReplaceExisting))
                    {
                        var error = new Win32Exception(Marshal.GetLastWin32Error());
                        throw new IOException($"无法发布融合点云 {cloudPath}。{error.Message}", error);
                    }
                    return nextNumber;
                }
                catch (Exception error)
                {
                    var errors = new List<Exception> { error };
                    foreach (string file in temporaryImages.Append(temporaryCloud).Concat(imagePaths.Take(publishedImages)))
                    {
                        try
                        {
                            File.Delete(file);
                        }
                        catch (Exception cleanupError) when (cleanupError is IOException || cleanupError is UnauthorizedAccessException)
                        {
                            errors.Add(cleanupError);
                        }
                    }
                    if (errors.Count > 1)
                        throw new AggregateException("保存未完成，清理本轮文件时也发生错误。", errors);
                    throw;
                }
            }
        }

        /// <summary>
        /// 将同一参考坐标系中的各路点顺序写入二进制小端 PLY，保留毫米坐标及原有的重叠观测。
        /// 直接遍历各路点集合，避免再分配一份融合点云。没有有效点时只写入顶点数为零的头部。
        /// </summary>
        /// <param name="path">本轮尚未创建的临时 PLY 文件完整路径。</param>
        /// <param name="results">已冻结的各路重建结果，可在后台读取，调用期间不得替换。</param>
        /// <exception cref="IOException">临时文件已存在或写入失败。</exception>
        /// <exception cref="UnauthorizedAccessException">没有创建临时点云文件的权限。</exception>
        /// <remarks>方法结束时关闭文件流，调用方负责发布文件或清理未完成的文件。</remarks>
        private static void WritePointCloud(string path, IReadOnlyList<LaserResult> results)
        {
            string count = results.Sum(result => (long)result.Points.Count).ToString(CultureInfo.InvariantCulture);
            string header = "ply\nformat binary_little_endian 1.0\ncomment units millimeters\n" +
                $"element vertex {count}\nproperty double x\nproperty double y\nproperty double z\nend_header\n";
            using (var stream = new FileStream(path, FileMode.CreateNew, FileAccess.Write, FileShare.None))
            using (var writer = new BinaryWriter(stream))
            {
                writer.Write(Encoding.ASCII.GetBytes(header));
                foreach (LaserResult result in results)
                {
                    foreach (Point3D point in result.Points)
                    {
                        writer.Write(point.X);
                        writer.Write(point.Y);
                        writer.Write(point.Z);
                    }
                }
            }
        }
    }
}
