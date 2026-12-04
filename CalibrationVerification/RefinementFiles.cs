using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Threading;
using System.Xml.Linq;
using HalconDotNet;

namespace CalibrationVerification
{
    /// <summary>
    /// 微调批次中一个独立摆位的文件及身份。每路的圆点图和激光图共享像素窗，
    /// 用固定文件名区分类型。记录加载后只读，不持有已打开的图像或设备。
    /// </summary>
    internal sealed class RefinementGroup
    {
        /// <summary>批次内唯一的正整数组号。</summary>
        internal int Number { get; }

        /// <summary>为真时整组仅用于留出评价。</summary>
        internal bool Holdout { get; }

        /// <summary>为真时来源为合成数据，用于区分离线计算验证和现场采集。</summary>
        internal bool Synthetic { get; }

        /// <summary>逐路已验证的身份、窗口大小、标定像素偏移和方向，顺序与加载相机一致。</summary>
        internal IReadOnlyList<(string Serial, int Width, int Height, int X, int Y, bool FlipX, bool FlipY)> Frames { get; }

        /// <summary>已包含两类图像与 group.xml 的摆位目录。</summary>
        internal string DirectoryPath { get; }

        /// <summary>读取一个版本 1 的摆位清单，将其按当前相机顺序规范化。</summary>
        /// <param name="manifest">名称为 group.xml 的清单绝对路径。</param>
        /// <param name="cameras">当前批次加载的至少两台相机；填写的序列号必须与清单相符。</param>
        /// <exception cref="IOException">清单或图像无法访问。</exception>
        /// <exception cref="FormatException">身份、组号、图像窗口或元数据无效。</exception>
        internal RefinementGroup(string manifest, IReadOnlyList<VerificationCamera> cameras)
        {
            DirectoryPath = Path.GetDirectoryName(manifest);
            XElement root = XElement.Load(manifest);
            if (root.Name != "refinementGroup" || (string)root.Attribute("version") != "1")
                throw new FormatException("需要版本为 1 的 refinementGroup 清单。");
            Number = ReadInt(root, "number", 1);
            string split = (string)root.Attribute("split");
            string source = (string)root.Attribute("source");
            if ((split != "fit" && split != "holdout") || (source != "field" && source != "synthetic"))
                throw new FormatException("split 须为 fit 或 holdout，source 须为 field 或 synthetic。");
            Holdout = split == "holdout";
            Synthetic = source == "synthetic";
            XElement[] entries = root.Elements().ToArray();
            int[] ids = entries.Select(entry => ReadInt(entry, "id", 1)).ToArray();
            if (entries.Any(entry => entry.Name != "camera") || !ids.OrderBy(id => id).SequenceEqual(cameras.Select(camera => camera.Id)))
                throw new FormatException("清单相机编号必须与参数批次逐一对应，且不得重复。");

            var frames = new List<(string Serial, int Width, int Height, int X, int Y, bool FlipX, bool FlipY)>();
            foreach (VerificationCamera camera in cameras)
            {
                XElement frame = entries[Array.IndexOf(ids, camera.Id)];
                string serial = ((string)frame.Attribute("serial"))?.Trim();
                if (string.IsNullOrEmpty(serial) || (!string.IsNullOrWhiteSpace(camera.Serial) &&
                    !serial.Equals(camera.Serial.Trim(), StringComparison.OrdinalIgnoreCase)))
                    throw new FormatException($"{camera.Name} 缺少序列号或与已绑定序列号不一致。");
                int width = ReadInt(frame, "width", 1), height = ReadInt(frame, "height", 1);
                int x = ReadInt(frame, "x", 0), y = ReadInt(frame, "y", 0);
                if (x > int.MaxValue - width || y > int.MaxValue - height || width < 2 || height < 2)
                    throw new FormatException($"{camera.Name} 的标定像素窗口无效。");
                bool flipX = ReadFlag(frame, "flipX"), flipY = ReadFlag(frame, "flipY");
                ReadFlag(frame, "deviceReverseX");
                ReadFlag(frame, "deviceReverseY");
                frames.Add((serial, width, height, x, y, flipX, flipY));
            }
            if (frames.Select(frame => frame.Serial).Distinct(StringComparer.OrdinalIgnoreCase).Count() != frames.Count)
                throw new FormatException("同组不同相机不得使用相同序列号。");
            Frames = frames.AsReadOnly();
        }

        /// <summary>读取有最小值限制的整数属性，区分缺失和格式无效的输入。</summary>
        /// <param name="element">需校验的清单节点。</param>
        /// <param name="name">整数属性名称。</param>
        /// <param name="minimum">允许的最小整数值。</param>
        /// <returns>区域无关的整数。</returns>
        /// <exception cref="FormatException">属性缺失、溢出或小于最小值。</exception>
        private static int ReadInt(XElement element, string name, int minimum)
        {
            if (!int.TryParse((string)element.Attribute(name), NumberStyles.None, CultureInfo.InvariantCulture, out int value) ||
                value < minimum)
                throw new FormatException($"清单属性 {name} 须为不小于 {minimum} 的整数。");
            return value;
        }

        /// <summary>读取明确的布尔标志，防止在方向元数据缺失时默认使用错误方向。</summary>
        /// <param name="element">描述当前相机帧的清单节点。</param>
        /// <param name="name">必填方向属性的名称。</param>
        /// <returns>清单声明的布尔值。</returns>
        /// <exception cref="FormatException">属性缺失或无法确认为布尔值。</exception>
        private static bool ReadFlag(XElement element, string name)
        {
            if (!bool.TryParse((string)element.Attribute(name), out bool value))
                throw new FormatException($"清单须明确填写 {name} 为 true 或 false。");
            return value;
        }
    }

    /// <summary>
    /// 管理微调专用摆位清单及无损图像。每次保存先在同一父目录暂存再发布，
    /// 以免离线读取到半组图像。现有二维联合标定的图像和结果格式独立使用。
    /// </summary>
    internal static class RefinementFiles
    {
        /// <summary>读取批次下的完整摆位，检查组号、身份、拍摄来源和跨分组的重复图片。</summary>
        /// <param name="root">微调批次父目录，每个摆位存放在以 group- 开头的子目录。</param>
        /// <param name="cameras">此次求解中保持有效的相机参数，按编号升序。</param>
        /// <returns>按编号排序的摆位，调用方无需释放其中的元数据。</returns>
        /// <exception cref="IOException">批次为空、存在身份歧义、缺图、重复图像或无法读取。</exception>
        internal static RefinementGroup[] Load(string root, IReadOnlyList<VerificationCamera> cameras)
        {
            var groups = new List<RefinementGroup>();
            var numbers = new HashSet<int>();
            var fitHashes = new HashSet<string>(StringComparer.Ordinal);
            var holdoutHashes = new HashSet<string>(StringComparer.Ordinal);
            using (var sha = SHA256.Create())
            {
                foreach (string directory in Directory.GetDirectories(root, "group-*"))
                {
                    try
                    {
                        var group = new RefinementGroup(Path.Combine(directory, "group.xml"), cameras);
                        if (!numbers.Add(group.Number))
                            throw new FormatException($"组号 {group.Number} 重复。");
                        if (groups.Count != 0 &&
                            (groups[0].Synthetic != group.Synthetic ||
                             !groups[0].Frames.Select(frame => frame.Serial).SequenceEqual(
                                 group.Frames.Select(frame => frame.Serial), StringComparer.OrdinalIgnoreCase)))
                            throw new FormatException("同一批次的来源和各路相机序列号必须始终一致。");
                        foreach (VerificationCamera camera in cameras)
                            foreach (bool laser in new[] { false, true })
                                using (FileStream image = File.OpenRead(ImagePath(directory, camera.Id, laser)))
                                    (group.Holdout ? holdoutHashes : fitHashes).Add(Convert.ToBase64String(sha.ComputeHash(image)));
                        groups.Add(group);
                    }
                    catch (Exception error) when (error is IOException || error is FormatException || error is System.Xml.XmlException)
                    {
                        throw new IOException($"{directory} 的微调图像组无效。{error.Message}", error);
                    }
                }
            }
            if (groups.Count == 0)
                throw new IOException("批次目录中没有 group-* 摆位目录。");
            if (fitHashes.Overlaps(holdoutHashes))
                throw new IOException("拟合与留出分组之间存在内容相同的图像，请重新选择独立摆位。");
            return groups.OrderBy(group => group.Number).ToArray();
        }

        /// <summary>按相机编号和图像类型生成组内唯一的无损图像路径。</summary>
        /// <param name="directory">摆位目录。</param>
        /// <param name="id">正整数相机编号。</param>
        /// <param name="laser">真为激光图，假为关闭光源时的圆点板图。</param>
        /// <returns>对应 PNG 文件路径。</returns>
        internal static string ImagePath(string directory, int id, bool laser) =>
            Path.Combine(directory, $"Cam{id.ToString(CultureInfo.InvariantCulture)}-{(laser ? "laser" : "board")}.png");

        /// <summary>
        /// 原子发布一组经过现场分阶段采集的圆点和激光帧。序列号和设备翻转来自已验证的连接设置，
        /// 在线图像方向与标定轴一致，偏移使用现有 Param.xml 的标定坐标约定。
        /// </summary>
        /// <param name="root">选定的批次父目录。</param>
        /// <param name="number">唯一的正整数组号，已存在时发布失败。</param>
        /// <param name="holdout">为真时此组专用于独立评价。</param>
        /// <param name="cameras">保持连接时的相机编号、序列号和已验证 ROI，顺序必须与帧数组一致。</param>
        /// <param name="board">各路激光被物理禁用时的圆点图，借用至写盘结束。</param>
        /// <param name="laser">各路依序曝光得到的激光图，借用至写盘结束。</param>
        /// <returns>已完整发布的摆位目录。</returns>
        /// <exception cref="IOException">组号冲突、图像尺寸不符或文件写入失败。</exception>
        internal static string SaveGroup(string root, int number, bool holdout, IReadOnlyList<VerificationCamera> cameras,
            HImage[] board, HImage[] laser)
        {
            string name = $"group-{number.ToString("D6", CultureInfo.InvariantCulture)}";
            if (Directory.EnumerateDirectories(root, "group-*").Any(directory =>
                new RefinementGroup(Path.Combine(directory, "group.xml"), cameras).Number == number))
                throw new IOException($"组号 {number} 已存在。");
            return Publish(root, name, directory =>
            {
                var manifest = new XElement("refinementGroup", new XAttribute("version", 1), new XAttribute("number", number),
                    new XAttribute("split", holdout ? "holdout" : "fit"), new XAttribute("source", "field"));
                for (int i = 0; i < cameras.Count; i++)
                {
                    VerificationCamera camera = cameras[i];
                    CameraRoi roi = camera.Roi;
                    foreach (bool isLaser in new[] { false, true })
                    {
                        HImage image = isLaser ? laser[i] : board[i];
                        image.GetImageSize(out int width, out int height);
                        if (width != roi.Width || height != roi.Height)
                            throw new IOException($"{camera.Name} 实际帧尺寸与连接时核对的 ROI 不一致。");
                        image.WriteImage("png", 0, ImagePath(directory, camera.Id, isLaser));
                    }
                    manifest.Add(new XElement("camera", new XAttribute("id", camera.Id),
                        new XAttribute("serial", camera.Serial.Trim()), new XAttribute("width", roi.Width),
                        new XAttribute("height", roi.Height), new XAttribute("x", roi.OffsetX), new XAttribute("y", roi.OffsetY),
                        new XAttribute("flipX", false), new XAttribute("flipY", false),
                        new XAttribute("deviceReverseX", roi.DeviceReverseX), new XAttribute("deviceReverseY", roi.DeviceReverseY)));
                }
                manifest.Save(Path.Combine(directory, "group.xml"));
            });
        }

        /// <summary>
        /// 写入新建的暂存目录，全部成功后原地改名发布。对 Windows 可能暂时占用文件造成的改名错误作短时重试，
        /// 失败时仅清理本次创建的目录。调用方应在后台线程发起文件写入和发布。
        /// </summary>
        /// <param name="parent">已存在的父目录。</param>
        /// <param name="name">在该父目录下唯一的新目录名称。</param>
        /// <param name="write">接收暂存绝对路径并写入本次全部文件的同步操作。</param>
        /// <returns>已经完整写入的发布路径。</returns>
        /// <exception cref="IOException">写入失败或发布目标已经存在。</exception>
        /// <exception cref="AggregateException">写入和清理暂存目录均失败。</exception>
        internal static string Publish(string parent, string name, Action<string> write)
        {
            parent = Path.GetFullPath(parent);
            string final = Path.Combine(parent, name);
            string staging = Directory.CreateDirectory(Path.Combine(parent, ".refinement-" + Guid.NewGuid().ToString("N"))).FullName;
            try
            {
                write(staging);
                for (int attempt = 0; ; attempt++)
                {
                    try
                    {
                        Directory.Move(staging, final);
                        break;
                    }
                    catch (IOException error) when (attempt < 4 && !Directory.Exists(final) && !File.Exists(final) &&
                        (error.HResult == unchecked((int)0x80070005) || error.HResult == unchecked((int)0x80070020) ||
                         error.HResult == unchecked((int)0x80070021)))
                    {
                        // 暂存文件刚写完时可能被本机文件扫描程序短暂占用，目录改名必须等待文件释放。
                        Thread.Sleep(50 << attempt);
                    }
                }
                return final;
            }
            catch (Exception error)
            {
                try
                {
                    Directory.Delete(staging, true);
                }
                catch (Exception cleanup)
                {
                    throw new AggregateException(error, cleanup);
                }
                throw;
            }
        }
    }
}
