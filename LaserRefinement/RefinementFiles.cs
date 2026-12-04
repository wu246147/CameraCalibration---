using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Threading;
using System.Xml.Linq;
using HalconDotNet;
using CalibrationVerification;

namespace MultiCameraCalibration.LaserRefinement
{
    /// <summary>
    /// 微调批次中的独立摆位。两类图像共享相机顺序、身份和像素窗，来源可以是内存原图或磁盘批次。
    /// 内存摆位接管采集帧，删除或关窗时须释放。磁盘摆位按需打开图像。后台读取期间不得释放或修改摆位。
    /// </summary>
    internal sealed class RefinementGroup : IDisposable, INotifyPropertyChanged
    {
        /// <summary>本组的原始清单，保留取像方向和来源。格式与离线批次一致。</summary>
        private readonly XElement manifest;

        /// <summary>按清单相机顺序排列的编号，以及本组接管的两类内存原图。文件批次的原图数组为空。</summary>
        private readonly int[] cameraIds;
        private readonly HImage[] board, laser;

        /// <summary>只在所有者释放本组时置位，防止再次访问已经释放的帧。</summary>
        private bool disposed;
        /// <summary>批次内唯一的正整数组号。</summary>
        internal int Number { get; }

        /// <summary>为真时整组仅用于留出评价。</summary>
        internal bool Holdout { get; private set; }

        /// <summary>为真时来源为合成数据，用于区分离线计算验证和现场采集。</summary>
        internal bool Synthetic { get; }

        /// <summary>逐路已验证的身份、窗口大小、标定像素偏移和方向，顺序与加载相机一致。</summary>
        internal IReadOnlyList<(string Serial, int Width, int Height, int X, int Y, bool FlipX, bool FlipY)> Frames { get; }

        /// <summary>磁盘摆位的原始目录，包含配对图像及 group.xml。在线采集组为空。</summary>
        internal string DirectoryPath { get; }

        /// <summary>用于界面列表区分摆位编号和拟合用途。</summary>
        public string DisplayName => $"第 {Number} 组 · {(Holdout ? "留出" : "拟合")}";

        /// <summary>界面修改摆位用途时通知列表刷新名称，在界面线程触发。</summary>
        public event PropertyChangedEventHandler PropertyChanged;

        /// <summary>在界面线程切换摆位参与拟合或独立留出的用途，并同步批次清单。</summary>
        /// <param name="holdout">为真时留出本组，为假时纳入拟合。</param>
        /// <remarks>后台正在读取或保存本组时不得修改。</remarks>
        internal void SetHoldout(bool holdout)
        {
            if (Holdout == holdout)
                return;
            Holdout = holdout;
            manifest.SetAttributeValue("split", holdout ? "holdout" : "fit");
            PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(nameof(DisplayName)));
        }

        /// <summary>读取一个版本 1 的摆位清单，将其按当前相机顺序规范化。</summary>
        /// <param name="manifest">名称为 group.xml 的清单绝对路径。</param>
        /// <param name="cameras">当前批次加载的至少两台相机；填写的序列号必须与清单相符。</param>
        /// <exception cref="IOException">清单或图像无法访问。</exception>
        /// <exception cref="FormatException">身份、组号、图像窗口或元数据无效。</exception>
        internal RefinementGroup(string manifest, IReadOnlyList<VerificationCamera> cameras)
            : this(XElement.Load(manifest), Path.GetDirectoryName(manifest), cameras)
        {
        }

        /// <summary>按当前相机顺序解释文件或在线生成的清单，并在校验完成后接管内存帧。</summary>
        /// <param name="root">版本为 1 的摆位清单。本类型保留节点，调用方不得继续修改。</param>
        /// <param name="directory">磁盘摆位目录，在线摆位为空。</param>
        /// <param name="cameras">已加载且按编号升序排列的相机，须与清单完全对应。</param>
        /// <param name="board">与相机顺序一致的圆点板图数组，文件摆位为空。</param>
        /// <param name="laser">与相机顺序一致的激光图数组，文件摆位为空。</param>
        /// <exception cref="FormatException">摆位清单的编号、身份、像素窗口或来源无效。</exception>
        private RefinementGroup(XElement root, string directory, IReadOnlyList<VerificationCamera> cameras,
            HImage[] board = null, HImage[] laser = null)
        {
            DirectoryPath = directory;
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
            cameraIds = cameras.Select(camera => camera.Id).ToArray();
            manifest = root;
            this.board = board;
            this.laser = laser;
        }

        /// <summary>核对一组刚取得的圆点图和激光图，记录实际取像窗口并构建无需写盘的摆位。</summary>
        /// <param name="number">批次中唯一的正整数摆位编号。</param>
        /// <param name="holdout">是否将整个摆位用于留出验证。</param>
        /// <param name="cameras">按相机编号升序排列且已绑定设备的相机参数。</param>
        /// <param name="board">各路圆点板图，顺序与相机一致，成功后由结果接管，失败时调用方仍须释放。</param>
        /// <param name="laser">各路激光图，顺序与相机一致，成功后由结果接管，失败时调用方仍须释放。</param>
        /// <returns>已绑定采集窗口和原图的摆位。</returns>
        /// <exception cref="IOException">某一路的实际帧尺寸与连接时核对的窗口不一致。</exception>
        internal static RefinementGroup FromCapture(int number, bool holdout, IReadOnlyList<VerificationCamera> cameras,
            HImage[] board, HImage[] laser)
        {
            var manifest = new XElement("refinementGroup", new XAttribute("version", 1), new XAttribute("number", number),
                new XAttribute("split", holdout ? "holdout" : "fit"), new XAttribute("source", "field"));
            for (int i = 0; i < cameras.Count; i++)
            {
                VerificationCamera camera = cameras[i];
                foreach (HImage image in new[] { board[i], laser[i] })
                {
                    image.GetImageSize(out int width, out int height);
                    if (width != camera.FrameWidth || height != camera.FrameHeight)
                        throw new IOException($"{camera.Name} 实际帧尺寸 {width}×{height} 与连接时核对的 {camera.ImageSize} 不一致。");
                }
                CameraRoi roi = camera.Roi;
                manifest.Add(new XElement("camera", new XAttribute("id", camera.Id),
                    new XAttribute("serial", camera.Serial.Trim()), new XAttribute("width", camera.FrameWidth),
                    new XAttribute("height", camera.FrameHeight), new XAttribute("x", roi?.OffsetX ?? 0), new XAttribute("y", roi?.OffsetY ?? 0),
                    new XAttribute("flipX", false), new XAttribute("flipY", false),
                    new XAttribute("deviceReverseX", roi?.DeviceReverseX ?? false),
                    new XAttribute("deviceReverseY", roi?.DeviceReverseY ?? false)));
            }
            return new RefinementGroup(manifest, null, cameras, board, laser);
        }

        /// <summary>打开指定帧供只读处理。对采集组引用现有 HALCON 对象，磁盘组按需加载原图。</summary>
        /// <param name="cameraIndex">按标定参数顺序排列的从零开始的相机索引。</param>
        /// <param name="isLaser">真为激光图，假为圆点板图。</param>
        /// <returns>调用方负责释放的图像句柄。内存帧共享像素，禁止原地修改。</returns>
        /// <exception cref="ObjectDisposedException">摆位已经释放。</exception>
        /// <exception cref="InvalidOperationException">实际帧尺寸与清单不一致。</exception>
        internal HImage OpenFrame(int cameraIndex, bool isLaser)
        {
            if (disposed)
                throw new ObjectDisposedException(nameof(RefinementGroup));
            HImage[] images = isLaser ? laser : board;
            if (images != null)
                return images[cameraIndex].CopyObj(1, 1);

            HImage image = new HImage(RefinementFiles.ImagePath(DirectoryPath, cameraIds[cameraIndex], isLaser));
            try
            {
                image.GetImageSize(out int width, out int height);
                var frame = Frames[cameraIndex];
                if (width != frame.Width || height != frame.Height)
                    throw new InvalidOperationException($"帧尺寸 {width}×{height} 与清单 {frame.Width}×{frame.Height} 不同。");
                return image;
            }
            catch
            {
                image.Dispose();
                throw;
            }
        }

        /// <summary>将原始图像和清单写入一个新摆位目录。磁盘摆位直接复制原文件，内存摆位保存为无损 PNG。</summary>
        /// <param name="directory">已创建且为空的目标摆位目录，由上层在写完完整批次后发布。</param>
        /// <remarks>由后台执行，调用方须保证摆位未释放、磁盘输入保持可读。</remarks>
        internal void WriteTo(string directory)
        {
            for (int i = 0; i < cameraIds.Length; i++)
                foreach (bool isLaser in new[] { false, true })
                {
                    string path = RefinementFiles.ImagePath(directory, cameraIds[i], isLaser);
                    if (DirectoryPath != null)
                        File.Copy(RefinementFiles.ImagePath(DirectoryPath, cameraIds[i], isLaser), path);
                    else
                        using (HImage image = OpenFrame(i, isLaser))
                            image.WriteImage("png", 0, path);
                }
            manifest.Save(Path.Combine(directory, "group.xml"));
        }

        /// <summary>释放本组持有的所有内存原图。所有后台读取结束后才可调用，可重复调用。</summary>
        public void Dispose()
        {
            if (disposed)
                return;
            disposed = true;
            if (board != null)
                foreach (HImage image in board.Concat(laser))
                    image.Dispose();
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
        /// <returns>按编号排序的磁盘摆位，由调用方在用完后释放。</returns>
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

        /// <summary>将列表中的完整摆位一次保存为新的可重新打开的微调批次。只有全部组写入成功后才发布目录。</summary>
        /// <param name="parent">已存在的目标父目录。</param>
        /// <param name="groups">至少一个有效摆位，编号在本批次内唯一，写盘期间保持图像和源文件可读。</param>
        /// <returns>新创建的微调批次目录。</returns>
        /// <exception cref="IOException">写图、复制源文件或发布目录失败。</exception>
        internal static string SaveBatch(string parent, IReadOnlyList<RefinementGroup> groups)
        {
            string name = $"微调图像-{DateTime.Now:yyyyMMdd-HHmmss}-{Guid.NewGuid().ToString("N").Substring(0, 8)}";
            return Publish(parent, name, directory =>
            {
                foreach (RefinementGroup group in groups)
                {
                    string folder = $"group-{group.Number.ToString("D6", CultureInfo.InvariantCulture)}";
                    group.WriteTo(Directory.CreateDirectory(Path.Combine(directory, folder)).FullName);
                }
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
