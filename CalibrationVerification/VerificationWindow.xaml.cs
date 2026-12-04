using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using HalconDotNet;
using HelixToolkit.Wpf;
using Microsoft.Win32;
using MultiCameraCalibration;
using Forms = System.Windows.Forms;

namespace CalibrationVerification
{
    /// <summary>
    /// 管理参数组、在线相机和最近一次重建的 WPF 窗口。界面线程统一切换状态，
    /// 读写文件、设备调用和重建在后台串行发起。窗口关闭前等待相机释放。
    /// </summary>
    public partial class VerificationWindow : Window
    {
        /// <summary>按相机索引分配的点云和轮廓颜色。相机数超过调色板时循环使用。</summary>
        private static readonly Color[] CameraColors =
        {
            Colors.DeepSkyBlue, Colors.Orange, Colors.SpringGreen, Colors.Violet,
            Colors.Yellow, Colors.Salmon, Colors.Turquoise, Colors.SkyBlue
        };

        /// <summary>当前生效的参数组。窗口负责释放各相机的 HALCON 参数。</summary>
        private VerificationCamera[] cameras = Array.Empty<VerificationCamera>();

        /// <summary>已加载参数批次的实际参考相机编号。</summary>
        private int referenceCameraId;

        /// <summary>在线采集会话。仅当整组都成功连接时存在。</summary>
        private CameraGroup group;

        /// <summary>最近成功处理的一轮结果，按配置索引排列。清空后只显示取像配置。</summary>
        private LaserResult[] results;

        /// <summary>与最近一轮重建结果对应的源图像。由窗口持有，清空结果时释放。</summary>
        private HImage[] resultImages;

        /// <summary>上次成功保存的目录，用于预选下一次的输出位置。</summary>
        private string exportDirectory;

        /// <summary>后台操作占用会话时为真，避免设备和 HALCON 参数被同时释放或改写。</summary>
        private bool busy;

        /// <summary>
        /// 创建窗口、加载 XAML，并在尚未加载参数时禁用采集和预览操作。
        /// </summary>
        public VerificationWindow()
        {
            InitializeComponent();
            UpdateControls();
        }

        /// <summary>
        /// 打开目录选择器并更新相机参数路径。路径修改会使已加载的参数失效。
        /// </summary>
        /// <param name="sender">相机参数目录的浏览按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private void BrowseParameters(object sender, RoutedEventArgs e)
        {
            BrowseDirectory(ParameterDirectory);
        }

        /// <summary>
        /// 打开目录选择器并更新可选外参批次路径。清空文本框后可恢复从相机参数目录读外参。
        /// </summary>
        /// <param name="sender">独立外参目录的浏览按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private void BrowseExtrinsics(object sender, RoutedEventArgs e)
        {
            BrowseDirectory(ExtrinsicDirectory);
        }

        /// <summary>
        /// 以当前路径打开系统目录选择器。取消时保留原值，确认时写回输入框并触发配置变更事件。
        /// </summary>
        /// <param name="target">接收已选目录的路径输入框。</param>
        private static void BrowseDirectory(TextBox target)
        {
            using (var dialog = new Forms.FolderBrowserDialog { SelectedPath = target.Text, ShowNewFolderButton = false })
            {
                if (dialog.ShowDialog() == Forms.DialogResult.OK)
                    target.Text = dialog.SelectedPath;
            }
        }

        /// <summary>
        /// 修改目录、参考 ID 或 ROI 选项时清空已加载配置，防止继续使用修改前的重建参数。
        /// 编辑仅允许在没有在线会话且无后台操作时进行。
        /// </summary>
        /// <param name="sender">发生变化的参数输入框或 ROI 复选框。</param>
        /// <param name="e">输入文本或勾选状态变更的路由事件。</param>
        private void SetupChanged(object sender, RoutedEventArgs e)
        {
            if (cameras.Length == 0 || group != null || busy)
                return;

            ClearSetup();
            Status.Text = "加载选项已修改，请重新加载参数。";
            UpdateControls();
        }

        /// <summary>
        /// 后台读取并校验全组标定数据，勾选时一并校验各路 ROI。读取成功后才替换相机列表和参考相机，
        /// 读取失败时由操作边界显示带文件路径的错误。
        /// </summary>
        /// <param name="sender">加载参数按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void LoadClicked(object sender, RoutedEventArgs e)
        {
            await RunOperation("正在加载相机参数…", async () =>
            {
                string root = ParameterDirectory.Text.Trim();
                string extrinsics = ExtrinsicDirectory.Text.Trim();
                string referenceText = ReferenceId.Text.Trim();
                bool readRoi = ReadRoiOption.IsChecked == true;
                int? reference = null;
                if (root.Length == 0)
                    throw new ArgumentException("请选择相机参数目录。");
                if (referenceText.Length != 0)
                {
                    if (!int.TryParse(referenceText, NumberStyles.None, CultureInfo.InvariantCulture, out int id) || id <= 0)
                        throw new ArgumentException("参考相机 ID 须为正整数。");
                    reference = id;
                }

                var setup = await Task.Run(() => VerificationCamera.Load(root, extrinsics, reference, readRoi));
                ClearSetup();
                cameras = setup.Cameras;
                referenceCameraId = setup.Reference;
                CloudTitle.Text = $"融合点云（Cam{setup.Reference} 坐标，mm）";
                CameraList.ItemsSource = cameras;
                CameraList.SelectedIndex = 0;
                Status.Text = $"已加载 {cameras.Length} 台相机的参数，参考相机为 Cam{setup.Reference}。" +
                    (readRoi ? "各路取像尺寸采用 Param.xml ROI。" : string.Empty);
            });
        }

        /// <summary>
        /// 枚举当前 MVS 设备，并在绑定按钮下方列出可选序列号。选择后更新当前参数行，
        /// 设备在点击连接前不会被打开。
        /// </summary>
        /// <param name="sender">搜索并绑定设备的按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void BindClicked(object sender, RoutedEventArgs e)
        {
            CameraList.CommitEdit(DataGridEditingUnit.Row, true);
            var camera = (VerificationCamera)CameraList.SelectedItem;
            ContextMenu menu = null;
            await RunOperation("正在搜索相机…", async () =>
            {
                CameraDevice[] devices = await Task.Run(CameraGroup.Discover);
                if (devices.Length == 0)
                {
                    Status.Text = "未搜索到可用相机。";
                    return;
                }

                menu = new ContextMenu { PlacementTarget = BindButton };
                foreach (CameraDevice device in devices)
                {
                    var item = new MenuItem
                    {
                        Header = device.DisplayName,
                        IsEnabled = !cameras.Any(other => other != camera &&
                            string.Equals(other.Serial?.Trim(), device.Serial, StringComparison.OrdinalIgnoreCase))
                    };
                    item.Click += (_, __) =>
                    {
                        camera.Serial = device.Serial;
                        CameraList.Items.Refresh();
                        CameraList.SelectedItem = camera;
                        Status.Text = $"{camera.Name} 已绑定设备 {device.Serial}。";
                    };
                    menu.Items.Add(item);
                }
                Status.Text = $"已找到 {devices.Length} 台相机，请为 {camera.Name} 选择设备。";
            });
            if (menu != null)
                menu.IsOpen = true;
        }

        /// <summary>
        /// 提交表格编辑后按序列号连接所有相机，配置单帧软件触发和手动曝光。
        /// 已加载 ROI 时在启动采集前应用该窗口，断开时由相机组恢复连接前的窗口。
        /// </summary>
        /// <param name="sender">连接全部按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void ConnectClicked(object sender, RoutedEventArgs e)
        {
            CameraList.CommitEdit(DataGridEditingUnit.Row, true);
            await RunOperation("正在连接全部相机…", async () =>
            {
                CameraInput[] inputs = cameras.Select(camera =>
                    new CameraInput(camera.Id, (camera.Serial ?? string.Empty).Trim(), camera.IntrinsicPath)).ToArray();
                if (inputs.Any(camera => camera.Serial.Length == 0) ||
                    inputs.Select(camera => camera.Serial).Distinct(StringComparer.OrdinalIgnoreCase).Count() != inputs.Length)
                    throw new ArgumentException("每台相机须填写不同的设备序列号。");

                IReadOnlyDictionary<int, float?> exposures = ReadExposures();
                group = await Task.Run(() => CameraGroup.Connect(inputs, exposures,
                    (index, device) => cameras[index].Roi?.Apply(device, cameras[index].Name)));
                Status.Text = $"已连接 {cameras.Length} 台相机，可以采集并融合。";
            });
        }

        /// <summary>
        /// 在线更新各相机已填写的手动曝光。空白项保持设备当前设置，设备拒绝某项时显示具体错误。
        /// </summary>
        /// <param name="sender">应用曝光按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void ApplyExposureClicked(object sender, RoutedEventArgs e)
        {
            CameraList.CommitEdit(DataGridEditingUnit.Row, true);
            await RunOperation("正在应用曝光设置…", async () =>
            {
                IReadOnlyDictionary<int, float?> exposures = ReadExposures();
                await Task.Run(() => group.ApplyExposure(exposures));
                Status.Text = "已应用填写的曝光设置。";
            });
        }

        /// <summary>
        /// 按相机编号读取界面曝光设置，统一转换为 MVS 使用的单精度微秒值。
        /// </summary>
        /// <returns>每台已加载相机均有一项。留空的曝光对应空值。</returns>
        /// <exception cref="ArgumentException">曝光格式无效、非有限或小于等于零。</exception>
        private IReadOnlyDictionary<int, float?> ReadExposures()
        {
            var exposures = new Dictionary<int, float?>(cameras.Length);
            foreach (VerificationCamera camera in cameras)
            {
                string text = camera.ExposureText?.Trim();
                float? exposure = null;
                if (!string.IsNullOrEmpty(text))
                {
                    if (!float.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out float value) ||
                        !IsFinite(value) || value <= 0)
                        throw new ArgumentException($"{camera.Name} 的曝光时间须为有限正数，单位为微秒。");
                    exposure = value;
                }
                exposures.Add(camera.Id, exposure);
            }
            return exposures;
        }

        /// <summary>
        /// 手动点亮当前选中相机的 Line1，便于对该路光源进行独立检查。
        /// </summary>
        /// <param name="sender">打开 Line1 按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void LineOnClicked(object sender, RoutedEventArgs e)
        {
            await SetSelectedLine1(true);
        }

        /// <summary>
        /// 关掉当前选中相机的常亮输出，并使它恢复为曝光时点亮。
        /// </summary>
        /// <param name="sender">关闭 Line1 按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void LineOffClicked(object sender, RoutedEventArgs e)
        {
            await SetSelectedLine1(false);
        }

        /// <summary>
        /// 锁定当前所选相机，后台切换该设备的 Line1，结束后在界面显示结果。
        /// </summary>
        /// <param name="enabled">为真时持续点亮，为假时恢复曝光同步。</param>
        private Task SetSelectedLine1(bool enabled)
        {
            int index = CameraList.SelectedIndex;
            string name = cameras[index].Name;
            return RunOperation($"正在切换 {name} 的 Line1…", async () =>
            {
                await Task.Run(() => group.SetLine1(index, enabled));
                Status.Text = enabled ? $"{name} 的 Line1 已手动点亮。" : $"{name} 已关闭常亮，Line1 已恢复曝光同步。";
            });
        }

        /// <summary>
        /// 结束当前在线会话，在后台停止采集并释放所有设备句柄。保留已加载的标定参数。
        /// </summary>
        /// <param name="sender">断开按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void DisconnectClicked(object sender, RoutedEventArgs e)
        {
            await RunOperation("正在断开相机…", DisconnectAsync);
        }

        /// <summary>
        /// 先解除窗口对在线会话的引用，再在后台释放资源。释放失败由调用方显示具体 SDK 错误。
        /// </summary>
        private async Task DisconnectAsync()
        {
            CameraGroup previous = group;
            group = null;
            await Task.Run(previous.Dispose);
            Status.Text = "相机已断开。";
        }

        /// <summary>
        /// 应用表格中的当前曝光，逐台触发取像并在取得完整一轮图像后执行激光重建。
        /// 相机间隔从上一台取帧完成开始计时。
        /// </summary>
        /// <param name="sender">采集并融合按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void CaptureClicked(object sender, RoutedEventArgs e)
        {
            CameraList.CommitEdit(DataGridEditingUnit.Row, true);
            await RunOperation("正在依次触发、取像并重建点云…", () =>
            {
                if (!int.TryParse(IntervalInput.Text, NumberStyles.Integer, CultureInfo.InvariantCulture, out int intervalMs) || intervalMs <= 0)
                    throw new ArgumentException("相机间隔须为正整数，单位为毫秒。");
                IReadOnlyDictionary<int, float?> exposures = ReadExposures();
                return ProcessImages(() => AcquireImages(exposures, intervalMs));
            });
        }

        /// <summary>
        /// 将本轮曝光设置应用后依次取像。后台调用时窗口操作保持禁用，
        /// 取像异常后释放会话以清理未完成的触发。
        /// </summary>
        /// <param name="exposures">按相机编号索引的曝光时间，单位为微秒。空值沿用设备设置。</param>
        /// <param name="intervalMs">相邻相机之间的正整数等待时间，单位为毫秒，从上一台取帧结束计时。</param>
        /// <returns>与当前相机配置逐项对应的 HALCON 图像，由调用方释放。</returns>
        private async Task<HImage[]> AcquireImages(IReadOnlyDictionary<int, float?> exposures, int intervalMs)
        {
            await Task.Run(() => group.ApplyExposure(exposures));
            try
            {
                return await Task.Run(() => group.CaptureSequential(intervalMs));
            }
            catch (Exception error)
            {
                try
                {
                    await DisconnectAsync();
                }
                catch (Exception cleanup)
                {
                    throw new AggregateException(error, cleanup);
                }
                throw new InvalidOperationException($"取像失败，已断开相机，请重新连接。{error.Message}", error);
            }
        }

        /// <summary>
        /// 选择首台相机的图像，以同名文件配对整轮离线图像并走相同的重建流程。
        /// </summary>
        /// <param name="sender">打开离线图像组按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void OfflineClicked(object sender, RoutedEventArgs e)
        {
            var dialog = new OpenFileDialog
            {
                Title = $"从 {cameras[0].Name} 子目录选择本轮图像",
                Filter = "图像文件|*.png;*.bmp;*.jpg;*.jpeg;*.tif;*.tiff;*.pgm;*.ppm;*.hobj|所有文件|*.*"
            };
            if (dialog.ShowDialog(this) != true)
                return;

            await RunOperation("正在读取离线图像并重建点云…", () =>
                ProcessImages(() => Task.Run(() => LaserReconstruction.ReadImages(dialog.FileName, cameras))));
        }

        /// <summary>
        /// 读取界面上的检测参数，取得整轮图像后在后台运行重建，并在所有相机处理完成后发布结果。
        /// 成功时保留对应的源图像用于导出，重建失败时释放本轮图像。须在独占的界面操作中调用。
        /// </summary>
        /// <param name="acquire">取得完整 HALCON 图像组的异步操作。它将图像所有权转交给本方法。</param>
        /// <returns>取像、重建和界面更新结束时完成的任务。</returns>
        /// <exception cref="ArgumentException">激光线参数的格式或范围无效。</exception>
        /// <exception cref="AggregateException">后台重建失败，包含对应相机的错误详情。</exception>
        private async Task ProcessImages(Func<Task<HImage[]>> acquire)
        {
            var settings = ReadLaserSettings();
            ClearResults();
            HImage[] images = await acquire();
            try
            {
                results = await Task.Run(() => LaserReconstruction.Run(cameras, images,
                    settings.Sigma, settings.Low, settings.High, settings.Minimum));
            }
            catch
            {
                foreach (HImage image in images)
                    image.Dispose();
                throw;
            }
            resultImages = images;
            ShowResults();
        }

        /// <summary>读取并验证激光中心线参数，确保融合与微调使用同一组算子设置。</summary>
        /// <returns>高斯尺度、低高响应阈值和最少轮廓点数。</returns>
        /// <exception cref="ArgumentException">参数格式无效或数值超出允许范围。</exception>
        private (double Sigma, double Low, double High, int Minimum) ReadLaserSettings()
        {
            if (!double.TryParse(SigmaInput.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double sigma) ||
                !double.TryParse(LowInput.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double low) ||
                !double.TryParse(HighInput.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double high) ||
                !int.TryParse(MinPointsInput.Text, NumberStyles.Integer, CultureInfo.InvariantCulture, out int minimum) ||
                !IsFinite(sigma) || !IsFinite(low) || !IsFinite(high) || sigma <= 0 || low < 0 || high <= 0 || low > high || minimum < 2)
                throw new ArgumentException("请输入有效的激光参数。σ 和高阈值须大于零，低阈值在 0 到高阈值之间，最少点数至少为 2。");
            return (sigma, low, high, minimum);
        }

        /// <summary>
        /// 在当前已加载的参数和设备会话上打开微调窗口。窗口以模态运行，
        /// 相机参数和中心线配置在处理期间由主窗口保持有效。
        /// </summary>
        /// <param name="sender">激光外参微调按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void RefinementClicked(object sender, RoutedEventArgs e)
        {
            CameraList.CommitEdit(DataGridEditingUnit.Row, true);
            await RunOperation("激光外参微调正在使用当前标定参数…", () =>
            {
                var window = new RefinementWindow(cameras, referenceCameraId, ReadLaserSettings(),
                    () => group != null && cameras.All(camera => camera.Roi != null), CaptureRefinementFrame) { Owner = this };
                window.ShowDialog();
                Status.Text = "已退出激光外参微调。";
                return Task.CompletedTask;
            });
        }

        /// <summary>
        /// 采集当前微调阶段的整轮图像。圆点阶段在操作员已物理禁用激光后建立曝光同步基线，再普通取像。
        /// 激光阶段复用逐台曝光。任一阶段失败后尝试恢复该基线，并断开会话清除待处理触发。
        /// </summary>
        /// <param name="laser">为真时逐台采集激光帧，为假时普通同步采集；调用方须在前置提示中确认现场状态。</param>
        /// <returns>逐相机对应的整组 HALCON 图像，调用方接管释放。</returns>
        /// <exception cref="InvalidOperationException">会话不可用、未校验 ROI 或某一阶段采集失败。</exception>
        /// <exception cref="AggregateException">采集和曝光同步恢复或断开均出现错误。</exception>
        private async Task<HImage[]> CaptureRefinementFrame(bool laser)
        {
            CameraGroup current = group;
            if (current == null || cameras.Any(camera => camera.Roi == null))
                throw new InvalidOperationException("在线微调需连接全部相机，并在加载时启用经设备读回核对的 Param.xml ROI。");
            if (!int.TryParse(IntervalInput.Text, NumberStyles.None, CultureInfo.InvariantCulture, out int interval) || interval <= 0)
                throw new ArgumentException("相机间隔须为正整数，单位为毫秒。");
            IReadOnlyDictionary<int, float?> exposures = ReadExposures();
            try
            {
                return await Task.Run(() =>
                {
                    current.ApplyExposure(exposures);
                    if (laser)
                        return current.CaptureSequential(interval);

                    // 操作员已物理禁用激光。此处撤销可能的常亮并建立曝光同步基线，曝光禁光由外部保证。
                    for (int i = 0; i < cameras.Length; i++)
                        current.SetLine1(i, false);
                    return current.Capture();
                });
            }
            catch (Exception error)
            {
                var errors = new List<Exception> { error };
                errors.AddRange(await Task.Run(() =>
                {
                    var recovery = new List<Exception>();
                    for (int i = 0; i < cameras.Length; i++)
                    {
                        try { current.SetLine1(i, false); }
                        catch (Exception failure) { recovery.Add(failure); }
                    }
                    return recovery;
                }));
                try { await DisconnectAsync(); }
                catch (Exception failure) { errors.Add(failure); }
                if (errors.Count > 1)
                    throw new AggregateException("采集失败，设备或光源恢复亦发生错误。", errors);
                throw new InvalidOperationException($"采集失败，已断开相机。{error.Message}", error);
            }
        }

        /// <summary>
        /// 在界面线程选择输出目录，再将当前轮各相机源图像和融合点云交给后台统一保存。
        /// 取消选择时保留当前结果，写入期间锁定界面操作，防止图像被释放或更换。
        /// </summary>
        /// <param name="sender">保存图片和点云按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void SaveClicked(object sender, RoutedEventArgs e)
        {
            if (busy || resultImages == null)
                return;

            string folder;
            using (var dialog = new Forms.FolderBrowserDialog
            {
                Description = "选择保存目录。各相机原图按编号追加，mulPointCloud.ply 更新为本轮融合点云。",
                SelectedPath = Directory.Exists(exportDirectory) ? exportDirectory : string.Empty,
                ShowNewFolderButton = true
            })
            {
                if (dialog.ShowDialog() != Forms.DialogResult.OK)
                    return;
                folder = dialog.SelectedPath;
            }

            await RunOperation("正在保存各相机图片和融合点云…", async () =>
            {
                int number = await Task.Run(() => VerificationExport.Save(folder, cameras, resultImages, results));
                exportDirectory = folder;
                long points = results.Sum(result => (long)result.Points.Count);
                Status.Text = $"已保存第 {number:D3} 组的 {cameras.Length} 张图片和 mulPointCloud.ply（{points:N0} 点）至 {folder}。";
            });
        }

        /// <summary>
        /// 检查输入给 HALCON 的检测参数是否为有限实数，排除解析器可识别的非数和无穷值。
        /// </summary>
        /// <param name="value">从输入框解析的双精度数值。</param>
        /// <returns>正常的有限数值返回真，NaN 和正负无穷返回假。</returns>
        private static bool IsFinite(double value)
        {
            return !double.IsNaN(value) && !double.IsInfinity(value);
        }

        /// <summary>
        /// 用各相机的固定颜色叠加同一参考坐标系中的点，显示每路点数并适应视图。
        /// 保留零点相机的图例，提示本次重建是否覆盖完整相机组。
        /// </summary>
        private void ShowResults()
        {
            for (int i = 0; i < results.Length; i++)
            {
                LaserResult result = results[i];
                Color color = CameraColors[i % CameraColors.Length];
                if (result.Points.Count != 0)
                    CloudView.Children.Add(new PointsVisual3D { Color = color, Size = 3, Points = result.Points });

                Legend.Children.Add(new Border
                {
                    Background = new SolidColorBrush(color),
                    CornerRadius = new CornerRadius(3),
                    Padding = new Thickness(7, 3, 7, 3),
                    Margin = new Thickness(0, 0, 8, 4),
                    Child = new TextBlock { Text = $"{cameras[i].Name} · {result.Points.Count:N0} 点", Foreground = Brushes.Black }
                });
            }

            int total = results.Sum(result => result.Points.Count);
            int missing = results.Count(result => result.Points.Count == 0);
            Status.Text = total == 0 ? "本轮未重建出有效激光点。请检查图像和激光检测参数。" :
                $"融合点云共 {total:N0} 点。" + (missing == 0 ? string.Empty : $"其中 {missing} 台相机未重建出有效点。");
            UpdatePreview();
            if (total != 0)
                CloudView.ZoomExtents();
        }

        /// <summary>
        /// 切换相机时显示对应原帧与亚像素中心线。无结果或无有效选择时清空预览。
        /// </summary>
        /// <param name="sender">相机列表控件。</param>
        /// <param name="e">列表触发的选中项变化事件。</param>
        private void CameraSelectionChanged(object sender, SelectionChangedEventArgs e)
        {
            UpdatePreview();
            BindButton.IsEnabled = !busy && group == null && CameraList.SelectedIndex >= 0;
            LineOnButton.IsEnabled = LineOffButton.IsEnabled = !busy && group != null && CameraList.SelectedIndex >= 0;
        }

        /// <summary>
        /// 按当前相机更新二维图像和同色轮廓。图像与轮廓共用像素大小的布局，经 Viewbox 同比例缩放。
        /// </summary>
        private void UpdatePreview()
        {
            int index = CameraList.SelectedIndex;
            LaserResult result = results != null && index >= 0 && index < results.Length ? results[index] : null;
            PreviewTitle.Text = result == null ? "激光中心线" : $"{cameras[index].Name} 激光中心线";
            PreviewImage.Source = result?.Preview;
            PreviewLines.Data = result?.Contours;
            if (result == null)
                return;

            PreviewCanvas.Width = result.Preview.PixelWidth;
            PreviewCanvas.Height = result.Preview.PixelHeight;
            PreviewLines.Stroke = new SolidColorBrush(CameraColors[index % CameraColors.Length]);
        }

        /// <summary>
        /// 将 Helix 相机视野适应当前融合结果，保留用户当前观察方向。
        /// </summary>
        /// <param name="sender">适应视图按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private void FitClicked(object sender, RoutedEventArgs e)
        {
            CloudView.ZoomExtents();
        }

        /// <summary>
        /// 清空最近一轮的显示结果并释放保留的源图像。须在界面线程调用，且没有后台任务正在借用图像。
        /// </summary>
        private void ClearResults()
        {
            results = null;
            HImage[] images = resultImages;
            resultImages = null;
            if (images != null)
            {
                foreach (HImage image in images)
                    image.Dispose();
            }
            foreach (PointsVisual3D layer in CloudView.Children.OfType<PointsVisual3D>().ToArray())
                CloudView.Children.Remove(layer);
            Legend.Children.Clear();
            UpdatePreview();
        }

        /// <summary>
        /// 释放当前标定参数并清空相机列表和上一轮结果。调用时没有正在连接、采集或重建的任务。
        /// </summary>
        private void ClearSetup()
        {
            ClearResults();
            CameraList.ItemsSource = null;
            foreach (VerificationCamera camera in cameras)
                camera.Dispose();
            cameras = Array.Empty<VerificationCamera>();
            CloudTitle.Text = "融合点云（mm）";
        }

        /// <summary>
        /// 独占运行一次用户操作并统一处理界面状态。失败时显示异常中的具体设备或文件信息，
        /// 并恢复可用操作，便于用户修改配置后重试。
        /// </summary>
        /// <param name="message">操作进行时在状态栏显示的简体中文提示。</param>
        /// <param name="operation">从界面线程发起的异步操作，由它负责切换后台任务并更新成功状态。</param>
        private async Task RunOperation(string message, Func<Task> operation)
        {
            if (busy)
                return;

            busy = true;
            Status.Text = message;
            UpdateControls();
            try
            {
                await operation();
            }
            catch (Exception ex)
            {
                var details = ex is AggregateException aggregate ? aggregate.Flatten().InnerExceptions.Select(error => error.Message) :
                    new[] { ex.Message };
                Status.Text = "操作失败，请查看错误详情。";
                MessageBox.Show(this, string.Join(Environment.NewLine, details.Distinct()), Title, MessageBoxButton.OK, MessageBoxImage.Error);
            }
            finally
            {
                busy = false;
                UpdateControls();
            }
        }

        /// <summary>
        /// 在界面线程按参数、会话和忙碌状态刷新可用控件。连接期间锁定目录与序列号，
        /// 最近一轮重建及其源图像可用时开放保存。
        /// </summary>
        private void UpdateControls()
        {
            SetupControls.IsEnabled = !busy && group == null;
            CameraList.IsEnabled = !busy;
            SerialColumn.IsReadOnly = group != null;
            LaserControls.IsEnabled = !busy;
            IntervalInput.IsEnabled = !busy;
            ConnectButton.IsEnabled = !busy && group == null && cameras.Length != 0;
            BindButton.IsEnabled = !busy && group == null && CameraList.SelectedIndex >= 0;
            ApplyExposureButton.IsEnabled = !busy && group != null;
            LineOnButton.IsEnabled = LineOffButton.IsEnabled = !busy && group != null && CameraList.SelectedIndex >= 0;
            DisconnectButton.IsEnabled = !busy && group != null;
            CaptureButton.IsEnabled = !busy && group != null;
            OfflineButton.IsEnabled = !busy && cameras.Length != 0;
            RefinementButton.IsEnabled = !busy && cameras.Length != 0;
            SaveButton.IsEnabled = !busy && resultImages != null;
            FitButton.IsEnabled = !busy && results != null && results.Any(result => result.Points.Count != 0);
        }

        /// <summary>
        /// 阻止关闭正在使用资源的窗口。若仍有在线相机，先完成整组回收再关闭，
        /// 然后释放标定元组和显示数据。
        /// </summary>
        /// <param name="sender">即将关闭的验证窗口。</param>
        /// <param name="e">窗口关闭事件，可标记取消以等待设备回收。</param>
        private async void WindowClosing(object sender, CancelEventArgs e)
        {
            if (busy)
            {
                e.Cancel = true;
                return;
            }
            if (group != null)
            {
                e.Cancel = true;
                await RunOperation("正在释放相机资源…", DisconnectAsync);
                await Dispatcher.InvokeAsync(Close);
                return;
            }
            ClearSetup();
        }
    }
}
