using System;
using System.ComponentModel;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using HalconDotNet;
using HelixToolkit.Wpf;
using Microsoft.Win32;
using Forms = System.Windows.Forms;

namespace CalibrationVerification
{
    /// <summary>
    /// 负责微调数据导入、分阶段在线采集、留出对比及候选导出。模态窗口借用主窗口的相机参数，
    /// 自行释放等待配对的采集帧。WPF 线程维护状态，后台任务串行执行且未完成时阻止关闭。
    /// </summary>
    public partial class RefinementWindow : Window
    {
        /// <summary>主窗口在模态会话内保持有效的固定输入。</summary>
        private readonly VerificationCamera[] cameras;
        private readonly int referenceId;
        private readonly (double Sigma, double Low, double High, int Minimum) settings;

        /// <summary>查询在线可用性及发起整相机组采集的回调，均从 WPF 线程调用。</summary>
        private readonly Func<bool> canCapture;
        private readonly Func<bool, Task<HImage[]>> capture;

        /// <summary>等待同一摆位激光帧的圆点板图，由本窗口持有。</summary>
        private HImage[] pendingBoard;

        /// <summary>最新求解结果。开始新的拟合后清空，防止导出前一批次。</summary>
        private RefinementRun result;

        /// <summary>后台任务正在借用窗口状态时为真。</summary>
        private bool busy;

        /// <summary>初始化微调对话框，显示参考相机并根据已连接且读回过的 ROI 开放在线操作。</summary>
        /// <param name="cameras">借用主窗口的参数，直到本窗口关闭均须保持有效。</param>
        /// <param name="referenceId">实际参考相机编号。</param>
        /// <param name="settings">从主窗口校验过的激光提取参数。</param>
        /// <param name="canCapture">查询是否存在可用的已验证在线会话。</param>
        /// <param name="capture">取得板图或激光图的一整轮异步操作，向本窗口转移图像所有权。</param>
        internal RefinementWindow(VerificationCamera[] cameras, int referenceId,
            (double Sigma, double Low, double High, int Minimum) settings, Func<bool> canCapture, Func<bool, Task<HImage[]>> capture)
        {
            this.cameras = cameras;
            this.referenceId = referenceId;
            this.settings = settings;
            this.canCapture = canCapture;
            this.capture = capture;
            InitializeComponent();
            SetupText.Text = $"参考相机 Cam{referenceId} · 已加载 {cameras.Length} 路 · 至少 4 个拟合摆位，导出另需 2 个独立留出摆位";
            StatusText.Text = canCapture() ? "支架和机器人保持静止。同组两次取像间不可移动板。" :
                "可以离线导入。在线采集需勾选读取 Param.xml ROI 并连接全部相机。";
            UpdateControls();
        }

        /// <summary>选择微调数据批次目录，保留选定路径以供后续拟合或在线保存。</summary>
        /// <param name="sender">批次浏览按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private void BrowseBatch(object sender, RoutedEventArgs e)
        {
            string path = ChooseDirectory(BatchPath.Text);
            if (path != null)
                BatchPath.Text = path;
        }

        /// <summary>选择本批次共用的 HALCON 圆点板描述文件。</summary>
        /// <param name="sender">描述文件浏览按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private void BrowseDescriptor(object sender, RoutedEventArgs e)
        {
            var dialog = new OpenFileDialog { Filter = "HALCON 标定板描述|*.descr;*.cpd|所有文件|*.*" };
            if (dialog.ShowDialog(this) == true)
                DescriptorPath.Text = dialog.FileName;
        }

        /// <summary>从窗口线程选择目录，允许为拍摄批次或导出结果创建父目录。</summary>
        /// <param name="initial">可为空，已有的初始浏览目录。</param>
        /// <returns>确认选中的目录，取消时为空。</returns>
        private static string ChooseDirectory(string initial)
        {
            using (var dialog = new Forms.FolderBrowserDialog { SelectedPath = initial, ShowNewFolderButton = true })
                return dialog.ShowDialog() == Forms.DialogResult.OK ? dialog.SelectedPath : null;
        }

        /// <summary>确认全部激光已被物理禁用后普通取像，保留圆点图以便在同一摆位内配对。</summary>
        /// <param name="sender">采集圆点图按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void CaptureBoard(object sender, RoutedEventArgs e)
        {
            await Operate("等待圆点图采集…", async () =>
            {
                ReadGroupNumber();
                if (MessageBox.Show(this, "请物理禁用所有激光（例如使用外部使能开关），并确认软件触发曝光时激光也不会出光。" +
                    "相机支架和机器人须保持静止。确认后采集圆点板图。", Title, MessageBoxButton.OKCancel,
                    MessageBoxImage.Information) != MessageBoxResult.OK)
                {
                    StatusText.Text = "已取消圆点图采集。";
                    return;
                }
                pendingBoard = await capture(false);
                StatusText.Text = "已采集圆点图。保持标定板不动，恢复激光外部使能，再采集激光图。";
            });
        }

        /// <summary>保持本组板不动，确认恢复光源外部使能后逐路取像并原子发布全部帧。</summary>
        /// <param name="sender">激光采集和保存按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void CaptureLaser(object sender, RoutedEventArgs e)
        {
            await Operate("等待逐台激光取像…", async () =>
            {
                if (MessageBox.Show(this, "请确认同组标定板未移动，已恢复激光外部使能，且各路光源由各自 Line1 曝光同步触发。" +
                    "确认后依次采集全部激光图。", Title, MessageBoxButton.OKCancel,
                    MessageBoxImage.Information) != MessageBoxResult.OK)
                {
                    StatusText.Text = "已取消激光图采集，已拍圆点图仍待配对。";
                    return;
                }
                HImage[] laser = null;
                try
                {
                    string root = ReadBatch();
                    int number = ReadGroupNumber();
                    bool held = HoldoutOption.IsChecked == true;
                    laser = await capture(true);
                    string path = await Task.Run(() => RefinementFiles.SaveGroup(root, number, held, cameras, pendingBoard, laser));
                    DropPending();
                    ClearReport();
                    GroupNumber.Text = (number == int.MaxValue ? number : number + 1).ToString(CultureInfo.InvariantCulture);
                    StatusText.Text = $"已保存 {path}。可以手动换板开始下一组。";
                }
                catch
                {
                    DropPending();
                    throw;
                }
                finally
                {
                    if (laser != null)
                        foreach (HImage frame in laser)
                            frame.Dispose();
                }
            });
        }

        /// <summary>取消未配对的在线摆位并释放已拍圆点帧，方便移动板或重拍。</summary>
        /// <param name="sender">丢弃待配对圆点图按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private void DiscardBoard(object sender, RoutedEventArgs e)
        {
            DropPending();
            StatusText.Text = "已清除待配对圆点图。请在激光外部使能状态符合下一操作要求时继续。";
            UpdateControls();
        }

        /// <summary>在后台处理选定的离线批次，显示同批原外参与候选的误差和可选留出点云。</summary>
        /// <param name="sender">拟合并验证按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void RunClicked(object sender, RoutedEventArgs e)
        {
            ClearReport();
            await Operate("正在读取配对图像、定位板面并拟合…", async () =>
            {
                string root = ReadBatch();
                string descriptor = Path.GetFullPath(DescriptorPath.Text.Trim());
                if (!File.Exists(descriptor))
                    throw new FileNotFoundException("请选择有效的 HALCON 圆点板描述。", descriptor);
                result = await Task.Run(() => RefinementRun.Execute(root, descriptor, cameras, referenceId, settings));
                ReportBox.Text = result.Report;
                ViewPicker.ItemsSource = result.Views.Select(view => view.Label).ToArray();
                ViewPicker.SelectedIndex = 0;
                StatusText.Text = result.HoldoutCount >= 2 ? "拟合与独立留出比较已完成。" : "独立留出不足两组，候选导出不可用。";
            });
        }

        /// <summary>输入路径改变时使原报告和候选失效，避免把旧计算导出为当前批次。</summary>
        /// <param name="sender">批次或板描述路径输入框。</param>
        /// <param name="e">文本变化的路由事件。</param>
        private void InputChanged(object sender, RoutedEventArgs e)
        {
            if (result == null)
                return;
            ClearReport();
            UpdateControls();
            StatusText.Text = "输入已修改，请重新拟合并验证。";
        }

        /// <summary>移除已缓存的报告和点云，并使结果失效。</summary>
        private void ClearReport()
        {
            result = null;
            ViewPicker.ItemsSource = null;
            ReportBox.Clear();
            Cloud.Children.Clear();
        }

        /// <summary>让用户选择新目录的父目录，在后台导出同一结果的候选、原外参及验证报告。</summary>
        /// <param name="sender">导出候选按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void ExportClicked(object sender, RoutedEventArgs e)
        {
            string parent = ChooseDirectory(BatchPath.Text);
            if (parent == null)
                return;
            await Operate("正在导出候选与验证报告…", async () =>
            {
                string path = await Task.Run(() => result.Export(parent, cameras, referenceId));
                StatusText.Text = $"候选已保存到 {path}。";
            });
        }

        /// <summary>根据当前选择叠加同一批样本的原外参和候选结果，并描出独立圆点板区。</summary>
        /// <param name="sender">留出摆位选择框或显示复选框。</param>
        /// <param name="e">选择或显示设置变化的路由事件。</param>
        private void RefreshCloud(object sender, RoutedEventArgs e)
        {
            Cloud.Children.Clear();
            if (result == null || ViewPicker.SelectedIndex < 0)
                return;
            var view = result.Views[ViewPicker.SelectedIndex];
            if (BeforeOption.IsChecked == true)
                Cloud.Children.Add(new PointsVisual3D { Color = Colors.Orange, Size = 4, Points = DisplayPoints(view.Sample, view.Before) });
            if (AfterOption.IsChecked == true)
                Cloud.Children.Add(new PointsVisual3D { Color = Colors.DeepSkyBlue, Size = 3, Points = DisplayPoints(view.Sample, view.After) });
            var edges = new Point3DCollection();
            for (int i = 0; i < view.Outline.Length; i++)
            {
                edges.Add((Point3D)((Vector3D)view.Outline[i] * 1000));
                edges.Add((Point3D)((Vector3D)view.Outline[(i + 1) % view.Outline.Length] * 1000));
            }
            Cloud.Children.Add(new LinesVisual3D { Color = Colors.White, Thickness = 1.5, Points = edges });
            if (sender == ViewPicker)
                Cloud.ZoomExtents();
        }

        /// <summary>将共享点样本按选定外参变换到参考系，按毫米生成 Helix 显示集合。</summary>
        /// <param name="sample">保留本机坐标的留出激光样本。</param>
        /// <param name="matrix">原外参或候选外参，本机到参考相机，平移为米。</param>
        /// <returns>参考相机坐标中的毫米点。</returns>
        private static Point3DCollection DisplayPoints(PlaneSample sample, Matrix3D matrix) =>
            new Point3DCollection(sample.Points.Select(point => (Point3D)((Vector3D)matrix.Transform(point) * 1000)));

        /// <summary>读取当前批次目录的绝对路径并确认存在。</summary>
        /// <returns>已存在的批次父目录。</returns>
        /// <exception cref="DirectoryNotFoundException">批次目录为空或不存在。</exception>
        private string ReadBatch()
        {
            if (!Directory.Exists(BatchPath.Text.Trim()))
                throw new DirectoryNotFoundException("请选择已存在的微调图像批次目录。");
            return Path.GetFullPath(BatchPath.Text.Trim());
        }

        /// <summary>读取在线保存组号，同时核对待写入的图像批次路径。</summary>
        /// <returns>正整数摆位组号。</returns>
        /// <exception cref="ArgumentException">在线组号无效。</exception>
        private int ReadGroupNumber()
        {
            ReadBatch();
            if (!int.TryParse(GroupNumber.Text, NumberStyles.None, CultureInfo.InvariantCulture, out int number) || number <= 0)
                throw new ArgumentException("在线采集组号须为正整数。");
            return number;
        }

        /// <summary>断开对本组圆点帧的引用并释放 HALCON 图像，允许重复调用。</summary>
        private void DropPending()
        {
            HImage[] previous = pendingBoard;
            pendingBoard = null;
            if (previous != null)
                foreach (HImage frame in previous)
                    frame.Dispose();
        }

        /// <summary>串行执行窗口操作，统一显示诊断并根据会话状态恢复控件。</summary>
        /// <param name="message">操作刚开始时显示的中文状态。</param>
        /// <param name="operation">从 WPF 线程启动并在必要时切换到后台的操作。</param>
        private async Task Operate(string message, Func<Task> operation)
        {
            busy = true;
            StatusText.Text = message;
            UpdateControls();
            try
            {
                await operation();
            }
            catch (Exception error)
            {
                StatusText.Text = "操作失败。";
                string details = error is AggregateException aggregate
                    ? string.Join(Environment.NewLine, aggregate.Flatten().InnerExceptions.Select(item => item.Message))
                    : error.Message;
                MessageBox.Show(this, details, Title, MessageBoxButton.OK, MessageBoxImage.Error);
            }
            finally
            {
                busy = false;
                UpdateControls();
            }
        }

        /// <summary>根据在线、忙碌和待配对状态刷新控件，确保同一组的身份和批次在两阶段一致。</summary>
        private void UpdateControls()
        {
            InputPanel.IsEnabled = !busy;
            BatchPath.IsReadOnly = pendingBoard != null;
            BatchButton.IsEnabled = pendingBoard == null;
            GroupNumber.IsEnabled = HoldoutOption.IsEnabled = pendingBoard == null;
            BoardButton.IsEnabled = canCapture() && pendingBoard == null;
            LaserButton.IsEnabled = canCapture() && pendingBoard != null;
            DiscardButton.IsEnabled = pendingBoard != null;
            FitButton.IsEnabled = pendingBoard == null;
            ExportButton.IsEnabled = pendingBoard == null && result?.HoldoutCount >= 2;
        }

        /// <summary>在后台任务结束后才允许关闭，并释放尚未配对的圆点图。</summary>
        /// <param name="sender">正在关闭的微调窗口。</param>
        /// <param name="e">可用于取消关闭的事件参数。</param>
        private void WindowClosing(object sender, CancelEventArgs e)
        {
            e.Cancel = busy;
            if (!busy)
                DropPending();
        }
    }
}
