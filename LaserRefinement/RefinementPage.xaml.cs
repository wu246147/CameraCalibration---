using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using HalconDotNet;
using CalibrationVerification;
using HelixToolkit.Wpf;
using Forms = System.Windows.Forms;

namespace MultiCameraCalibration.LaserRefinement
{
    /// <summary>
    /// 主窗口内的激光微调页。切换页签时保留微调参数、采集会话和采图预览。
    /// 由主窗体在 UI 线程释放。后台操作期间主窗体会阻止切换页签或释放所借用的参数和设备。
    /// </summary>
    public partial class RefinementPage : UserControl, IDisposable
    {
        /// <summary>借用主窗口的二维上下文。没有成功的二维结果时只可加载历史参数。</summary>
        private CalibrationSession currentSession;
        private CalibrationResult currentResult;

        /// <summary>页签离开时，二维结果发生变化。可以安全释放原微调参数时再应用此变化。</summary>
        private bool currentSourceChanged;

        /// <summary>主窗体用于拥有系统对话框，并从同一 UI 线程提供设备绑定、交接及恢复。</summary>
        private Forms.Form dialogOwner;
        private Func<VerificationCamera[], CameraInput[]> readBindings;
        private Func<string> readDescriptor;
        private Action refreshHostControls;
        private Func<Task> releaseMainConnection;
        private Func<Task> restoreMainConnection;

        /// <summary>本窗口持有的微调参数和当前有效的参考相机编号。</summary>
        private VerificationCamera[] cameras = Array.Empty<VerificationCamera>();
        private int referenceId;

        /// <summary>已核对取像窗口的独占采集会话。使用 XML 设置窗口时，释放会话会恢复设备原窗口。</summary>
        private CameraGroup cameraGroup;

        /// <summary>当前批次的摆位及尚未归档的采集组。由界面线程管理，后台操作只借用快照。</summary>
        private readonly ObservableCollection<RefinementGroup> groups = new ObservableCollection<RefinementGroup>();
        private readonly HashSet<RefinementGroup> unsaved = new HashSet<RefinementGroup>();
        private string batchDirectory;

        /// <summary>实时预览的停止信号。下一轮抓图前检查，已发出的软件触发先取完帧。</summary>
        private CancellationTokenSource liveStop;

        /// <summary>主窗体在实时阶段请求关闭。结束预览后直接关闭窗体，跳过成组拍摄。</summary>
        private bool closeAfterLive;

        /// <summary>当前连线已由操作者确认 2D 灯光和激光的 Line1 接线，可执行自动切换。</summary>
        private bool lightingConfirmed;

        /// <summary>最后一组的逐相机预览快照。无对应图像时为空数组，仅在 UI 线程替换。</summary>
        private RefinementFramePreview[] boardPreviews = Array.Empty<RefinementFramePreview>();
        private RefinementFramePreview[] laserPreviews = Array.Empty<RefinementFramePreview>();

        /// <summary>正在接收左键拖动的预览窗口及其起始鼠标坐标、滚动偏移和光标样式，仅在界面线程更新。</summary>
        private ScrollViewer panningPreview;
        private Point panStart;
        private Vector panOffsets;
        private Cursor panCursor;

        /// <summary>最新求解结果。开始新的拟合后清空，防止导出前一批次。</summary>
        private RefinementRun result;

        /// <summary>后台任务正在借用窗口状态时为真。</summary>
        private bool busy;

        /// <summary>后台任务占用本页参数或设备时为真，主窗体需延后切页和关闭。</summary>
        internal bool IsBusy => busy;

        /// <summary>微调页已独占打开相机，主窗口的二维采集暂时不能使用该组设备。</summary>
        internal bool HasConnection => cameraGroup != null;

        /// <summary>为 XAML 和 WinForms 设计器创建可直接显示的控件，仅加载布局和输入默认值。</summary>
        public RefinementPage()
        {
            InitializeComponent();
        }

        /// <summary>主程序在 UI 线程绑定文件选择和设备交接回调，并提示选择统一的标定参数目录。设计时仅加载控件布局。</summary>
        /// <param name="dialogOwner">主窗体，作为浏览目录、采集确认及错误提示的所有者。</param>
        /// <param name="readBindings">根据微调所需相机读取主窗口设备序列号绑定的同步回调。</param>
        /// <param name="readDescriptor">从公共设定读取标定板描述路径的回调，可返回空字符串。</param>
        /// <param name="refreshHostControls">操作开始和结束时刷新公用 WinForms 控件的回调。</param>
        /// <param name="releaseMainConnection">在线微调需占用设备时，异步释放二维页相机组的回调。</param>
        /// <param name="restoreMainConnection">微调完成释放或连接失败时，按需恢复二维页设备的回调。</param>
        internal void InitializeRuntime(Forms.Form dialogOwner,
            Func<VerificationCamera[], CameraInput[]> readBindings, Func<string> readDescriptor, Action refreshHostControls,
            Func<Task> releaseMainConnection, Func<Task> restoreMainConnection)
        {
            this.dialogOwner = dialogOwner;
            this.readBindings = readBindings;
            this.readDescriptor = readDescriptor;
            this.refreshHostControls = refreshHostControls;
            this.releaseMainConnection = releaseMainConnection;
            this.restoreMainConnection = restoreMainConnection;
            CaptureList.ItemsSource = groups;
            StatusText.Text = "请选择标定参数目录并加载微调参数。";
            UpdateControls();
        }

        /// <summary>进入微调页时同步本轮二维结果，已有独立历史批次保留原选择与数据。</summary>
        /// <param name="session">主窗口的二维会话，可为空，只在复制本轮参数时借用。</param>
        /// <param name="calibration">与会话对应的二维标定结果，可为空，只在复制时借用。</param>
        internal void SetCalibrationContext(CalibrationSession session, CalibrationResult calibration)
        {
            bool selectCurrent = currentResult == null && calibration != null && cameras.Length == 0;
            if (CurrentResultOption.IsChecked == true &&
                (!ReferenceEquals(currentSession, session) || !ReferenceEquals(currentResult, calibration)))
                currentSourceChanged = true;
            currentSession = session;
            currentResult = calibration;
            ApplyPendingContext();
            if (selectCurrent)
                CurrentResultOption.IsChecked = true;
            UpdateControls();
        }

        /// <summary>离线且工作列表为空时应用二维源变化，已采集摆位保留原先加载的配套参数。</summary>
        private void ApplyPendingContext()
        {
            if (cameraGroup != null || groups.Count != 0)
                return;
            if (currentSourceChanged)
            {
                currentSourceChanged = false;
                ReleaseParameters();
                ClearReport();
                ClearCapturePreview();
                StatusText.Text = "本轮二维结果已变更，请重新加载微调参数。";
            }
            if (currentResult == null)
                CurrentResultOption.IsChecked = false;
        }

        /// <summary>选择统一的标定参数根目录。每路相机可在同一子目录存放光平面、历史内外参及取像配置。</summary>
        /// <param name="sender">标定参数目录的浏览按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private void BrowseParameters(object sender, RoutedEventArgs e)
        {
            string path = ChooseDirectory(ParameterPath.Text);
            if (path != null)
                ParameterPath.Text = path;
        }

        /// <summary>选择提供历史二维外参及配套内参的批次根目录。</summary>
        /// <param name="sender">历史外参目录的浏览按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private void BrowseExtrinsics(object sender, RoutedEventArgs e)
        {
            string path = ChooseDirectory(ExtrinsicPath.Text);
            if (path != null)
                ExtrinsicPath.Text = path;
        }

        /// <summary>输入发生变化时释放旧参数和结果，避免使用不同批次的内外参或 ROI。</summary>
        /// <param name="sender">参数路径、参考相机或选项控件。</param>
        /// <param name="e">文本或勾选变化事件。</param>
        private void SetupChanged(object sender, RoutedEventArgs e)
        {
            if (LoadButton == null)
                return;
            if (cameras.Length != 0)
            {
                ReleaseParameters();
                ClearReport();
                ClearCapturePreview();
                StatusText.Text = "参数选项已修改，请重新加载。";
            }
            UpdateControls();
        }

        /// <summary>从统一目录装载光平面及历史内外参，也可选用本轮二维结果或单独保存的历史批次。只在明确勾选时读取取像 XML。</summary>
        /// <param name="sender">加载微调参数按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        /// <remarks>从 UI 线程发起。参数文件在后台读取，失败后由页面统一显示相机和文件的诊断。</remarks>
        private async void LoadParameters(object sender, RoutedEventArgs e)
        {
            await Operate("正在加载微调参数…", async () =>
            {
                if (!Directory.Exists(ParameterPath.Text.Trim()))
                    throw new DirectoryNotFoundException("请选择包含 CamN 子目录的标定参数目录。");
                string root = Path.GetFullPath(ParameterPath.Text.Trim());
                string external = ExtrinsicPath.Text.Trim();
                bool useCurrent = CurrentResultOption.IsChecked == true;
                bool readRoi = RoiOption.IsChecked == true;
                int? reference = null;
                if (!useCurrent && ReferenceInput.Text.Trim().Length != 0)
                {
                    if (!int.TryParse(ReferenceInput.Text.Trim(), NumberStyles.None, CultureInfo.InvariantCulture, out int id) || id <= 0)
                        throw new ArgumentException("参考相机 ID 须为正整数。");
                    reference = id;
                }
                var parameters = await Task.Run(() => useCurrent ? LoadCurrentCalibration(root, readRoi) :
                    VerificationCamera.LoadDirectories(root, external, reference, readRoi, true));
                ReleaseParameters();
                ClearReport();
                ClearCapturePreview();
                cameras = parameters.Cameras;
                referenceId = parameters.Reference;
                CaptureCameraPicker.ItemsSource = cameras.Select(camera => camera.Name).ToArray();
                CaptureCameraPicker.SelectedIndex = 0;
                StatusText.Text = readRoi ? "可以导入图像批次。在线连接时将按 Param.xml 设置取像窗口。" :
                    "可以导入图像批次或直接连接相机。连接时核对当前取像是否符合默认窗口。";
            });
        }

        /// <summary>复制本轮二维标定真正采用的固定或优化内参，并配对同编号的光平面文件。</summary>
        /// <param name="root">各 CamN 光平面子目录的绝对父路径。</param>
        /// <param name="readRoi">是否同时读取各路 Param.xml。</param>
        /// <returns>按原二维相机顺序排列的独占参数及参考相机 ID。</returns>
        /// <exception cref="IOException">光平面或 ROI 读取失败，本方法释放已加载的各路参数。</exception>
        private (VerificationCamera[] Cameras, int Reference) LoadCurrentCalibration(string root, bool readRoi)
        {
            var loaded = new List<VerificationCamera>();
            try
            {
                for (int i = 0; i < currentSession.Cameras.Count; i++)
                {
                    CameraInput camera = currentSession.Cameras[i];
                    string directory = Path.Combine(root, "Cam" + camera.Id.ToString(CultureInfo.InvariantCulture));
                    HTuple intrinsics = currentResult.OptimizedIntrinsics?[i] ?? currentSession.BorrowIntrinsics(i);
                    loaded.Add(VerificationCamera.FromCalibration(camera.Id, directory, camera.IntrinsicPath,
                        intrinsics, currentResult.Poses[i], readRoi));
                }
                return (loaded.ToArray(), currentSession.Cameras[0].Id);
            }
            catch
            {
                foreach (VerificationCamera camera in loaded)
                    camera.Dispose();
                throw;
            }
        }

        /// <summary>
        /// 使用主窗口的设备绑定核对取像窗口、列表相机身份并记录原曝光设置。微调页曝光在实际取像前应用。
        /// 断开时还原曝光并交回二维采集设备，连接失败也尝试恢复原来的二维会话。
        /// </summary>
        /// <param name="sender">连接或断开微调相机的按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        /// <remarks>从 UI 线程调用，取像窗口的核对及设置在设备启动采集流前完成。</remarks>
        private async void ToggleConnection(object sender, RoutedEventArgs e)
        {
            if (cameraGroup != null)
            {
                await Operate("正在断开微调相机…", async () =>
                {
                    await DisconnectCameras();
                    StatusText.Text = "已断开微调相机。";
                });
                return;
            }

            await Operate("正在连接微调相机并核对取像窗口…", async () =>
            {
                CameraInput[] bindings = readBindings(cameras);
                if (groups.Count != 0 && !groups[0].Frames.Select(frame => frame.Serial)
                    .SequenceEqual(bindings.Select(camera => camera.Serial), StringComparer.OrdinalIgnoreCase))
                    throw new InvalidOperationException("设备序列号与当前列表不一致。请恢复原设备，或清空列表后开始新的批次。");
                var exposures = bindings.ToDictionary(camera => camera.Id, camera => (float?)null);
                try
                {
                    await releaseMainConnection();
                    cameraGroup = await Task.Run(() => CameraGroup.Connect(bindings, exposures,
                        (i, device) =>
                        {
                            VerificationCamera camera = cameras[i];
                            if (camera.Roi != null)
                                return camera.Roi.Apply(device, camera.Name);
                            CameraRoi.VerifyCalibrationWindow(device, camera.Name, camera.Width, camera.Height);
                            return null;
                        }, preserveExposure: true));
                }
                catch (Exception error)
                {
                    try { await restoreMainConnection(); }
                    catch (Exception recovery) { throw new AggregateException(error, recovery); }
                    throw;
                }
                for (int i = 0; i < cameras.Length; i++)
                    cameras[i].Serial = bindings[i].Serial;
                StatusText.Text = "微调相机已连接。保持相机支架静止，同组两次取像间勿移动标定板。";
            });
        }

        /// <summary>释放微调相机、复位本次灯光确认并恢复临时 ROI 和曝光，然后尝试交还二维相机连接。</summary>
        /// <returns>释放和恢复完成后结束的任务，保留设备关闭或恢复错误。</returns>
        private async Task DisconnectCameras()
        {
            CameraGroup previous = cameraGroup;
            cameraGroup = null;
            lightingConfirmed = false;
            try { await Task.Run(previous.Dispose); }
            catch (Exception error)
            {
                try { await restoreMainConnection(); }
                catch (Exception recovery) { throw new AggregateException(error, recovery); }
                throw;
            }
            await restoreMainConnection();
        }

        /// <summary>打开已有微调批次。验证成功后替换列表，只按需加载选中的图像。</summary>
        /// <param name="sender">打开批次按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void OpenBatchClicked(object sender, RoutedEventArgs e)
        {
            string path = ChooseDirectory(batchDirectory ?? string.Empty, "请选择包含微调摆位的批次目录。");
            if (path != null && ConfirmDiscardUnsaved())
                await Operate("正在打开图像批次…", () => OpenBatchAsync(path));
        }

        /// <summary>后台校验磁盘批次后替换工作列表，保留原文件并定位第一组。</summary>
        /// <param name="path">用户已经选定的批次根目录。</param>
        /// <returns>批次加载并显示首组后完成的任务。</returns>
        private async Task OpenBatchAsync(string path)
        {
            RefinementGroup[] loaded = await Task.Run(() => RefinementFiles.Load(path, cameras));
            ClearGroups();
            foreach (RefinementGroup group in loaded)
                groups.Add(group);
            batchDirectory = path;
            int last = loaded[loaded.Length - 1].Number;
            GroupNumber.Text = (last == int.MaxValue ? last : last + 1).ToString(CultureInfo.InvariantCulture);
            CaptureList.SelectedItem = loaded[0];
            await ShowGroupAsync(loaded[0]);
            StatusText.Text = $"已打开 {loaded.Length} 组。";
        }

        /// <summary>从窗口线程选择目录，允许为拍摄批次或导出结果创建父目录。</summary>
        /// <param name="initial">可为空，已有的初始浏览目录。</param>
        /// <param name="description">对话框显示的用途提示，省略时留空。</param>
        /// <returns>确认选中的目录，取消时为空。</returns>
        private string ChooseDirectory(string initial, string description = "")
        {
            using (var dialog = new Forms.FolderBrowserDialog { SelectedPath = initial, Description = description, ShowNewFolderButton = true })
                return dialog.ShowDialog(dialogOwner) == Forms.DialogResult.OK ? dialog.SelectedPath : null;
        }

        /// <summary>直接拍摄一个摆位并加入内存列表，供后续回看或微调。</summary>
        /// <param name="sender">采集一组按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        /// <remarks>从 UI 线程发起。一次采集期间由设备依次执行 2D 和激光取像，操作者须保持板位静止。</remarks>
        private async void CaptureGroupClicked(object sender, RoutedEventArgs e)
        {
            await Operate("正在处理采集组…", async () =>
            {
                int number = ReadGroupNumber();
                var settings = ReadCaptureSettings();
                if (ConfirmCaptureLighting())
                    await CaptureGroupAsync(number, settings);
            });
        }

        /// <summary>启动仅采圆点板的实时预览，或结束预览后立即采集一个新的 2D 和激光摆位。</summary>
        /// <param name="sender">实时开始或停止按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        /// <remarks>从 UI 线程调用。停止只向原任务发信号，原任务等待当前取帧结束后继续，同一相机组始终串行触发。</remarks>
        private async void ToggleLiveCapture(object sender, RoutedEventArgs e)
        {
            if (liveStop != null)
            {
                liveStop.Cancel();
                StatusText.Text = "正在结束实时预览，随后采集一组新图…";
                UpdateControls();
                return;
            }

            await Operate("正在启动 2D 实时取像…", async () =>
            {
                int number = ReadGroupNumber();
                var settings = ReadCaptureSettings();
                if (!ConfirmCaptureLighting())
                    return;

                using (var stop = new CancellationTokenSource())
                {
                    liveStop = stop;
                    try
                    {
                        UpdateControls();
                        await RunLivePreviewAsync(settings.Board, stop.Token);
                    }
                    finally
                    {
                        liveStop = null;
                        UpdateControls();
                    }
                }
                if (!closeAfterLive)
                    await CaptureGroupAsync(number, settings);
            });
        }

        /// <summary>在关闭主窗体时结束 2D 实时预览，等在途取帧结束后重新发起关闭。</summary>
        /// <remarks>由主窗体在 UI 线程调用。关闭命令不触发激光成组采集。</remarks>
        internal void StopLiveForClose()
        {
            if (liveStop == null)
                return;
            closeAfterLive = true;
            liveStop.Cancel();
            StatusText.Text = "正在结束实时预览并关闭窗口…";
            UpdateControls();
        }

        /// <summary>在开始实时或单次取像前确认本次连线的 Line1 极性和标定板照明。一次连线只确认一次。</summary>
        /// <returns>已确认可以自动切换光源时为真，取消时为假且未操作设备。</returns>
        /// <remarks>由 UI 线程打开模态对话框。确认后两类图由软件自动切换，在停止实时后无需重复确认。</remarks>
        private bool ConfirmCaptureLighting()
        {
            if (!lightingConfirmed)
                lightingConfirmed = Forms.MessageBox.Show(dialogOwner,
                    "软件会在 2D 取像时关闭各路 Line1 激光，在激光阶段逐台切到曝光同步。请确认本机实际接线、极性和板照明已核对，" +
                    "并在每组取像期间固定标定板、相机和机器人。", "激光外参微调", Forms.MessageBoxButtons.OKCancel,
                    Forms.MessageBoxIcon.Information) == Forms.DialogResult.OK;
            if (!lightingConfirmed)
                StatusText.Text = "已取消取像。";
            return lightingConfirmed;
        }

        /// <summary>持续预览圆点板和检测结果。中间帧仅用于显示，停止后直接释放在途帧再开始完整摆位采集。</summary>
        /// <param name="boardExposure">各相机的手动 2D 曝光，单位为微秒，本次实时期间不变。</param>
        /// <param name="stop">由实时停止按钮在 UI 线程置位的令牌，未完成的设备触发仍需取帧。</param>
        /// <returns>已停止实时并释放本轮原图的任务。设备异常时由页内操作入口显示。</returns>
        private async Task RunLivePreviewAsync(IReadOnlyDictionary<int, float?> boardExposure, CancellationToken stop)
        {
            bool prepare = true;
            while (!stop.IsCancellationRequested)
            {
                HImage[] frames = await RunOnCaptureDevicesAsync(group =>
                {
                    if (prepare)
                        group.PrepareRefinementBoard(boardExposure);
                    return group.Capture();
                });
                prepare = false;
                try
                {
                    if (!stop.IsCancellationRequested)
                        await PreviewLiveAsync(frames, stop);
                }
                finally
                {
                    foreach (HImage frame in frames)
                        frame.Dispose();
                }
            }
        }

        /// <summary>采集一个完整摆位，将原图交给列表并显示。采集过程无需磁盘目录。</summary>
        /// <param name="number">已检查且在当前列表中唯一的正整数组号。</param>
        /// <param name="settings">本轮各相机的两套微秒曝光及激光轮询的毫秒间隔。</param>
        /// <returns>新图像组加入列表并显示后结束的任务。</returns>
        /// <remarks>从 UI 线程发起，实时预览帧不转移到列表。若组装当前摆位失败，释放本轮原图。</remarks>
        private async Task CaptureGroupAsync(int number, (IReadOnlyDictionary<int, float?> Board,
            IReadOnlyDictionary<int, float?> Laser, int Interval) settings)
        {
            StatusText.Text = "正在采集本组 2D 图和激光图…";
            var captured = await RunOnCaptureDevicesAsync(group => group.CaptureRefinementPair(settings.Board, settings.Laser, settings.Interval));
            RefinementGroup added;
            try { added = RefinementGroup.FromCapture(number, false, cameras, captured.Board, captured.Laser); }
            catch
            {
                foreach (HImage image in captured.Board.Concat(captured.Laser))
                    image.Dispose();
                throw;
            }
            groups.Add(added);
            unsaved.Add(added);
            ClearReport();
            GroupNumber.Text = (number == int.MaxValue ? number : number + 1).ToString(CultureInfo.InvariantCulture);
            CaptureList.SelectedItem = added;
            CaptureList.ScrollIntoView(added);
            await ShowGroupAsync(added);
            StatusText.Text = $"第 {number} 组已加入列表。换板后可继续采集。";
        }

        /// <summary>选择父目录后把当前列表一次归档为新批次。原图继续保留在列表中供回看。</summary>
        /// <param name="sender">保存整个批次按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void SaveBatchClicked(object sender, RoutedEventArgs e)
        {
            string parent = ChooseDirectory(batchDirectory == null ? string.Empty : Path.GetDirectoryName(batchDirectory),
                "请选择保存整个图像批次的父目录。");
            if (parent != null)
                await Operate("正在保存列表中的图像…", () => SaveBatchAsync(parent));
        }

        /// <summary>后台发布新批次，成功后清除未归档标记，失败时保留当前列表和未保存标记。</summary>
        /// <param name="parent">存在且可写的批次父目录。</param>
        /// <returns>完整批次写入并更新显示状态后的任务。</returns>
        private async Task SaveBatchAsync(string parent)
        {
            RefinementGroup[] snapshot = groups.OrderBy(group => group.Number).ToArray();
            batchDirectory = await Task.Run(() => RefinementFiles.SaveBatch(parent, snapshot));
            unsaved.Clear();
            StatusText.Text = $"已保存 {snapshot.Length} 组到 {batchDirectory}。";
        }

        /// <summary>根据列表选择显示该摆位，串行渲染期间锁定列表，避免原图还被读取就遭到移除。</summary>
        /// <param name="sender">摆位列表控件。</param>
        /// <param name="e">保存了新增和移除选中项的路由事件。</param>
        private async void SelectCaptureGroup(object sender, SelectionChangedEventArgs e)
        {
            if (!busy && CaptureList.SelectedItem is RefinementGroup group)
                await Operate($"正在查看第 {group.Number} 组…", async () =>
                {
                    await ShowGroupAsync(group);
                    StatusText.Text = group.DisplayName;
                });
        }

        /// <summary>按选中组的实际窗口打开两类图像，同向绘制圆点、亮线和拟合使用的板区。</summary>
        /// <param name="group">待查看的有效摆位，后台任务完成前不得释放。</param>
        /// <returns>逐相机预览全部生成并在 UI 发布后的任务。</returns>
        private async Task ShowGroupAsync(RefinementGroup group)
        {
            ClearCapturePreview();
            CapturePreviewStatus.Text = $"正在显示第 {group.Number} 组…";
            string descriptor = readDescriptor();
            (double Sigma, double Low, double High, int Minimum)? settings;
            try { settings = ReadLaserSettings(); }
            catch (ArgumentException) { settings = null; }
            var previews = await Task.Run(() =>
            {
                var boards = new RefinementFramePreview[cameras.Length];
                var lines = new RefinementFramePreview[cameras.Length];
                Point[] whiteRegion = RefinementObservations.ReadWhiteRegion(descriptor);
                for (int c = 0; c < cameras.Length; c++)
                {
                    var frame = group.Frames[c];
                    using (HImage image = group.OpenFrame(c, false))
                        boards[c] = RefinementFramePreview.Board(image, cameras[c], descriptor, frame);
                    using (HImage image = group.OpenFrame(c, true))
                        lines[c] = RefinementFramePreview.Laser(image, cameras[c], frame, boards[c].BoardObservation, whiteRegion, settings);
                }
                return (Boards: boards, Lines: lines);
            });
            boardPreviews = previews.Boards;
            laserPreviews = previews.Lines;
            ResultTabs.SelectedItem = CapturePreviewTab;
            CapturePreviewStatus.Text = group.DisplayName;
            RefreshFramePreview(null, null);
        }

        /// <summary>在后台从本轮原图生成只用于实时显示的圆点预览。</summary>
        /// <param name="board">本轮各路圆点图，与相机参数按索引对应，任务完成前不得释放。</param>
        /// <param name="stop">实时停止令牌。已停止时直接跳过尚未发布的预览。</param>
        /// <returns>预览发布或因停止跳过后完成的任务。单路检测失败时仍显示原图和诊断。</returns>
        private async Task PreviewLiveAsync(HImage[] board, CancellationToken stop)
        {
            string descriptor = readDescriptor();
            var previews = await Task.Run(() =>
            {
                var boards = new RefinementFramePreview[board.Length];
                for (int i = 0; i < boards.Length && !stop.IsCancellationRequested; i++)
                    boards[i] = RefinementFramePreview.Board(board[i], cameras[i], descriptor);
                return boards;
            });
            if (stop.IsCancellationRequested)
                return;
            boardPreviews = previews;
            laserPreviews = Array.Empty<RefinementFramePreview>();
            ResultTabs.SelectedItem = CapturePreviewTab;
            CapturePreviewStatus.Text = "2D 实时取像";
            RefreshFramePreview(null, null);
        }

        /// <summary>按当前选择同步更新同一相机的两类帧，缺失帧时清空对应预览。</summary>
        /// <param name="sender">预览相机选择框，程序主动更新时为空。</param>
        /// <param name="e">相机选择变化事件，程序主动更新时为空。</param>
        private void RefreshFramePreview(object sender, SelectionChangedEventArgs e)
        {
            if (BoardPreview == null || LaserPreview == null)
                return;
            int index = CaptureCameraPicker.SelectedIndex;
            BoardPreview.Content = index >= 0 && index < boardPreviews.Length ? boardPreviews[index] : null;
            LaserPreview.Content = index >= 0 && index < laserPreviews.Length ? laserPreviews[index] : null;
        }

        /// <summary>清除上个参数批次的图像和叠加，避免下一批相机误显示旧照片。</summary>
        private void ClearCapturePreview()
        {
            boardPreviews = Array.Empty<RefinementFramePreview>();
            laserPreviews = Array.Empty<RefinementFramePreview>();
            CapturePreviewStatus.Text = "采图后在这里查看本组图像。";
            RefreshFramePreview(null, null);
        }

        /// <summary>
        /// 将一次设备操作交给后台线程。失败时尝试关闭各路激光并断开设备，清理未完成的触发，保留所有实际错误。
        /// </summary>
        /// <typeparam name="T">后台操作返回的单类帧或完整摆位图像类型，图像的所有权随结果交给调用方。</typeparam>
        /// <param name="operation">借用当前相机组完成取像的同步操作，完成前不得从其他线程访问该设备组。</param>
        /// <returns>设备操作的结果。</returns>
        /// <exception cref="InvalidOperationException">设备操作失败且已清理连线。</exception>
        /// <exception cref="AggregateException">设备操作失败且光源或连接清理也报错。</exception>
        /// <remarks>由已独占相机的页面在 UI 线程串行发起，等待返回后才允许下一次取像。</remarks>
        private async Task<T> RunOnCaptureDevicesAsync<T>(Func<CameraGroup, T> operation)
        {
            CameraGroup current = cameraGroup;
            try
            {
                return await Task.Run(() => operation(current));
            }
            catch (Exception error)
            {
                var recovery = new List<Exception> { error };
                try { await Task.Run(current.TurnOffRefinementLasers); }
                catch (Exception failure) { recovery.Add(failure); }
                try { await DisconnectCameras(); }
                catch (Exception failure) { recovery.Add(failure); }
                if (recovery.Count > 1)
                    throw new AggregateException("取像失败，设备或光源恢复亦发生错误。", recovery);
                throw new InvalidOperationException($"取像失败，已断开微调相机。{error.Message}", error);
            }
        }

        /// <summary>从工作列表移除所选摆位并释放对应图像，切到相邻摆位。磁盘批次原始文件仍可重新打开。</summary>
        /// <param name="sender">移除所选组按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void RemoveGroupClicked(object sender, RoutedEventArgs e)
        {
            if (!(CaptureList.SelectedItem is RefinementGroup group))
                return;
            if (unsaved.Contains(group) && Forms.MessageBox.Show(dialogOwner, $"第 {group.Number} 组包含未保存内容，确定移除？",
                "激光外参微调", Forms.MessageBoxButtons.YesNo, Forms.MessageBoxIcon.Question) != Forms.DialogResult.Yes)
                return;
            await Operate("正在移除摆位…", async () =>
            {
                int index = CaptureList.SelectedIndex;
                groups.Remove(group);
                unsaved.Remove(group);
                group.Dispose();
                ClearReport();
                if (groups.Count == 0)
                    ClearCapturePreview();
                else
                {
                    CaptureList.SelectedIndex = Math.Min(index, groups.Count - 1);
                    await ShowGroupAsync((RefinementGroup)CaptureList.SelectedItem);
                }
                StatusText.Text = $"已从列表移除第 {group.Number} 组。";
            });
        }

        /// <summary>清空当前工作列表，释放其图像，再允许开始一批新的采集或切换参数。</summary>
        /// <param name="sender">清空列表菜单项。</param>
        /// <param name="e">菜单触发的路由事件。</param>
        private void ClearGroupsClicked(object sender, RoutedEventArgs e)
        {
            if (busy || !ConfirmDiscardUnsaved())
                return;
            ClearGroups();
            GroupNumber.Text = "1";
            StatusText.Text = "已清空工作列表。";
            ApplyPendingContext();
            UpdateControls();
        }

        /// <summary>切换列表中所选摆位的拟合或留出用途，使前一次拟合结果失效。</summary>
        /// <param name="sender">切换拟合或留出菜单项。</param>
        /// <param name="e">菜单触发的路由事件。</param>
        private void ToggleGroupUse(object sender, RoutedEventArgs e)
        {
            if (busy || !(CaptureList.SelectedItem is RefinementGroup group))
                return;
            group.SetHoldout(!group.Holdout);
            unsaved.Add(group);
            ClearReport();
            CapturePreviewStatus.Text = group.DisplayName;
            UpdateControls();
        }

        /// <summary>在 UI 线程读取两套曝光和逐台激光取像间隔，并为当前各相机建立本轮配置。</summary>
        /// <returns>每路按相机 ID 索引的 2D 和激光曝光，单位为微秒，以及正整数毫秒间隔。</returns>
        /// <exception cref="ArgumentException">任一曝光不是有限正数，或相机间隔不是正整数。</exception>
        private (IReadOnlyDictionary<int, float?> Board, IReadOnlyDictionary<int, float?> Laser, int Interval) ReadCaptureSettings()
        {
            float board = ReadCaptureExposure(BoardExposureInput.Text, "2D 曝光");
            float laser = ReadCaptureExposure(LaserExposureInput.Text, "激光曝光");
            if (!int.TryParse(IntervalInput.Text, NumberStyles.None, CultureInfo.InvariantCulture, out int interval) || interval <= 0)
                throw new ArgumentException("相机间隔须为正整数，单位为毫秒。");
            return (cameras.ToDictionary(camera => camera.Id, camera => (float?)board),
                cameras.ToDictionary(camera => camera.Id, camera => (float?)laser), interval);
        }

        /// <summary>解析与系统区域无关的曝光输入，只接受设备 SDK 可表示的有限正数。</summary>
        /// <param name="text">用户填写的曝光文本，按小数点格式输入。</param>
        /// <param name="name">发生错误时使用的曝光输入名称。</param>
        /// <returns>正数曝光时间，单位为微秒。具体机型的曝光范围由设备校验。</returns>
        /// <exception cref="ArgumentException">曝光为空、非有限数或小于等于零。</exception>
        private static float ReadCaptureExposure(string text, string name)
        {
            if (!float.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out float value) ||
                !(value > 0) || float.IsInfinity(value))
                throw new ArgumentException($"{name}必须是有效的正数，单位为微秒。");
            return value;
        }

        /// <summary>直接用列表当前保留的摆位拟合，显示留出相对结论、原外参与候选误差和可选点云。</summary>
        /// <param name="sender">拟合并验证按钮。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private async void RunClicked(object sender, RoutedEventArgs e)
        {
            ClearReport();
            await Operate("正在读取配对图像、定位板面并拟合…", async () =>
            {
                string descriptor = readDescriptor();
                if (!File.Exists(descriptor))
                    throw new FileNotFoundException("请选择有效的 HALCON 圆点板描述。", descriptor);
                var settings = ReadLaserSettings();
                RefinementGroup[] snapshot = groups.OrderBy(group => group.Number).ToArray();
                result = await Task.Run(() => RefinementRun.Execute(snapshot, "当前工作列表", descriptor, cameras, referenceId, settings));
                ReportBox.Text = result.Report;
                ResultTabs.SelectedItem = ValidationTab;
                ViewPicker.ItemsSource = result.Views.Select(view => view.Label).ToArray();
                ViewPicker.SelectedIndex = 0;
                StatusText.Text = result.Conclusion;
            });
        }

        /// <summary>读取激光中心线参数，保证尺度、阈值和最短线段满足 HALCON 算子的输入范围。</summary>
        /// <returns>有限正尺度、非负低阈值、正高阈值及至少为二的点数。</returns>
        /// <exception cref="ArgumentException">输入格式、有限性、最小值或阈值顺序无效。</exception>
        private (double Sigma, double Low, double High, int Minimum) ReadLaserSettings()
        {
            if (!double.TryParse(SigmaInput.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double sigma) ||
                !double.TryParse(LowInput.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double low) ||
                !double.TryParse(HighInput.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double high) ||
                !int.TryParse(MinPointsInput.Text, NumberStyles.Integer, CultureInfo.InvariantCulture, out int minimum) ||
                !(sigma > 0 && low >= 0 && high > 0 && low <= high) ||
                double.IsInfinity(sigma) || double.IsInfinity(high) || minimum < 2)
                throw new ArgumentException("σ 和高阈值须为有限正数，低阈值在 0 到高阈值之间，最少点数至少为 2。");
            return (sigma, low, high, minimum);
        }

        /// <summary>检测参数变化时使原报告和候选失效，下一次选择摆位时用新参数重新绘制。</summary>
        /// <param name="sender">激光检测参数输入框。</param>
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
            string parent = ChooseDirectory(batchDirectory ?? string.Empty);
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

        /// <summary>采集前解析工作列表中尚未使用的组号，并确认此批次可以追加实拍图像。</summary>
        /// <returns>可用的正整数摆位组号。</returns>
        /// <exception cref="ArgumentException">组号格式无效、已存在，或当前是合成批次。</exception>
        private int ReadGroupNumber()
        {
            if (!int.TryParse(GroupNumber.Text, NumberStyles.None, CultureInfo.InvariantCulture, out int number) || number <= 0)
                throw new ArgumentException("在线采集组号须为正整数。");
            if (groups.Any(group => group.Number == number))
                throw new ArgumentException($"列表中已有第 {number} 组，请修改组号。");
            if (groups.Any(group => group.Synthetic))
                throw new ArgumentException("当前为合成批次，请清空列表后再采集现场数据。");
            return number;
        }

        /// <summary>由主窗体或列表操作在界面线程调用。存在尚未归档的帧或用途调整时，请操作者确认。</summary>
        /// <returns>无需确认或操作者已同意移除时为真，取消时保留工作列表。</returns>
        internal bool ConfirmDiscardUnsaved()
        {
            return unsaved.Count == 0 || Forms.MessageBox.Show(dialogOwner,
                $"当前有 {unsaved.Count} 组未归档。继续后将移除这些未保存的内容。", "激光外参微调",
                Forms.MessageBoxButtons.YesNo, Forms.MessageBoxIcon.Question) == Forms.DialogResult.Yes;
        }

        /// <summary>清除所有摆位、预览和派生结果。调用前须结束后台读取并处理未保存的内容。</summary>
        private void ClearGroups()
        {
            foreach (RefinementGroup group in groups)
                group.Dispose();
            groups.Clear();
            unsaved.Clear();
            batchDirectory = null;
            ClearCapturePreview();
            ClearReport();
        }

        /// <summary>公用标定板路径改变时撤销旧检测显示和微调结果，保留列表原图供重新检测。</summary>
        internal void SharedDescriptorChanged()
        {
            ClearReport();
            CaptureList.SelectedIndex = -1;
            ClearCapturePreview();
            UpdateControls();
        }

        /// <summary>以指针所在的图像位置为锚点缩放当前画面。回算偏移时允许滚动窗口裁剪到可用范围。</summary>
        /// <param name="sender">包含该图像的滚动控件，其 Tag 引用同一模板内的缩放条。</param>
        /// <param name="e">滚轮方向与相对刻度。</param>
        private void ZoomPreviewOnWheel(object sender, MouseWheelEventArgs e)
        {
            if (sender is ScrollViewer view && view.Tag is Slider zoom &&
                view.Template.FindName("PART_ScrollContentPresenter", view) is ScrollContentPresenter viewport && viewport.IsMouseOver)
            {
                SetPreviewZoom(view, zoom, zoom.Value * Math.Pow(1.2, e.Delta / 120.0), e.GetPosition(viewport));
                e.Handled = true;
            }
        }

        /// <summary>设置预览倍率，并用新旧倍率补偿滚动偏移，使锚点下的内容尽量停留在同一屏幕位置。</summary>
        /// <param name="view">使用像素偏移的图像滚动容器。</param>
        /// <param name="zoom">同时控制图像与检测叠加的缩放条。</param>
        /// <param name="value">期望倍率，实际值限制在缩放条范围内。</param>
        /// <param name="anchor">相对图像滚动视口的指针位置，单位为 WPF 布局像素。</param>
        private static void SetPreviewZoom(ScrollViewer view, Slider zoom, double value, Point anchor)
        {
            double original = zoom.Value;
            double updated = Math.Max(zoom.Minimum, Math.Min(zoom.Maximum, value));
            if (updated == original)
                return;

            double factor = updated / original;
            double x = (view.HorizontalOffset + anchor.X) * factor - anchor.X;
            double y = (view.VerticalOffset + anchor.Y) * factor - anchor.Y;
            zoom.Value = updated;
            view.UpdateLayout();
            view.ScrollToHorizontalOffset(x);
            view.ScrollToVerticalOffset(y);
        }

        /// <summary>在可滚动的图像区域内按下左键时建立拖动起点，滚动条仍由 WPF 自行处理。</summary>
        /// <param name="sender">对应圆点图或激光图的滚动容器。</param>
        /// <param name="e">左键按下事件，用于取得起始指针位置。</param>
        private void BeginPreviewPan(object sender, MouseButtonEventArgs e)
        {
            if (!(sender is ScrollViewer view) || (view.ScrollableWidth <= 0 && view.ScrollableHeight <= 0) ||
                !(view.Template.FindName("PART_ScrollContentPresenter", view) is ScrollContentPresenter viewport) || !viewport.IsMouseOver ||
                !view.CaptureMouse())
                return;

            panningPreview = view;
            panStart = e.GetPosition(view);
            panOffsets = new Vector(view.HorizontalOffset, view.VerticalOffset);
            panCursor = view.Cursor;
            view.SetCurrentValue(CursorProperty, Cursors.ScrollAll);
            e.Handled = true;
        }

        /// <summary>拖动进行中用光标位移平移图像，同时保持叠加层与灰度帧对齐。</summary>
        /// <param name="sender">接收鼠标拖动的预览滚动容器。</param>
        /// <param name="e">鼠标新位置及左键状态。</param>
        private void MovePreviewPan(object sender, MouseEventArgs e)
        {
            if (panningPreview == null || !ReferenceEquals(sender, panningPreview))
                return;
            if (e.LeftButton != MouseButtonState.Pressed)
            {
                panningPreview.ReleaseMouseCapture();
                return;
            }
            Vector delta = e.GetPosition(panningPreview) - panStart;
            panningPreview.ScrollToHorizontalOffset(panOffsets.X - delta.X);
            panningPreview.ScrollToVerticalOffset(panOffsets.Y - delta.Y);
            e.Handled = true;
        }

        /// <summary>左键松开时结束当前预览的平移并释放鼠标捕获。</summary>
        /// <param name="sender">接收当前拖动的预览滚动容器。</param>
        /// <param name="e">左键松开事件。</param>
        private void EndPreviewPan(object sender, MouseButtonEventArgs e)
        {
            if (panningPreview != null && ReferenceEquals(sender, panningPreview))
            {
                panningPreview.ReleaseMouseCapture();
                e.Handled = true;
            }
        }

        /// <summary>鼠标捕获释放或被其他控件夺走时，清除拖动状态并还原光标。</summary>
        /// <param name="sender">失去鼠标捕获的预览滚动容器。</param>
        /// <param name="e">失去捕获的鼠标事件。</param>
        private void ReleasePreviewPan(object sender, MouseEventArgs e)
        {
            if (panningPreview != null && ReferenceEquals(sender, panningPreview) && !panningPreview.IsMouseCaptured)
            {
                panningPreview.SetCurrentValue(CursorProperty, panCursor);
                panningPreview = null;
            }
        }

        /// <summary>将当前图像恢复到适应窗口大小，其余图像的缩放保持独立。</summary>
        /// <param name="sender">适应窗口按钮，其 Tag 引用同一模板内的缩放条。</param>
        /// <param name="e">按钮触发的路由事件。</param>
        private void ResetImageZoom(object sender, RoutedEventArgs e)
        {
            if (sender is FrameworkElement button && button.Tag is Slider zoom)
                zoom.Value = 1;
        }

        /// <summary>串行执行页内操作，记录忙碌状态、显示错误并恢复控件。实时阶段收到关闭请求时，在设备空闲后再次关闭主窗体。</summary>
        /// <param name="message">操作刚开始时显示的中文状态。</param>
        /// <param name="operation">从 WPF 线程启动并在必要时切换到后台的操作。</param>
        private async Task Operate(string message, Func<Task> operation)
        {
            busy = true;
            StatusText.Text = message;
            UpdateControls();
            refreshHostControls?.Invoke();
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
                Forms.MessageBox.Show(dialogOwner, details, "激光外参微调", Forms.MessageBoxButtons.OK, Forms.MessageBoxIcon.Error);
            }
            finally
            {
                busy = false;
                ApplyPendingContext();
                UpdateControls();
                refreshHostControls?.Invoke();
                if (closeAfterLive)
                {
                    closeAfterLive = false;
                    dialogOwner.BeginInvoke(new Action(dialogOwner.Close));
                }
            }
        }

        /// <summary>根据连接、实时和列表状态更新控件。后台任务期间保持原图和参数有效。</summary>
        private void UpdateControls()
        {
            bool useCurrent = CurrentResultOption.IsChecked == true;
            bool connected = cameraGroup != null;
            SetupPanel.IsEnabled = !busy && !connected && groups.Count == 0;
            CaptureOptions.IsEnabled = ExposurePanel.IsEnabled = !busy;
            FitPanel.IsEnabled = !busy;
            CurrentResultOption.IsEnabled = currentResult != null;
            SeparateExtrinsics.IsEnabled = ReferenceInput.IsEnabled = !useCurrent;
            bool useSeparate = !useCurrent && !string.IsNullOrWhiteSpace(ExtrinsicPath.Text);
            SeparateExtrinsics.Header = useSeparate ? "已指定独立外参目录" : "历史外参另存时指定目录";
            ConnectButton.Content = connected ? "断开微调相机" : "连接微调相机";
            ConnectButton.IsEnabled = !busy && (connected || cameras.Length != 0);
            CaptureGroupButton.IsEnabled = !busy && connected;
            LiveButton.Content = liveStop == null ? "2D 实时取像" : liveStop.IsCancellationRequested ? "正在停止…" : "停止实时并采集一组";
            LiveButton.IsEnabled = liveStop != null ? !liveStop.IsCancellationRequested : !busy && connected;
            CaptureList.IsEnabled = !busy;
            OpenBatchButton.IsEnabled = !busy && cameras.Length != 0;
            SaveBatchButton.IsEnabled = !busy && groups.Count != 0;
            RemoveGroupButton.IsEnabled = !busy && CaptureList.SelectedItem is RefinementGroup;
            FitButton.IsEnabled = groups.Count(group => !group.Holdout) >= 4;
            CaptureCameraPicker.IsEnabled = cameras.Length != 0;
            ExportButton.IsEnabled = result?.HoldoutCount >= 2;
            GroupSummary.Text = $"{groups.Count(group => !group.Holdout)} 组拟合，{groups.Count(group => group.Holdout)} 组留出" +
                (unsaved.Count == 0 ? string.Empty : $" · {unsaved.Count} 组待保存");
            SetupText.Text = (cameras.Length == 0 ? string.Empty : $"参考相机 Cam{referenceId}，已加载 {cameras.Length} 路。") +
                "微调需要至少 4 个拟合摆位，导出另需 2 个独立留出摆位。";
        }

        /// <summary>释放本页拥有的相机参数，并清空相机选择。后台任务结束后才能调用。</summary>
        private void ReleaseParameters()
        {
            foreach (VerificationCamera camera in cameras)
                camera.Dispose();
            cameras = Array.Empty<VerificationCamera>();
            CaptureCameraPicker.ItemsSource = null;
        }

        /// <summary>主窗体关闭时释放设备、工作列表和微调参数，还原设备曝光与临时 ROI。调用前须结束后台任务。</summary>
        /// <exception cref="AggregateException">相机组报告关闭设备或恢复 ROI 失败，其他页面资源仍会被释放。</exception>
        public void Dispose()
        {
            CameraGroup previous = cameraGroup;
            cameraGroup = null;
            try
            {
                previous?.Dispose();
            }
            finally
            {
                ClearGroups();
                ReleaseParameters();
            }
        }
    }
}
