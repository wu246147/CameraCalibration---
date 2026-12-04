using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Runtime.InteropServices;
using System.Threading;
using System.Threading.Tasks;
using BaslerCamera;
using HalconDotNet;

namespace MultiCameraCalibration
{
    /// <summary>
    /// 保存 MVS 枚举得到的一台 GigE 或 USB3 设备。描述信息已复制到托管对象，
    /// 可按序列号选中设备后创建设备句柄。枚举结果本身不持有打开的相机。
    /// </summary>
    internal sealed class CameraDevice
    {
        /// <summary>设备报告的序列号，用于连接时匹配用户设定的相机 ID。</summary>
        public readonly string Serial;

        /// <summary>设备报告的制造商，用于识别迈德威视的触发参数差异。</summary>
        public readonly string Manufacturer;

        /// <summary>MVS 创建设备句柄时使用的描述结构。</summary>
        public readonly MvCamera.MV_CC_DEVICE_INFO NativeInfo;

        /// <summary>界面设备列表使用的序列号、制造商和型号。</summary>
        public string DisplayName { get; }

        /// <summary>
        /// 保存枚举后的设备身份信息，并生成设备列表使用的显示名称。
        /// </summary>
        /// <param name="serial">厂家报告的非空序列号。</param>
        /// <param name="manufacturer">设备报告的制造商，迈德威视通常为 ChinaVision。</param>
        /// <param name="model">设备报告的型号，用于界面区分设备。</param>
        /// <param name="nativeInfo">从 MVS 枚举结果复制的设备描述。</param>
        internal CameraDevice(string serial, string manufacturer, string model, MvCamera.MV_CC_DEVICE_INFO nativeInfo)
        {
            Serial = serial;
            Manufacturer = manufacturer ?? string.Empty;
            NativeInfo = nativeInfo;
            DisplayName = $"{serial}  {manufacturer} {model}";
        }
    }

    /// <summary>
    /// 管理同一标定任务中的全部实体相机。复用光平面项目的 MVS 封装，
    /// 每台相机使用独立句柄，并按 HALCON 配置索引保存。调用方要在后台串行发起连接、曝光修改、
    /// 取像和关闭，组内才会为不同设备并行执行 SDK 调用。
    /// </summary>
    internal sealed class CameraGroup : IDisposable
    {
        /// <summary>从软件触发到取到图像的最大等待时间，单位为毫秒。</summary>
        private const int FrameTimeoutMs = 5000;

        /// <summary>同一配置索引下的用户 ID，用于定位 SDK 错误。</summary>
        private readonly IReadOnlyList<CameraInput> cameras;

        /// <summary>各相机的独立 MVS 封装实例，未创建设备时也可持有此对象。</summary>
        private readonly MvCamera[] handles;

        /// <summary>对应句柄已经创建，关闭时必须调用 DestroyDevice。</summary>
        private readonly bool[] created;

        /// <summary>对应设备已经打开，关闭时必须调用 CloseDevice。</summary>
        private readonly bool[] opened;

        /// <summary>对应设备已经启动采集，关闭时须先停止采集。</summary>
        private readonly bool[] streaming;

        /// <summary>每台相机的 Line1 控制器。只在显式请求控制光源时访问设备输出参数。</summary>
        private readonly CameraLine1[] line1Outputs;

        /// <summary>各相机的可选成像参数恢复操作，在停止采集后、关闭设备前执行。</summary>
        private readonly Action[] restoreImaging;

        /// <summary>微调连线时记录的原曝光恢复操作，在停止采集后、关闭设备前执行。</summary>
        private readonly Action[] restoreExposure;

        /// <summary>
        /// 为固定相机列表建立句柄和生命周期状态，不在构造时访问设备。
        /// </summary>
        /// <param name="cameras">按相机 ID 升序排列的配置，列表在相机组释放前保持有效。</param>
        private CameraGroup(IReadOnlyList<CameraInput> cameras)
        {
            this.cameras = cameras;
            handles = new MvCamera[cameras.Count];
            created = new bool[cameras.Count];
            opened = new bool[cameras.Count];
            streaming = new bool[cameras.Count];
            line1Outputs = new CameraLine1[cameras.Count];
            restoreImaging = new Action[cameras.Count];
            restoreExposure = new Action[cameras.Count];
        }

        /// <summary>
        /// 枚举 MVS 可见的 GigE Vision 和 USB3 Vision 设备，复制原生描述并解析厂家、型号和序列号。
        /// 枚举时不得另行调用 MVS 枚举，以免驱动重用设备列表。
        /// </summary>
        /// <returns>按序列号排序的设备列表，无设备时返回空数组。</returns>
        public static CameraDevice[] Discover()
        {
            var list = new MvCamera.MV_CC_DEVICE_INFO_LIST();
            int status = MvCamera.MV_CC_EnumDevices_NET(MvCamera.MV_GIGE_DEVICE | MvCamera.MV_USB_DEVICE, ref list);
            if (status != MvCamera.MV_OK)
                throw new InvalidOperationException($"搜索相机失败，MVS 错误码 0x{status:X8}。");

            var devices = new List<CameraDevice>();
            for (int i = 0; i < list.nDeviceNum; i++)
            {
                var native = Marshal.PtrToStructure<MvCamera.MV_CC_DEVICE_INFO>(list.pDeviceInfo[i]);
                bool isGigE = native.nTLayerType == MvCamera.MV_GIGE_DEVICE;
                byte[] bytes = isGigE ? native.SpecialInfo.stGigEInfo : native.SpecialInfo.stUsb3VInfo;
                var pin = GCHandle.Alloc(bytes, GCHandleType.Pinned);
                try
                {
                    IntPtr address = pin.AddrOfPinnedObject();
                    if (isGigE)
                    {
                        var info = Marshal.PtrToStructure<MvCamera.MV_GIGE_DEVICE_INFO>(address);
                        devices.Add(new CameraDevice(info.chSerialNumber, info.chManufacturerName, info.chModelName, native));
                    }
                    else
                    {
                        var info = Marshal.PtrToStructure<MvCamera.MV_USB3_DEVICE_INFO>(address);
                        devices.Add(new CameraDevice(info.chSerialNumber, info.chManufacturerName, info.chModelName, native));
                    }
                }
                finally
                {
                    pin.Free();
                }
            }
            return devices.Where(device => !string.IsNullOrWhiteSpace(device.Serial))
                .OrderBy(device => device.Serial, StringComparer.OrdinalIgnoreCase).ToArray();
        }

        /// <summary>
        /// 先按硬件序列号绑定所有相机，再并行打开、设置软件触发及曝光、启动采集。
        /// 任一台出错时，等待其他设备操作结束并回收整个相机组，避免形成部分在线的会话。
        /// </summary>
        /// <param name="cameras">固定标定配置，要求每台相机有唯一的非空硬件序列号。</param>
        /// <param name="exposures">按用户相机 ID 索引的曝光时间，单位为微秒，空值沿用设备设置。</param>
        /// <returns>完整在线的相机组，由调用方负责关闭。</returns>
        public static CameraGroup Connect(IReadOnlyList<CameraInput> cameras, IReadOnlyDictionary<int, float?> exposures)
        {
            return Connect(cameras, exposures, null);
        }

        /// <summary>
        /// 按序列号并行连接整组相机，可在启动采集前应用临时成像设置。
        /// 连接任一步失败时等待其他相机完成初始化，再统一恢复成像设置并回收设备。
        /// </summary>
        /// <param name="cameras">固定标定配置，各相机具有唯一的非空设备序列号。</param>
        /// <param name="exposures">按相机 ID 索引的曝光时间，单位为微秒，空值沿用设备设置。</param>
        /// <param name="configureImaging">可为空。接收组内索引和已打开的设备，可返回关闭前的恢复操作。
        /// 不同设备的回调可以并行执行。回调借用设备，不得启动或关闭设备，抛出异常前须尝试恢复已修改的参数。</param>
        /// <param name="preserveExposure">为真时记录各设备的原曝光设置，并在关闭前恢复，供交替曝光采集使用。</param>
        /// <returns>完整在线的相机组，由调用方负责关闭。</returns>
        /// <exception cref="InvalidOperationException">无法按序列号绑定设备。</exception>
        /// <exception cref="AggregateException">设备初始化或回收失败，包含每台设备的具体错误。</exception>
        public static CameraGroup Connect(IReadOnlyList<CameraInput> cameras, IReadOnlyDictionary<int, float?> exposures,
            Func<int, MvCamera, Action> configureImaging, bool preserveExposure = false)
        {
            if (cameras.Any(camera => camera.Serial.Length == 0))
                throw new InvalidOperationException("连接前请为每个相机 ID 填写设备序列号。");

            CameraDevice[] discovered = Discover();
            var selected = new CameraDevice[cameras.Count];
            for (int i = 0; i < cameras.Count; i++)
            {
                CameraInput camera = cameras[i];
                CameraDevice[] matches = discovered.Where(device =>
                    string.Equals(device.Serial, camera.Serial, StringComparison.OrdinalIgnoreCase)).ToArray();
                if (matches.Length != 1)
                    throw new InvalidOperationException($"相机 {camera.Id} 未能唯一匹配序列号 {camera.Serial}，匹配到 {matches.Length} 台设备。");
                selected[i] = matches[0];
            }

            var group = new CameraGroup(cameras);
            try
            {
                Parallel.For(0, cameras.Count, index => group.Open(index, selected[index], exposures[cameras[index].Id], configureImaging, preserveExposure));
                return group;
            }
            catch (Exception error)
            {
                try
                {
                    group.Dispose();
                }
                catch (AggregateException releaseError)
                {
                    throw new AggregateException(error, releaseError);
                }
                throw;
            }
        }

        /// <summary>
        /// 并行设置当前已连接相机的手动曝光。每台相机独立生效，失败时异常包含相机 ID 和 SDK 错误码，
        /// 已成功设置的相机保留新曝光，可修正失败项后重试。
        /// </summary>
        /// <param name="exposures">以相机 ID 索引的曝光时间，单位为微秒，空值跳过该设备。</param>
        public void ApplyExposure(IReadOnlyDictionary<int, float?> exposures)
        {
            Parallel.For(0, cameras.Count, i => SetExposure(i, exposures[cameras[i].Id]));
        }

        /// <summary>将所有激光切到静态关闭电平，然后为圆点板图或实时预览设置 2D 曝光。</summary>
        /// <param name="exposures">按相机 ID 提供每台相机的有效手动曝光，单位为微秒。</param>
        /// <remarks>设备须已连接。调用方在后台串行操作整组设备，并负责连接失败后的清理。</remarks>
        internal void PrepareRefinementBoard(IReadOnlyDictionary<int, float?> exposures)
        {
            TurnOffRefinementLasers();
            ApplyExposure(exposures);
        }

        /// <summary>
        /// 在同一静止摆位中先以 2D 曝光触发全部相机，再切换到激光曝光并逐路频闪取像。
        /// 两类帧齐全且光源关闭后才移交图像，任一步失败都释放已取得的帧。
        /// </summary>
        /// <param name="boardExposure">按相机 ID 提供的圆点板手动曝光，单位为微秒。</param>
        /// <param name="laserExposure">按相机 ID 提供的激光手动曝光，单位为微秒，先于频闪配置下发。</param>
        /// <param name="intervalMs">两路激光取像之间的附加等待时间，单位为毫秒，须大于零。</param>
        /// <returns>均按相机配置顺序排列的板图和激光图，调用方拥有图像并负责释放。</returns>
        /// <exception cref="ArgumentOutOfRangeException">逐路采集间隔不是正整数。</exception>
        /// <remarks>从后台串行调用。失败时调用方还须尝试关闭所有激光并断开设备，清理未完成的触发。</remarks>
        internal (HImage[] Board, HImage[] Laser) CaptureRefinementPair(IReadOnlyDictionary<int, float?> boardExposure,
            IReadOnlyDictionary<int, float?> laserExposure, int intervalMs)
        {
            if (intervalMs <= 0)
                throw new ArgumentOutOfRangeException(nameof(intervalMs), "相机取像间隔须大于零。");

            HImage[] board = null, laser = null;
            try
            {
                PrepareRefinementBoard(boardExposure);
                board = Capture();
                ApplyExposure(laserExposure);
                laser = CaptureSequential(intervalMs);
                TurnOffRefinementLasers();
                return (board, laser);
            }
            catch
            {
                foreach (HImage image in (board ?? Array.Empty<HImage>()).Concat(laser ?? Array.Empty<HImage>()))
                    image.Dispose();
                throw;
            }
        }

        /// <summary>关闭各路 Line1 静态输出，个别相机失败时仍尝试关闭其余光源。</summary>
        /// <exception cref="AggregateException">至少一台设备无法进入静态关闭电平，包含各路具体错误。</exception>
        /// <remarks>从后台串行调用，执行期间不得触发相机或释放设备。</remarks>
        internal void TurnOffRefinementLasers()
        {
            var errors = new List<Exception>();
            for (int i = 0; i < cameras.Count; i++)
            {
                try { SetLine1(i, false); }
                catch (InvalidOperationException error) { errors.Add(error); }
            }
            if (errors.Count != 0)
                throw new AggregateException("微调相机的激光输出关闭失败。", errors);
        }

        /// <summary>
        /// 并行清空各设备的残留图像，然后分两步执行软件触发和取帧。
        /// 所有相机触发指令发出后才等待图像，避免前一台相机的曝光和传输延迟后续触发。
        /// 任一设备出错时保留错误并释放本轮已取得的图像，调用方应关闭并重新连接以清除待处理触发。
        /// </summary>
        /// <returns>按配置索引排列的完整图像组，图像所有权交给调用方。</returns>
        public HImage[] Capture()
        {
            var images = new HImage[cameras.Count];
            try
            {
                Parallel.For(0, cameras.Count, i => Check(i, handles[i].MV_CC_ClearImageBuffer_NET(), "清空图像缓存"));
                TriggerTogether();
                Parallel.For(0, cameras.Count, i => images[i] = ReadFrame(i));
                return images;
            }
            catch
            {
                foreach (HImage image in images)
                    image?.Dispose();
                throw;
            }
        }

        /// <summary>
        /// 以配置顺序采集一轮点云验证图像。先将所有 Line1 从手动电平切换到曝光同步频闪，
        /// 再逐台清缓存、软件触发和取帧。
        /// 取完当前帧后等待指定间隔，保证下一台在这一轮的曝光及传输结束后才触发。
        /// 任一步失败时释放已取得的图像，调用方应重新连接以清除待处理的触发。
        /// </summary>
        /// <param name="intervalMs">每台取帧结束至下一台触发之前的附加等待时间，单位为毫秒，须大于零。</param>
        /// <returns>与配置索引对应的完整图像组，由调用方负责释放。</returns>
        /// <exception cref="ArgumentOutOfRangeException">间隔不是正整数。</exception>
        /// <exception cref="InvalidOperationException">设备配置、触发或取帧失败。</exception>
        /// <remarks>在后台串行调用。运行期间不得同时执行其他取像、设参或关闭操作。</remarks>
        public HImage[] CaptureSequential(int intervalMs)
        {
            if (intervalMs <= 0)
                throw new ArgumentOutOfRangeException(nameof(intervalMs), "相机取像间隔须大于零。");

            for (int i = 0; i < cameras.Count; i++)
                UseLine1ExposureSync(i);

            var images = new HImage[cameras.Count];
            try
            {
                for (int i = 0; i < images.Length; i++)
                {
                    if (i > 0)
                        WaitBetweenCameras(intervalMs);
                    Check(i, handles[i].MV_CC_ClearImageBuffer_NET(), "清空图像缓存");
                    Check(i, handles[i].MV_CC_TriggerSoftwareExecute_NET(), "软件触发");
                    images[i] = ReadFrame(i);
                }
                return images;
            }
            catch
            {
                foreach (HImage image in images)
                    image?.Dispose();
                throw;
            }
        }

        /// <summary>
        /// 在取帧工作线程中等待到指定间隔已实际经过。休眠返回后复查单调时钟，
        /// 避免系统计时粒度使短间隔出现提前触发。
        /// </summary>
        /// <param name="intervalMs">从进入方法起计的最短等待时间，单位为毫秒，须大于零。</param>
        private static void WaitBetweenCameras(int intervalMs)
        {
            var timer = Stopwatch.StartNew();
            long remaining;
            while ((remaining = intervalMs - timer.ElapsedMilliseconds) > 0)
                Thread.Sleep((int)remaining);
        }

        /// <summary>
        /// 将一台已连接相机的 Line1 切换到手动电平并点亮或熄灭光源，供独立检查使用。
        /// 从后台串行调用，运行期间同一相机组不可触发取像或关闭。
        /// </summary>
        /// <param name="index">相机在已连接配置中的从零开始的索引。</param>
        /// <param name="enabled">为真时手动点亮，为假时手动熄灭。两者均保持静态输出模式。</param>
        /// <exception cref="InvalidOperationException">设备无法切换 Line1 输出状态。</exception>
        public void SetLine1(int index, bool enabled)
        {
            line1Outputs[index].SetManual(enabled);
        }

        /// <summary>
        /// 配置指定相机的 Line1 为曝光同步频闪，用于逐台取像前和微调故障恢复。
        /// 调用时须已应用曝光，且本组不存在并发的取像或关闭操作。
        /// </summary>
        /// <param name="index">相机在已连接配置中的从零开始的索引。</param>
        /// <exception cref="InvalidOperationException">相机不支持所需的频闪参数，或 SDK 无法完成切换。</exception>
        internal void UseLine1ExposureSync(int index)
        {
            line1Outputs[index].UseExposureSync();
        }

        /// <summary>
        /// 为每台相机准备一个软件触发任务，全部任务到达起跑点后再统一放行。
        /// 任务在设备回传图像前结束，减少线程池调度和逐台等待造成的间隔。
        /// </summary>
        /// <remarks>触发时刻仍受系统调度、网络和相机固件影响。</remarks>
        private void TriggerTogether()
        {
            using (var ready = new CountdownEvent(cameras.Count))
            using (var start = new ManualResetEventSlim())
            {
                var workers = new List<Task>(cameras.Count);
                bool armed = false;
                try
                {
                    for (int i = 0; i < cameras.Count; i++)
                    {
                        int index = i;
                        workers.Add(Task.Factory.StartNew(() =>
                        {
                            ready.Signal();
                            start.Wait();
                            if (armed)
                                Check(index, handles[index].MV_CC_TriggerSoftwareExecute_NET(), "软件触发");
                        }, CancellationToken.None, TaskCreationOptions.LongRunning, TaskScheduler.Default));
                    }
                    ready.Wait();
                    armed = true;
                }
                finally
                {
                    start.Set();
                    Task.WaitAll(workers.ToArray());
                }
            }
        }

        /// <summary>
        /// 创建设备、独占打开并配置单帧软件触发。迈德威视使用参考项目的 ChinaVision 参数，
        /// 海康和其他标准设备优先用 GenICam 符号值配置。启动采集前应用可选成像设置和曝光，
        /// 启动后记录设备的 Line1 控制方式，
        /// 线路设置推迟到显式控制光源时执行。
        /// </summary>
        /// <param name="index">相机在组内的连续索引。</param>
        /// <param name="device">已按序列号唯一匹配的设备描述。</param>
        /// <param name="exposure">手动曝光时间，单位为微秒，空值沿用设备设置。</param>
        /// <param name="configureImaging">可为空。用于采集前应用临时成像设置，返回的恢复操作由相机组管理。</param>
        /// <param name="preserveExposure">为真时在设置曝光前记录自动模式或手动曝光值，关闭设备时恢复。</param>
        private void Open(int index, CameraDevice device, float? exposure, Func<int, MvCamera, Action> configureImaging, bool preserveExposure)
        {
            var camera = new MvCamera();
            handles[index] = camera;
            MvCamera.MV_CC_DEVICE_INFO native = device.NativeInfo;
            Check(index, camera.MV_CC_CreateDevice_NET(ref native), "创建设备");
            created[index] = true;
            Check(index, camera.MV_CC_OpenDevice_NET(), "打开设备");
            opened[index] = true;

            Check(index, camera.MV_CC_SetEnumValue_NET("TriggerMode", (uint)Cam.TriggerMode.Off), "关闭旧触发配置");
            bool isMindVision = string.Equals(device.Manufacturer, "ChinaVision", StringComparison.OrdinalIgnoreCase) ||
                device.Manufacturer.IndexOf("MindVision", StringComparison.OrdinalIgnoreCase) >= 0;
            if (isMindVision)
            {
                // ChinaVision 固件的软件触发枚举为 1，每次触发只接收一帧。
                Check(index, camera.MV_CC_SetEnumValue_NET("TriggerMode", (uint)Cam.TriggerMode.On), "开启触发模式");
                Check(index, camera.MV_CC_SetEnumValue_NET("TriggerSource", 1), "设置软件触发源");
                Check(index, camera.MV_CC_SetIntValueEx_NET("TriggerCount", 1), "设置单帧触发");
                Check(index, camera.MV_CC_SetIntValueEx_NET("TriggerInterval", 0), "设置触发间隔");
            }
            else
            {
                Check(index, camera.MV_CC_SetEnumValue_NET("AcquisitionMode", (uint)Cam.AcquisitionMode.Continuous), "设置连续采集流");
                int selector = camera.MV_CC_SetEnumValueByString_NET("TriggerSelector", "FrameStart");
                if (selector != MvCamera.MV_OK)
                {
                    // 部分海康固件使用 FrameBurstStart，通过帧数限制仍保持一触发一图。
                    Check(index, camera.MV_CC_SetEnumValueByString_NET("TriggerSelector", "FrameBurstStart"), "选择帧触发");
                    Check(index, camera.MV_CC_SetIntValueEx_NET("AcquisitionBurstFrameCount", 1), "设置单帧触发");
                }
                Check(index, camera.MV_CC_SetEnumValue_NET("TriggerMode", (uint)Cam.TriggerMode.On), "开启触发模式");
                int source = camera.MV_CC_SetEnumValueByString_NET("TriggerSource", "Software");
                if (source != MvCamera.MV_OK)
                    Check(index, camera.MV_CC_SetEnumValue_NET("TriggerSource", (uint)MvCamera.MV_CAM_TRIGGER_SOURCE.MV_TRIGGER_SOURCE_SOFTWARE),
                        "设置软件触发源");
            }

            if (preserveExposure)
                restoreExposure[index] = SnapshotExposure(index);
            restoreImaging[index] = configureImaging?.Invoke(index, camera);
            SetExposure(index, exposure);
            Check(index, camera.MV_CC_StartGrabbing_NET(), "启动采集");
            streaming[index] = true;
            line1Outputs[index] = new CameraLine1(camera, cameras[index], isMindVision);
        }

        /// <summary>
        /// 关闭目标相机的自动曝光并写入手动曝光时间。空值表示保持设备当前曝光模式及数值。
        /// </summary>
        /// <param name="index">目标相机的组内索引。</param>
        /// <param name="exposure">大于零的曝光时间，单位为微秒，设备负责校验型号范围。</param>
        private void SetExposure(int index, float? exposure)
        {
            if (!exposure.HasValue)
                return;

            MvCamera camera = handles[index];
            Check(index, camera.MV_CC_SetEnumValue_NET("ExposureAuto", (uint)Cam.ExposureAuto.Off), "关闭自动曝光");
            Check(index, camera.MV_CC_SetFloatValue_NET("ExposureTime", exposure.Value), "设置曝光时间");
        }

        /// <summary>记录设备的原曝光模式。手动模式另记录原曝光时间，以便从微调返回二维取像时恢复成像条件。</summary>
        /// <param name="index">已打开的相机在当前组中的配置索引。</param>
        /// <returns>停止采集后、关闭句柄前调用的恢复操作。</returns>
        /// <exception cref="InvalidOperationException">MVS 无法读取或恢复曝光参数。</exception>
        private Action SnapshotExposure(int index)
        {
            MvCamera device = handles[index];
            var mode = new MvCamera.MVCC_ENUMVALUE();
            Check(index, device.MV_CC_GetEnumValue_NET("ExposureAuto", ref mode), "保存原自动曝光模式");
            uint originalMode = mode.nCurValue;
            if (originalMode != (uint)Cam.ExposureAuto.Off)
                return () => Check(index, device.MV_CC_SetEnumValue_NET("ExposureAuto", originalMode), "恢复原自动曝光模式");

            var exposure = new MvCamera.MVCC_FLOATVALUE();
            Check(index, device.MV_CC_GetFloatValue_NET("ExposureTime", ref exposure), "保存原手动曝光时间");
            float originalExposure = exposure.fCurValue;
            return () => SetExposure(index, originalExposure);
        }

        /// <summary>
        /// 从 MVS 取得已触发的帧并复制为独立的 HALCON 图像。紧凑 Mono8 和 RGB8 直接复制，
        /// 其他格式交给 SDK 转换。无论转换结果如何，都在返回前归还驱动缓冲。
        /// </summary>
        /// <param name="index">已触发的相机在组内的索引。</param>
        /// <returns>独立于 MVS 帧缓冲的 HALCON 图像，由调用方释放。</returns>
        private HImage ReadFrame(int index)
        {
            MvCamera camera = handles[index];
            var frame = new MvCamera.MV_FRAME_OUT();
            Check(index, camera.MV_CC_GetImageBuffer_NET(ref frame, FrameTimeoutMs), "读取图像");
            HImage image = null;
            try
            {
                try
                {
                    var info = frame.stFrameInfo;
                    if (info.nWidth == 0 || info.nHeight == 0 || frame.pBufAddr == IntPtr.Zero)
                        throw new InvalidOperationException($"相机 {cameras[index].Id} 返回了空图像。");

                    // Bayer 和 Mono 的 PFNC 分类位可能相同，按 SDK 枚举区分以保留彩色图像。
                    bool mono = info.enPixelType.ToString().StartsWith("PixelType_Gvsp_Mono", StringComparison.Ordinal);
                    var target = mono ? MvCamera.MvGvspPixelType.PixelType_Gvsp_Mono8 : MvCamera.MvGvspPixelType.PixelType_Gvsp_RGB8_Packed;
                    int bytes = checked(info.nWidth * info.nHeight * (mono ? 1 : 3));
                    if (info.enPixelType == target && info.nFrameLen == bytes)
                    {
                        image = CopyImage(frame.pBufAddr, info.nWidth, info.nHeight, mono);
                    }
                    else
                    {
                        IntPtr buffer = Marshal.AllocHGlobal(bytes);
                        try
                        {
                            var conversion = new MvCamera.MV_PIXEL_CONVERT_PARAM
                            {
                                nWidth = info.nWidth,
                                nHeight = info.nHeight,
                                enSrcPixelType = info.enPixelType,
                                pSrcData = frame.pBufAddr,
                                nSrcDataLen = info.nFrameLen,
                                enDstPixelType = target,
                                pDstBuffer = buffer,
                                nDstBufferSize = (uint)bytes,
                                nRes = new uint[4]
                            };
                            Check(index, camera.MV_CC_ConvertPixelType_NET(ref conversion), "转换像素格式");
                            if (conversion.nDstLen != bytes)
                                throw new InvalidOperationException($"相机 {cameras[index].Id} 转换后的图像长度异常。");
                            image = CopyImage(buffer, info.nWidth, info.nHeight, mono);
                        }
                        finally
                        {
                            Marshal.FreeHGlobal(buffer);
                        }
                    }
                }
                finally
                {
                    Check(index, camera.MV_CC_FreeImageBuffer_NET(ref frame), "归还图像缓存");
                }
                return image;
            }
            catch
            {
                image?.Dispose();
                throw;
            }
        }

        /// <summary>
        /// 将紧凑排列的 8 位单通道或 RGB 像素写入 HALCON 自有的图像内存。
        /// </summary>
        /// <param name="buffer">有效的像素缓冲指针，调用期间须保持有效。</param>
        /// <param name="width">图像像素宽度，大于零。</param>
        /// <param name="height">图像像素高度，大于零。</param>
        /// <param name="mono">为真时采用单通道，否则缓冲按 RGB 顺序交错。</param>
        /// <returns>已复制的 HALCON 图像，调用方负责释放。</returns>
        private static HImage CopyImage(IntPtr buffer, int width, int height, bool mono)
        {
            if (mono)
                return new HImage("byte", width, height, buffer);

            var image = new HImage();
            try
            {
                image.GenImageInterleaved(buffer, "rgb", width, height, -1, "byte", 0, 0, 0, 0, -1, 0);
                return image;
            }
            catch
            {
                image.Dispose();
                throw;
            }
        }

        /// <summary>
        /// 将 MVS 错误码转换成带相机身份和操作名称的异常。
        /// </summary>
        /// <param name="index">执行操作的相机在组内的索引。</param>
        /// <param name="status">MVS 返回值，只有 MV_OK 表示成功。</param>
        /// <param name="operation">显示给用户的操作描述。</param>
        private void Check(int index, int status, string operation)
        {
            if (status != MvCamera.MV_OK)
                throw new InvalidOperationException($"相机 {cameras[index].Id}（{cameras[index].Serial}）{operation}失败，MVS 错误码 0x{status:X8}。");
        }

        /// <summary>
        /// 依次停止采集、撤销手动 Line1 输出、恢复已保存的成像窗口和曝光、关闭设备并销毁句柄。
        /// 即使个别 SDK 操作失败也尝试释放其他设备，
        /// 完成后合并报告释放错误。调用前须结束所有取像、设参和连接任务。
        /// </summary>
        public void Dispose()
        {
            var errors = new List<Exception>();
            for (int i = 0; i < handles.Length; i++)
            {
                MvCamera camera = handles[i];
                if (streaming[i])
                {
                    Release(i, camera.MV_CC_StopGrabbing_NET, "停止采集", errors);
                    streaming[i] = false;
                }
                if (opened[i])
                {
                    try
                    {
                        line1Outputs[i]?.ReleaseManualOutput();
                    }
                    catch (InvalidOperationException ex)
                    {
                        errors.Add(ex);
                    }
                    try
                    {
                        restoreImaging[i]?.Invoke();
                    }
                    catch (Exception ex)
                    {
                        errors.Add(ex);
                    }
                    restoreImaging[i] = null;
                    try
                    {
                        restoreExposure[i]?.Invoke();
                    }
                    catch (Exception ex)
                    {
                        errors.Add(ex);
                    }
                    restoreExposure[i] = null;
                    Release(i, camera.MV_CC_CloseDevice_NET, "关闭设备", errors);
                    opened[i] = false;
                }
                if (created[i])
                {
                    Release(i, camera.MV_CC_DestroyDevice_NET, "销毁设备句柄", errors);
                    created[i] = false;
                }
            }
            if (errors.Count > 0)
                throw new AggregateException(errors);
        }

        /// <summary>
        /// 执行一项 MVS 释放操作并记录异常，使后续清理仍能继续。
        /// </summary>
        /// <param name="index">需要释放资源的相机在组内的索引。</param>
        /// <param name="release">释放相应设备资源并返回 MVS 状态码的操作。</param>
        /// <param name="operation">出错时显示的释放步骤名称。</param>
        /// <param name="errors">收集释放错误的列表，由关闭流程统一报告。</param>
        private void Release(int index, Func<int> release, string operation, List<Exception> errors)
        {
            try
            {
                Check(index, release(), operation);
            }
            catch (Exception ex)
            {
                errors.Add(ex);
            }
        }
    }
}
