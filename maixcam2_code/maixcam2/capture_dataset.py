# 数据集采集脚本:在 MaixCAM2 上触摸屏幕抓拍高分辨率照片,
# 保存到本地目录并尝试上传到训练服务器;上传失败的图片下次启动时自动补传。

import os  # 文件与目录操作
import hashlib  # 计算图片 SHA256,供服务器校验完整性
import urllib.request  # HTTP 上传(标准库,设备上无需额外依赖)

from maix import app, camera, display, image, time, touchscreen


# 每换一个拍摄场景,修改这个名字后重新运行。
SESSION_NAME = "zone_retrain01"
OUTPUT_DIR = "/root/rescue_dataset_zone_retrain_20260910/images"  # 照片本地保存目录
UPLOAD_MARKER_DIR = "/root/rescue_dataset_zone_retrain_20260910/uploaded"  # 上传成功标记(.ok)目录
UPLOAD_URLS = (  # 上传地址列表,按顺序依次尝试,任一成功即停止
    "http://10.162.29.144:8765/upload",  # 当前 Wi-Fi 17
    "http://10.151.42.100:8765/upload",  # USB NCM
    "http://10.151.41.100:8765/upload",  # USB RNDIS
    "http://10.155.136.144:8765/upload",  # Wi-Fi 17（上次地址）
    "http://10.18.3.169:8765/upload",  # 当前电脑 Wi-Fi 地址
)
UPLOAD_TOKEN = "c75089f12b494de591646cfc6c96e30f"  # 上传鉴权令牌,需与服务器端一致
UPLOAD_TIMEOUT_S = 8  # 单个地址的上传超时时间(秒)
WIDTH = 2560  # 抓拍照片分辨率宽
HEIGHT = 1440  # 抓拍照片分辨率高
PREVIEW_WIDTH = 640  # 屏幕预览分辨率宽
PREVIEW_HEIGHT = 360  # 屏幕预览分辨率高
JPEG_QUALITY = 95  # 保存 JPEG 的质量(0-100)
DEBOUNCE_MS = 700  # 触摸防抖间隔(毫秒),避免一次触摸连拍多张


def ensure_output_dir():
    """创建照片目录和上传标记目录,兼容不支持 exist_ok 参数的旧版 os。"""
    for directory in (OUTPUT_DIR, UPLOAD_MARKER_DIR):
        try:
            os.makedirs(directory, exist_ok=True)
        except TypeError:
            # 老版本 Python 的 makedirs 没有 exist_ok 参数,先判断再创建
            if not os.path.exists(directory):
                os.makedirs(directory)


def next_image_index():
    """扫描已有照片,返回本会话下一个可用的序号(从 1 开始,避免重名覆盖)。"""
    prefix = SESSION_NAME + "_"
    max_index = 0
    try:
        names = os.listdir(OUTPUT_DIR)
    except OSError:
        return 1  # 目录不存在或不可读时从 1 开始
    for name in names:
        # 只统计 "<会话名>_<序号>.jpg" 格式的文件
        if not name.startswith(prefix) or not name.endswith(".jpg"):
            continue
        number = name[len(prefix):-4]
        try:
            max_index = max(max_index, int(number))
        except ValueError:
            pass  # 序号不是数字的文件忽略
    return max_index + 1


def marker_path(filename):
    """某张照片对应的"上传成功"标记文件路径。"""
    return os.path.join(UPLOAD_MARKER_DIR, filename + ".ok")


def mark_uploaded(filename):
    """写入 .ok 标记文件,表示该照片已成功上传,补传时跳过。"""
    with open(marker_path(filename), "w", encoding="utf-8") as marker:
        marker.write("ok\n")


def upload_photo(path, filename):
    """把照片依次尝试所有 UPLOAD_URLS,任一地址返回 200 即标记成功并返回。"""
    with open(path, "rb") as photo:
        payload = photo.read()

    last_error = None
    for upload_url in UPLOAD_URLS:
        # 头部携带文件名、会话名、SHA256 校验值和鉴权令牌,供服务器落盘与校验
        request = urllib.request.Request(
            upload_url,
            data=payload,
            headers={
                "Content-Type": "image/jpeg",
                "X-Filename": filename,
                "X-Session": SESSION_NAME,
                "X-Sha256": hashlib.sha256(payload).hexdigest(),
                "X-Upload-Token": UPLOAD_TOKEN,
            },
            method="POST",
        )
        try:
            response = urllib.request.urlopen(request, timeout=UPLOAD_TIMEOUT_S)
            try:
                response.read()  # 读完响应体,连接可复用
                if response.status != 200:
                    raise RuntimeError("upload HTTP {}".format(response.status))
            finally:
                response.close()
            mark_uploaded(filename)
            print("PHOTO_UPLOADED", filename, len(payload), upload_url)
            return  # 上传成功,不再尝试其它地址
        except Exception as error:
            last_error = error  # 该地址失败,继续尝试下一个
    raise last_error  # 所有地址均失败,抛出最后一个异常


def sync_pending_photos():
    """启动时补传:遍历本地照片,上传所有没有 .ok 标记的文件。"""
    uploaded = 0
    failed = 0
    for filename in sorted(os.listdir(OUTPUT_DIR)):
        # 跳过非 jpg 文件和已上传成功的文件
        if not filename.endswith(".jpg") or os.path.exists(marker_path(filename)):
            continue
        path = os.path.join(OUTPUT_DIR, filename)
        try:
            upload_photo(path, filename)
            uploaded += 1
        except Exception as error:
            failed += 1
            print("PHOTO_SYNC_FAILED", filename, repr(error))
    print("PHOTO_SYNC_DONE", uploaded, failed)


ensure_output_dir()  # 确保保存/标记目录存在
sync_pending_photos()  # 先补传上次没传成功的照片
index = next_image_index()  # 本次会话的下一个照片序号
saved_count = 0  # 本次运行已抓拍的照片数
last_pressed = False  # 上一次触摸状态,用于检测"按下"边沿
last_capture_ms = -DEBOUNCE_MS  # 上次抓拍时间,初始值保证第一次触摸立即生效
status = "TAP SCREEN TO CAPTURE"  # 屏幕顶部显示的状态文字

# 预览流:低分辨率 RGB,用于屏幕显示
cam = camera.Camera(PREVIEW_WIDTH, PREVIEW_HEIGHT, image.Format.FMT_RGB888)
# 抓拍流:同一相机的高分辨率 YUV 通道,拍照时不影响预览
capture_cam = cam.add_channel(WIDTH, HEIGHT, image.Format.FMT_YVU420SP)
cam.skip_frames(30)  # 丢弃前 30 帧,等自动曝光/白平衡稳定
disp = display.Display()
touch = touchscreen.TouchScreen()

print("CAPTURE_READY", OUTPUT_DIR, SESSION_NAME)

while not app.need_exit():
    frame = cam.read()  # 读取预览帧
    now = time.ticks_ms()
    should_capture = False

    # 轮询触摸事件,检测"按下"边沿并做防抖
    if touch.available():
        touch_event = touch.read()
        if len(touch_event) >= 3:
            pressed = bool(touch_event[2])
            if pressed and not last_pressed and now - last_capture_ms >= DEBOUNCE_MS:
                should_capture = True
                last_capture_ms = now
            last_pressed = pressed

    if should_capture:
        # 生成不重复的文件名并保存高分辨率照片
        filename = "{}_{:05d}.jpg".format(SESSION_NAME, index)
        path = os.path.join(OUTPUT_DIR, filename)
        capture_frame = capture_cam.read()  # 从抓拍通道取一帧高清图像
        capture_frame.save(path, quality=JPEG_QUALITY)
        saved_count += 1
        index += 1
        print("PHOTO_SAVED", path)
        try:
            upload_photo(path, filename)
            status = "UPLOADED {}  TOTAL {}".format(filename, saved_count)
        except Exception as error:
            # 上传失败不影响采集:照片已存本地,下次启动会自动补传
            status = "LOCAL ONLY {}  RETRY NEXT START".format(filename)
            print("PHOTO_UPLOAD_FAILED", filename, repr(error))

    # 在预览帧顶部画黑色状态栏和当前状态文字
    frame.draw_rect(0, 0, PREVIEW_WIDTH, 40, image.Color.from_rgb(0, 0, 0), thickness=-1)
    frame.draw_string(8, 8, status, image.Color.from_rgb(0, 255, 0), scale=1)
    disp.show(frame)

print("CAPTURE_STOPPED", saved_count)
