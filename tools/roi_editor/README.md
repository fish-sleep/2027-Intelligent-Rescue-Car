# MaixCAM2 截图 ROI 标定工具

用来在 MaixCAM2 运行截图上手动放置顶点，生成多边形 ROI，并输出原图像素坐标、包围盒和“点在 ROI 内”的数学公式。

## 1. 文件

- `roi_editor.py`：Tkinter 图形工具，依赖 Pillow
- `requirements.txt`：Python 依赖

## 2. 安装依赖

```powershell
pip install -r tools/roi_editor/requirements.txt
```

Windows 官方 Python 一般自带 Tkinter；如果提示没有 `tkinter`，需要安装带 Tk 的 Python。

## 3. 运行

```powershell
python tools/roi_editor/roi_editor.py
```

## 4. 操作

1. 点击“导入图片”，选择 MaixCAM2 的运行截图；
2. 在图片上**左键点击**放置 ROI 顶点，按点击顺序自动连成多边形；
3. “撤销点”或鼠标右键撤销最后一个点；
4. 至少 3 个点后，右侧自动输出 ROI 数学公式；
5. 点击“复制结果”复制到剪贴板，或“保存结果”保存为 `.py/.txt`。

## 5. 输出内容

输出坐标全部是**导入图片的原始像素坐标**，不会因为界面缩放而改变。

建议直接导入 MaixCAM2 的原始相机画面或 640x480 截图；如果截图带了电脑窗口边框、任务栏或其他 UI，输出坐标会基于整张导入图片，需要先把相机画面裁出来再导入，否则公式坐标和实际相机帧坐标会不一致。

包含：

```python
IMAGE_WIDTH
IMAGE_HEIGHT
ROI_POINTS = [...]
ROI_AREA_PX2
ROI_BBOX = (x_min, y_min, x_max, y_max)
ROI_RECT = (x, y, w, h)
```

如果 ROI 是凸多边形，还会输出半平面公式：

```python
ROI_EDGES = [
    (A, B, C),  # A*x + B*y + C >= 0
    ...
]

def in_roi(x, y):
    for a, b, c in ROI_EDGES:
        if a * x + b * y + c < 0:
            return False
    return True
```

如果 ROI 是非凸多边形，则输出射线法版本的 `in_roi(x, y)`，同样可用于过滤检测框中心。

## 6. 在 MaixCAM2 中使用

例如只保留 ROI 内的检测目标：

```python
if in_roi(int(obj.cx()), int(obj.cy())):
    # 保留这个物体
    ...
```

如果使用 `find_blobs` 的矩形 `roi` 参数，可以先使用输出的 `ROI_RECT`，再用 `in_roi(cx, cy)` 做多边形精确过滤：

```python
blobs = img.find_blobs(
    [threshold],
    roi=ROI_RECT,
    pixels_threshold=...,
    area_threshold=...,
)
for blob in blobs:
    if in_roi(int(blob.cx()), int(blob.cy())):
        # 只处理 ROI 内的 blob
        ...
```

注意：`find_blobs` 的 `roi` 参数本身只能传矩形，不能直接传任意多边形；多边形 ROI 需要像上面一样对 blob 中心再做一次 `in_roi()` 判断。
