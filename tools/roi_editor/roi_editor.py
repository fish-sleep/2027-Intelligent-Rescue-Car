#!/usr/bin/env python3
"""MaixCAM2 截图 ROI 标定工具。

功能：
  1. 导入 MaixCAM2 运行截图；
  2. 在图片上左键点击放置顶点，自动连成多边形 ROI；
  3. 输出 ROI 的原图像素坐标、包围盒和点是否在 ROI 内的数学公式。

ROI 坐标始终使用导入图片的原始像素坐标，不受窗口缩放影响。
"""

from __future__ import annotations

import math
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

try:
    from PIL import Image, ImageTk
except ImportError as exc:  # pragma: no cover - 运行环境缺依赖时给出明确提示
    raise SystemExit(
        "缺少 Pillow，请先执行: pip install -r tools/roi_editor/requirements.txt"
    ) from exc


# ----------------------------- 几何计算 -----------------------------

def polygon_signed_area(points):
    """返回多边形有向面积；绝对值即像素面积。"""
    if len(points) < 3:
        return 0.0
    area = 0.0
    count = len(points)
    for index in range(count):
        x1, y1 = points[index]
        x2, y2 = points[(index + 1) % count]
        area += x1 * y2 - x2 * y1
    return area / 2.0


def is_convex_polygon(points):
    """判断简单多边形是否为凸多边形（允许边上共线点）。"""
    count = len(points)
    if count < 3:
        return False
    sign = 0
    for index in range(count):
        x1, y1 = points[index]
        x2, y2 = points[(index + 1) % count]
        x3, y3 = points[(index + 2) % count]
        cross = (x2 - x1) * (y3 - y2) - (y2 - y1) * (x3 - x2)
        if abs(cross) <= 1e-9:
            continue
        current = 1 if cross > 0 else -1
        if sign == 0:
            sign = current
        elif sign != current:
            return False
    return sign != 0


def polygon_centroid(points):
    """返回顶点平均值；对凸多边形它一定位于内部。"""
    count = len(points)
    if count == 0:
        return 0.0, 0.0
    return (
        sum(point[0] for point in points) / count,
        sum(point[1] for point in points) / count,
    )


def convex_half_planes(points):
    """生成凸多边形的半平面系数，内部满足 A*x + B*y + C >= 0。

    每条边 A = y1-y2, B = x2-x1, C = x1*y2-x2*y1。
    用多边形内部点判断方向，必要时整体取反，保证内部为正。
    """
    count = len(points)
    if count < 3:
        return []
    center_x, center_y = polygon_centroid(points)
    edges = []
    for index in range(count):
        x1, y1 = points[index]
        x2, y2 = points[(index + 1) % count]
        a = y1 - y2
        b = x2 - x1
        c = x1 * y2 - x2 * y1
        value = a * center_x + b * center_y + c
        if value < 0:
            a, b, c = -a, -b, -c
        edges.append((a, b, c))
    return edges


def bounding_box(points):
    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    return min(xs), min(ys), max(xs), max(ys)


def clean_points(points):
    """去掉相邻重复点以及首尾重复点。"""
    result = []
    for point in points:
        point = (int(round(point[0])), int(round(point[1])))
        if not result or point != result[-1]:
            result.append(point)
    if len(result) > 1 and result[0] == result[-1]:
        result.pop()
    return result


def build_formula_text(points, image_width, image_height):
    """生成可复制的 ROI 顶点、包围盒和判定公式。"""
    points = clean_points(points)
    lines = []
    lines.append("# MaixCAM2 ROI 标定结果")
    lines.append("IMAGE_WIDTH = {}".format(image_width))
    lines.append("IMAGE_HEIGHT = {}".format(image_height))
    lines.append("")
    lines.append("ROI_POINTS = [")
    for index, (x, y) in enumerate(points):
        lines.append("    ({}, {}),  # P{}".format(x, y, index))
    lines.append("]")
    lines.append("")

    if len(points) < 3:
        lines.append("# 至少需要 3 个顶点才能构成 ROI 多边形。")
        return "\n".join(lines)

    area = abs(polygon_signed_area(points))
    x_min, y_min, x_max, y_max = bounding_box(points)
    convex = is_convex_polygon(points)
    lines.append("ROI_AREA_PX2 = {:.2f}".format(area))
    lines.append(
        "ROI_BBOX = ({}, {}, {}, {})  # (x_min, y_min, x_max, y_max)".format(
            x_min, y_min, x_max, y_max
        )
    )
    lines.append("ROI_IS_CONVEX = {}".format(convex))
    lines.append("")
    lines.append("# 若只需要矩形 ROI，可直接使用：")
    lines.append(
        "ROI_RECT = ({}, {}, {}, {})  # (x, y, w, h)".format(
            x_min, y_min, x_max - x_min + 1, y_max - y_min + 1
        )
    )
    lines.append("")

    if convex:
        edges = convex_half_planes(points)
        lines.append("# 凸多边形：内部满足所有半平面不等式 A*x + B*y + C >= 0")
        lines.append("ROI_EDGES = [")
        for index, (a, b, c) in enumerate(edges):
            lines.append(
                "    ({}, {}, {}),  # {}*x + {}*y + {} >= 0".format(
                    a, b, c, a, b, c
                )
            )
        lines.append("]")
        lines.append("")
        lines.append("def in_roi(x, y):")
        lines.append('    """判断像素点 (x, y) 是否在 ROI 内。"""')
        lines.append("    for a, b, c in ROI_EDGES:")
        lines.append("        if a * x + b * y + c < 0:")
        lines.append("            return False")
        lines.append("    return True")
    else:
        lines.append("# 非凸或自交多边形：使用射线法判断点是否在多边形内")
        lines.append("def in_roi(x, y):")
        lines.append('    """判断像素点 (x, y) 是否在 ROI 内（任意简单多边形）。"""')
        lines.append("    inside = False")
        lines.append("    j = len(ROI_POINTS) - 1")
        lines.append("    for i in range(len(ROI_POINTS)):")
        lines.append("        xi, yi = ROI_POINTS[i]")
        lines.append("        xj, yj = ROI_POINTS[j]")
        lines.append("        if ((yi > y) != (yj > y)) and (")
        lines.append("            x < (xj - xi) * (y - yi) / (yj - yi) + xi")
        lines.append("        ):")
        lines.append("            inside = not inside")
        lines.append("        j = i")
        lines.append("    return inside")

    lines.append("")
    lines.append("# MaixPy 过滤示例（以检测框中心点为例）：")
    lines.append("# if in_roi(int(obj.cx()), int(obj.cy())):")
    lines.append("#     ...  # 只保留 ROI 内的物体")
    return "\n".join(lines)


# ----------------------------- 图形界面 -----------------------------

class RoiEditorApp:
    def __init__(self, root):
        self.root = root
        self.root.title("MaixCAM2 截图 ROI 标定工具")
        self.root.geometry("1320x820")
        self.root.minsize(960, 620)

        self.image = None
        self.image_path = None
        self.photo = None
        self.points = []
        self.scale = 1.0
        self.offset_x = 0.0
        self.offset_y = 0.0

        self._build_ui()
        self._draw()

    def _build_ui(self):
        toolbar = ttk.Frame(self.root, padding=(8, 6))
        toolbar.grid(row=0, column=0, columnspan=2, sticky="ew")

        ttk.Button(toolbar, text="导入图片", command=self.import_image).pack(
            side=tk.LEFT, padx=(0, 6)
        )
        ttk.Button(toolbar, text="撤销点", command=self.undo_point).pack(
            side=tk.LEFT, padx=(0, 6)
        )
        ttk.Button(toolbar, text="清空 ROI", command=self.clear_points).pack(
            side=tk.LEFT, padx=(0, 6)
        )
        ttk.Button(toolbar, text="复制结果", command=self.copy_result).pack(
            side=tk.LEFT, padx=(0, 6)
        )
        ttk.Button(toolbar, text="保存结果", command=self.save_result).pack(
            side=tk.LEFT, padx=(0, 6)
        )

        self.status_var = tk.StringVar(
            value="请先导入 MaixCAM2 运行截图；左键点击添加 ROI 顶点，右键撤销。"
        )
        ttk.Label(toolbar, textvariable=self.status_var).pack(
            side=tk.LEFT, padx=(12, 0)
        )

        canvas_frame = ttk.Frame(self.root)
        canvas_frame.grid(row=1, column=0, sticky="nsew")
        self.canvas = tk.Canvas(
            canvas_frame, background="#202020", highlightthickness=0
        )
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.canvas.bind("<Button-1>", self.on_left_click)
        self.canvas.bind("<Button-3>", self.on_right_click)
        self.canvas.bind("<Configure>", self.on_canvas_resize)

        text_frame = ttk.Frame(self.root)
        text_frame.grid(row=1, column=1, sticky="nsew")
        ttk.Label(
            text_frame,
            text="ROI 坐标 / 像素数学公式",
            padding=(8, 6),
        ).pack(anchor=tk.W)

        text_body = ttk.Frame(text_frame)
        text_body.pack(fill=tk.BOTH, expand=True)
        self.result_text = tk.Text(
            text_body,
            width=62,
            wrap=tk.NONE,
            font=("Consolas", 10),
            background="#f5f5f5",
        )
        self.result_text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar = ttk.Scrollbar(
            text_body, orient=tk.VERTICAL, command=self.result_text.yview
        )
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self.result_text.configure(yscrollcommand=scrollbar.set)

        self.root.grid_rowconfigure(1, weight=1)
        self.root.grid_columnconfigure(0, weight=1)
        self.root.grid_columnconfigure(1, weight=0)

        self.root.protocol("WM_DELETE_WINDOW", self.root.destroy)

    def import_image(self):
        path = filedialog.askopenfilename(
            title="选择 MaixCAM2 运行截图",
            filetypes=[
                ("图片文件", "*.png *.jpg *.jpeg *.bmp *.webp"),
                ("所有文件", "*.*"),
            ],
        )
        if not path:
            return
        try:
            image = Image.open(path)
            image.load()
            self.image = image.convert("RGB")
        except Exception as exc:
            messagebox.showerror("导入失败", "无法打开图片:\n{}".format(exc))
            return

        self.image_path = path
        self.points = []
        self.status_var.set(
            "已导入 {}x{} 图片：{}".format(
                self.image.width, self.image.height, Path(path).name
            )
        )
        self._draw()
        self._update_formula()

    def clear_points(self):
        self.points = []
        self.status_var.set("已清空 ROI，可重新点击放置顶点。")
        self._draw()
        self._update_formula()

    def undo_point(self):
        if self.points:
            self.points.pop()
            self.status_var.set(
                "已撤销最后一个顶点，当前 {} 个点。".format(len(self.points))
            )
            self._draw()
            self._update_formula()

    def on_right_click(self, _event):
        self.undo_point()

    def on_left_click(self, event):
        if self.image is None:
            return
        if self.scale <= 0:
            return
        x = (event.x - self.offset_x) / self.scale
        y = (event.y - self.offset_y) / self.scale
        if not (0 <= x <= self.image.width - 1 and 0 <= y <= self.image.height - 1):
            return
        point = (int(round(x)), int(round(y)))
        if self.points:
            last_x, last_y = self.points[-1]
            if math.hypot(point[0] - last_x, point[1] - last_y) < 2.0:
                return
        self.points.append(point)
        self.status_var.set(
            "已添加 P{} = ({}, {})；当前 {} 个点。".format(
                len(self.points) - 1, point[0], point[1], len(self.points)
            )
        )
        self._draw()
        self._update_formula()

    def on_canvas_resize(self, _event):
        self._draw()

    def _image_to_canvas(self, point):
        return (
            self.offset_x + point[0] * self.scale,
            self.offset_y + point[1] * self.scale,
        )

    def _draw(self):
        self.canvas.delete("all")
        if self.image is None:
            self.canvas.create_text(
                400,
                280,
                text="点击“导入图片”选择 MaixCAM2 截图\n"
                "然后在图片上左键点击放置 ROI 顶点",
                fill="#bbbbbb",
                font=("Microsoft YaHei", 13),
                justify=tk.CENTER,
            )
            return

        canvas_width = max(1, self.canvas.winfo_width())
        canvas_height = max(1, self.canvas.winfo_height())
        if canvas_width <= 4 or canvas_height <= 4:
            return

        margin = 12
        scale_x = (canvas_width - margin * 2) / self.image.width
        scale_y = (canvas_height - margin * 2) / self.image.height
        self.scale = max(0.01, min(scale_x, scale_y))
        display_width = max(1, int(round(self.image.width * self.scale)))
        display_height = max(1, int(round(self.image.height * self.scale)))
        self.offset_x = (canvas_width - display_width) / 2.0
        self.offset_y = (canvas_height - display_height) / 2.0

        resized = self.image.resize(
            (display_width, display_height), Image.Resampling.LANCZOS
        )
        self.photo = ImageTk.PhotoImage(resized)
        self.canvas.create_image(
            self.offset_x,
            self.offset_y,
            anchor=tk.NW,
            image=self.photo,
        )

        display_points = [self._image_to_canvas(point) for point in self.points]
        if len(display_points) >= 3:
            flat = [coordinate for point in display_points for coordinate in point]
            self.canvas.create_polygon(
                *flat,
                fill="#00ff88",
                outline="#00ff88",
                stipple="gray25",
                width=1,
            )
        if len(display_points) >= 2:
            flat_line = [coordinate for point in display_points for coordinate in point]
            self.canvas.create_line(
                *flat_line,
                fill="#ff4040",
                width=2,
            )
            if len(display_points) >= 3:
                self.canvas.create_line(
                    display_points[-1][0],
                    display_points[-1][1],
                    display_points[0][0],
                    display_points[0][1],
                    fill="#ff4040",
                    width=2,
                )
        radius = 4
        for index, (x, y) in enumerate(display_points):
            self.canvas.create_oval(
                x - radius,
                y - radius,
                x + radius,
                y + radius,
                fill="#ffff00",
                outline="#ff0000",
                width=2,
            )
            self.canvas.create_text(
                x + 8,
                y - 8,
                text="P{} ({},{})".format(index, self.points[index][0], self.points[index][1]),
                anchor=tk.W,
                fill="#ffffff",
                font=("Consolas", 9),
            )

    def _update_formula(self):
        if self.image is None:
            text = "请先导入 MaixCAM2 运行截图。"
        else:
            formula = build_formula_text(
                self.points, self.image.width, self.image.height
            )
            if len(self.points) < 3:
                text = formula
            else:
                text = formula
        self.result_text.configure(state=tk.NORMAL)
        self.result_text.delete("1.0", tk.END)
        self.result_text.insert("1.0", text)
        self.result_text.configure(state=tk.DISABLED)

    def copy_result(self):
        if self.image is None:
            self.status_var.set("还没有导入图片。")
            return
        text = self.result_text.get("1.0", tk.END).strip()
        self.root.clipboard_clear()
        self.root.clipboard_append(text)
        self.status_var.set("ROI 公式已复制到剪贴板。")

    def save_result(self):
        if self.image is None:
            self.status_var.set("还没有导入图片。")
            return
        path = filedialog.asksaveasfilename(
            title="保存 ROI 结果",
            defaultextension=".py",
            initialfile="roi_formula.py",
            filetypes=[("Python/文本", "*.py *.txt"), ("所有文件", "*.*")],
        )
        if not path:
            return
        try:
            Path(path).write_text(
                self.result_text.get("1.0", tk.END), encoding="utf-8"
            )
        except Exception as exc:
            messagebox.showerror("保存失败", str(exc))
            return
        self.status_var.set("结果已保存: {}".format(path))


def main():
    root = tk.Tk()
    RoiEditorApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
