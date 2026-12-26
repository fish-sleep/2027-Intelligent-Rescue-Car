from docx import Document
from docx.shared import Pt, Cm, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.enum.section import WD_SECTION
from docx.oxml import OxmlElement
from docx.oxml.ns import qn


OUT = "技术文档.docx"


def set_east_asia_font(run, font_name="微软雅黑", size=None, bold=None, color=None):
    run.font.name = font_name
    run._element.get_or_add_rPr().rFonts.set(qn("w:eastAsia"), font_name)
    if size is not None:
        run.font.size = size
    if bold is not None:
        run.font.bold = bold
    if color is not None:
        run.font.color.rgb = color


def shade_cell(cell, fill):
    tcPr = cell._tc.get_or_add_tcPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear")
    shd.set(qn("w:color"), "auto")
    shd.set(qn("w:fill"), fill)
    tcPr.append(shd)


def set_cell_text(cell, text, bold=False, size=Pt(10.5), color=None):
    cell.text = ""
    p = cell.paragraphs[0]
    p.alignment = WD_ALIGN_PARAGRAPH.LEFT
    p.paragraph_format.space_before = Pt(4)
    p.paragraph_format.space_after = Pt(4)
    run = p.add_run(text)
    set_east_asia_font(run, size=size, bold=bold, color=color)


doc = Document()

# Page setup
section = doc.sections[0]
section.page_width = Cm(21.0)
section.page_height = Cm(29.7)
section.top_margin = Cm(2.2)
section.bottom_margin = Cm(2.0)
section.left_margin = Cm(2.4)
section.right_margin = Cm(2.4)

# Base styles
normal = doc.styles["Normal"]
normal.font.name = "微软雅黑"
normal._element.get_or_add_rPr().rFonts.set(qn("w:eastAsia"), "微软雅黑")
normal.font.size = Pt(10.5)
normal.paragraph_format.line_spacing = 1.35
normal.paragraph_format.space_after = Pt(4)

for style_name, size in (("Heading 1", Pt(14)), ("Title", Pt(22))):
    style = doc.styles[style_name]
    style.font.name = "微软雅黑"
    style._element.get_or_add_rPr().rFonts.set(qn("w:eastAsia"), "微软雅黑")
    style.font.size = size
    style.font.color.rgb = RGBColor(31, 78, 121)
    style.font.bold = True

# Title
title = doc.add_paragraph(style="Title")
title.alignment = WD_ALIGN_PARAGRAPH.CENTER
title.paragraph_format.space_after = Pt(2)
run = title.add_run("智能救援车技术文档")
set_east_asia_font(run, size=Pt(22), bold=True, color=RGBColor(31, 78, 121))

subtitle = doc.add_paragraph()
subtitle.alignment = WD_ALIGN_PARAGRAPH.CENTER
subtitle.paragraph_format.space_after = Pt(12)
run = subtitle.add_run("基于 STM32F407VGT6 与 MaixCAM2 的视觉救援控制系统")
set_east_asia_font(run, size=Pt(10.5), color=RGBColor(89, 89, 89))

# 1. Hardware
doc.add_heading("一、硬件选型", level=1)
p = doc.add_paragraph()
p.paragraph_format.first_line_indent = Cm(0.74)
run = p.add_run(
    "系统以 STM32F407VGT6 为主控（Cortex-M4，168MHz），MaixCAM2 为视觉上位机。"
    "两台 Emm_V5 闭环步进电机经 UART4/UART5 驱动左右轮；CY-Z/QMM01 陀螺仪经 USART2 "
    "提供航向角与角速度；摄像头俯仰和夹爪各由一台舵机驱动，分别使用 TIM3_CH1、TIM1_CH3；"
    "USART3 负责与 MaixCAM2 通信。PA4 输入选择红/蓝场地，PC0 为启动按键。"
)
set_east_asia_font(run)

# 2. Implementation
doc.add_heading("二、上下位机技术实现", level=1)

p = doc.add_paragraph()
p.paragraph_format.first_line_indent = Cm(0.74)
run = p.add_run("上位机 MaixCAM2：")
set_east_asia_font(run, bold=True)
run = p.add_run(
    "目标模式使用 YOLO11 识别物料并估算距离，发送 (num,t,x,y,d,...)；场地模式根据红/蓝场地"
    "和黑色中线划分左右投放区，发送 (11,xL,yL,line,12,xR,yR,line)，并兼容旧格式 (2,x,y,0)；"
    "同时解析 WULIAO、CHANGDI、RED、BLUE 命令。"
)
set_east_asia_font(run)

p = doc.add_paragraph()
p.paragraph_format.first_line_indent = Cm(0.74)
run = p.add_run("下位机 STM32：")
set_east_asia_font(run, bold=True)
run = p.add_run(
    "USART3 使用 DMA+空闲中断接收并逐帧校验；状态机完成任务轮次选择、搜索、抓取、预检、复检、"
    "投放和失败恢复。上电后停车并校准陀螺仪，按 PA4 设置场地颜色；等待 PC0 期间保持场地模式并"
    "持续接收场地帧；按下 PC0 后发送 WULIAO，导航至场地中心开始任务。"
)
set_east_asia_font(run)

# 3. Algorithms
doc.add_heading("三、关键算法说明", level=1)
algorithms = [
    ("里程计：", "按编码器增量、每圈 220mm 和 65536 计数换算位移，并结合 IMU 航向积分更新位姿；"
                 "IMU 失效时用左右轮差与轮距 180mm 兜底。"),
    ("运动控制：", "采用软件 T 型加减速以及距离、航向 PD 闭环，位置容差 20mm、航向容差 2°。"),
    ("视觉纠偏：", "以黑线 x 与画面中心 320 的偏差计算，死区 12px，比例增益 0.10 RPM/px，"
                   "纠偏限幅 ±10RPM；黑线 x 做 α=0.35 的一阶低通滤波，通过左右轮差速执行；"
                   "y≥280 降速至 20RPM，y≥330 判定到位。"),
    ("投放逻辑：", "复检后由全局位姿与投放区坐标求方位角，原地掉头朝向投放区，再由视觉引导接近并完成投放。"),
]
for idx, (label, text) in enumerate(algorithms, start=1):
    p = doc.add_paragraph(style="List Number")
    p.paragraph_format.space_after = Pt(3)
    run = p.add_run(label)
    set_east_asia_font(run, bold=True)
    run = p.add_run(text)
    set_east_asia_font(run)

# 4. Flowchart
doc.add_heading("四、代码运行流程图", level=1)
p = doc.add_paragraph()
run = p.add_run(
    "上位机运行支路：YOLO11 目标检测 → (num,t,x,y,d,...) 目标帧；红/蓝场地与黑线识别 → "
    "(11,...) / (2,x,y,0) 场地帧；命令解析 WULIAO / CHANGDI / RED / BLUE。下位机主流程如下："
)
set_east_asia_font(run, size=Pt(9.5), color=RGBColor(89, 89, 89))

flow_steps = [
    ("① 上电", "停车、陀螺仪归零；PA4 选择红/蓝场地；等待 PC0 期间保持 CHANGDI 场地模式并持续接收场地帧。"),
    ("② 启动", "PC0 按下 → 发送 WULIAO → 导航至场地中心 (1500,1500)。"),
    ("③ 抓取", "搜索、选目标、对准；测距采样、开爪、按距离前进；预检通过后合爪。"),
    ("④ 复检", "合爪后先夹紧后退 100mm；再延时并复检，按轮次规则确认物料类别。"),
    ("⑤ 掉头", "按全局位姿和投放区坐标计算方位角，原地掉头朝向投放区。"),
    ("⑥ 投放", "发送 CHANGDI 切场地模式；黑线差速视觉纠偏前往投放区；到位摆正 -90°。"),
    ("⑦ 恢复", "开爪、推进、后退、合爪、撤离；校准投放区位姿并进入下一轮搜索。"),
]
table = doc.add_table(rows=0, cols=1)
table.alignment = WD_TABLE_ALIGNMENT.CENTER
table.autofit = False
for i, (step, desc) in enumerate(flow_steps):
    row = table.add_row()
    cell = row.cells[0]
    set_cell_text(cell, f"{step}：{desc}", size=Pt(10))
    shade_cell(cell, "EAF1FB" if i % 2 == 0 else "F4F7FC")
    if i < len(flow_steps) - 1:
        # arrow row
        arrow_row = table.add_row()
        arrow_cell = arrow_row.cells[0]
        set_cell_text(arrow_cell, "↓", size=Pt(11), color=RGBColor(31, 78, 121))
        arrow_cell.paragraphs[0].alignment = WD_ALIGN_PARAGRAPH.CENTER
        arrow_cell.paragraphs[0].paragraph_format.space_before = Pt(0)
        arrow_cell.paragraphs[0].paragraph_format.space_after = Pt(0)

# Make the flow table somewhat narrower than page
for row in table.rows:
    row.cells[0].width = Cm(15.5)

caption = doc.add_paragraph()
caption.alignment = WD_ALIGN_PARAGRAPH.CENTER
caption.paragraph_format.space_before = Pt(6)
run = caption.add_run("图 1  智能救援车代码运行流程图")
set_east_asia_font(run, size=Pt(9), color=RGBColor(89, 89, 89))

doc.save(OUT)
print("saved", OUT)
