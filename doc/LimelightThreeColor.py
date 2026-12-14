# Limelight 三色图像处理脚本。每帧找出红、黄、蓝色区域，统计数量，并把面积最大的合格轮廓交还相机。
# 相机调用 runPipeline(image, llrobot)。image 是 OpenCV 的 BGR 图像，llrobot 是相机传入的机器人数据，本算法没有读取它。
#
# 读一帧的顺序
#   裁去顶部 → 转 HSV → 每种颜色分别生成黑白掩膜 → 找轮廓 → 检查大小和形状。
#   合格轮廓全部画框并计数，最后只把三色中面积最大的一个作为主目标。
#
# 相机数值输出按顺序是红、黄、蓝数量，主目标编号、中心 X、中心 Y、宽、高。
# 编号 1、2、3 对应红、黄、蓝，0 表示这帧没有主目标。中心和宽高使用原图像素。
# 如果画面标注整体上下偏移，先检查 TOP_CROP 和坐标还原。若红色漏检，注意红色横跨色相范围的两端。
# 这是独立的相机脚本。使用时核对相机实际选择的 pipeline 和 Java 读取的数据类型。
"""Limelight 3A Python SnapScript for red, yellow and blue objects."""

import cv2
import numpy as np


# Fraction of the image to ignore at the top. Try 0.36 for the field screenshot.
# 从画面顶端忽略的高度比例，零表示保留整张图
TOP_CROP = 0.0

# OpenCV HSV uses hue 0..179 and saturation/value 0..255.
# Area thresholds are in pixels at 640x480 and scale with frame size.
# 每行依次为标签、绘图颜色、最小面积、最小填充率和一个或多个 HSV 范围
COLORS = (
    ("RED", (70, 85, 255), 85, 0.38, (((0, 135, 35), (9, 255, 255)),
                               ((170, 135, 35), (179, 255, 255)))),
    ("YELLOW", (0, 225, 255), 85, 0.38, (((21, 185, 48), (33, 255, 255)),)),
    ("BLUE", (255, 170, 65), 95, 0.28, (((98, 130, 27), (132, 255, 255)),)),
)
# 无有效轮廓时返回给相机的空数组
NO_TARGET = np.array([[]])
# 开运算使用的椭圆结构元素，帮助清除零散噪点
KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))


# 每帧返回目标轮廓、带标注的图像和八项数字结果
def runPipeline(image, llrobot):
    """Draw all accepted color regions and return the largest as the target."""
    # 读取原图大小，面积门槛随像素总量成比例变化
    height, width = image.shape[:2]
    # 裁掉的行数，返回坐标时需要加回来
    top = int(height * TOP_CROP)
    # 当前画面相对参考分辨率的面积倍率
    area_scale = width * height / (640 * 480)
    # 只把保留区域转换为色相、饱和度、亮度三通道
    hsv = cv2.cvtColor(image[top:], cv2.COLOR_BGR2HSV)
    # 三个计数按红、黄、蓝排列，每帧清零
    counts = [0, 0, 0]
    # 初始目标为空，后续仅用面积更大的合格轮廓替换
    target = NO_TARGET
    # 跨颜色比较的最大轮廓面积（像素平方）
    best_area = 0.0
    # 主目标依次存颜色编号、中心横纵坐标、宽和高，未检测到时全零
    primary = [0, 0, 0, 0, 0]

    # 编号从 1 开始，0 留给无目标的情况
    for color_id, (name, color, minimum_area, minimum_fill, ranges) in enumerate(COLORS, 1):
        # 第一段范围生成基础掩膜，剩余范围用按位或合并
        low, high = ranges[0]
        mask = cv2.inRange(hsv, low, high)
        for low, high in ranges[1:]:
            mask = cv2.bitwise_or(mask, cv2.inRange(hsv, low, high))
        # 仅对较大画面做开运算，以免小目标被抹掉
        if min(width, height) >= 400:
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
        # 只找外轮廓，同一区域内部的孔洞不重复计数
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        for contour in contours:
            # 用轮廓实际面积剔除太小的色块
            area = cv2.contourArea(contour)
            if area < minimum_area * area_scale:
                continue
            # 外接矩形用于检查长宽比和轮廓填充率
            x, y, w, h = cv2.boundingRect(contour)
            if max(w, h) > 3 * min(w, h) or area < minimum_fill * w * h:
                continue

            # 从裁剪区坐标还原到原图，确保绘图和返回值对齐
            y += top
            counts[color_id - 1] += 1
            cv2.rectangle(image, (x, y), (x + w - 1, y + h - 1), color, 2)
            cv2.putText(image, name, (x, max(14, y - 3)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1, cv2.LINE_AA)
            # 保留三种颜色中面积最大的目标，轮廓和矩形都换回原图坐标
            if area > best_area:
                best_area = area
                target = contour + np.array([[[0, top]]], dtype=contour.dtype)
                primary = [color_id, x + w / 2, y + h / 2, w, h]

    # getPythonOutputs(): red/yellow/blue counts, primary ID (1/2/3),
    # followed by primary center X/Y and box width/height in image pixels.
    return target, image, counts + primary
