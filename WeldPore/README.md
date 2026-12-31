# WeldPore 焊缝气孔初筛

适用于焊缝区域中可见、近圆形且具有局部明暗差异的气孔候选。采用 OpenCV 高斯背景估计、亮度差阈值、形态学开运算、圆度和长宽比筛选，无需模型或 GPU。

## 快速运行

建议 Python 3.11 或 3.12，在解压后的 WeldPore 目录执行以下命令。

```bash
python -m pip install -r requirements.txt
python detect.py demo.png --roi 10 40 620 160
python -m unittest -v
```

合成示例预期检出 3 处，细长线为干扰项。运行 python test_detect.py 可重新生成 demo.png 并测试。

![合成图标注结果](results/demo.png.marked.png)

## 实际图片

```bash
python detect.py weld.jpg -o output
python detect.py photos --mode bright --low 6 --high 40 --contrast 22 -o batch
```

支持单张或目录第一层 PNG、JPEG、BMP、TIF/TIFF，按 8 位灰度分析。高位深图建议先调整窗宽窗位导出。输出目录默认 results，同名结果会覆盖。每张图生成红圈编号 PNG 和 CSV，包含编号、原图左上角起算的中心坐标、等面积直径、轮廓面积和圆度。长度单位为像素，面积单位为平方像素。零检出时仅有表头。

- 默认检查整图。建议用 --roi X Y W H 指定焊缝左上角和宽高，避开边缘及标记。
- 默认 dark 检出暗孔，反色底片或亮孔使用 --mode bright。
- --low 和 --high 为等面积直径范围，默认 5 到 50 像素。上限同时控制背景平滑尺度。
- --contrast 默认 18，表示与局部背景的灰度差阈值。弱对比漏检可调低，纹理误报可调高。

仅用合成图验证。反光、焊纹和夹渣可能误报，相连或不规则气孔可能漏检。表面照片无法显示不可见的内部气孔。请用同设备、同倍率的人工标注样本校准并复核，不可单独用于焊缝验收。
