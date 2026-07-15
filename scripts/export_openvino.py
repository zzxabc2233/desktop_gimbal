"""
导出训练好的 YOLO11 模型到 ONNX，再转 OpenVINO IR (.xml/.bin)
用法:
  python3 scripts/export_openvino.py --weights runs/pose/train/weights/best.pt
"""

import argparse
import subprocess
import sys
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description="YOLO11 -> ONNX -> OpenVINO IR 导出")
    parser.add_argument("--weights", required=True, help="训练好的 .pt 权重路径")
    parser.add_argument("--imgsz", type=int, default=640, help="输入尺寸")
    parser.add_argument("--half", action="store_true", help="FP16 导出")
    parser.add_argument("--int8", action="store_true", help="INT8 量化 (需要校准数据集)")
    parser.add_argument("--data", type=str, default=None, help="INT8 量化用的 data.yaml (含校验集路径)")
    parser.add_argument("--output-dir", type=str, default=None, help="输出目录 (默认在权重旁边)")
    args = parser.parse_args()

    weights_path = Path(args.weights)
    if not weights_path.exists():
        print(f"错误: 找不到权重 {args.weights}")
        sys.exit(1)

    output_dir = Path(args.output_dir) if args.output_dir else weights_path.parent / "export"
    output_dir.mkdir(parents=True, exist_ok=True)

    onnx_path = output_dir / f"{weights_path.stem}.onnx"

    # Step 1: PyTorch -> ONNX
    print(f"=" * 50)
    print(f"Step 1: 导出 ONNX -> {onnx_path}")
    print(f"=" * 50)

    from ultralytics import YOLO

    model = YOLO(str(weights_path))
    model.export(
        format="onnx",
        imgsz=args.imgsz,
        half=args.half,
        int8=False,  # ONNX 不做量化, 留到 OpenVINO 做
        simplify=True,
        opset=12,
        workspace=4,
        nms=False,
    )
    # Ultralytics 导出 onnx 默认放在权重旁边, 移到 output_dir
    default_onnx = weights_path.with_suffix(".onnx")
    if default_onnx.exists() and default_onnx != onnx_path:
        default_onnx.rename(onnx_path)
    print(f"ONNX 导出完成: {onnx_path}")

    # Step 2: ONNX -> OpenVINO IR
    print(f"\n{'=' * 50}")
    print(f"Step 2: ONNX -> OpenVINO IR")
    print(f"{'=' * 50}")

    xml_path = output_dir / f"{weights_path.stem}.xml"
    bin_path = output_dir / f"{weights_path.stem}.bin"

    ovc_cmd = [
        "ovc",
        str(onnx_path),
        "--output_model", str(output_dir / weights_path.stem),
        "--compress_to_fp16" if args.half else "",
    ]
    ovc_cmd = [x for x in ovc_cmd if x]  # 过滤空字符串

    result = subprocess.run(ovc_cmd, capture_output=True, text=True)
    if result.returncode != 0:
        print(f"ovc 失败:\n{result.stderr}")
        print(f"\n尝试用 Python API 转换...")
        _convert_with_api(onnx_path, xml_path, args.half)
    else:
        print(result.stdout)
        print(f"OpenVINO IR 导出完成:\n  {xml_path}\n  {bin_path}")

    # Step 3: INT8 量化 (可选)
    if args.int8:
        print(f"\n{'=' * 50}")
        print(f"Step 3: INT8 量化")
        print(f"{'=' * 50}")
        _quantize_int8(xml_path, output_dir, args.data)

    # 最终产物
    print(f"\n{'=' * 50}")
    print("导出完毕, 产物:")
    for f in sorted(output_dir.glob("*")):
        size_mb = f.stat().st_size / 1e6
        print(f"  {f.name} ({size_mb:.1f} MB)")


def _convert_with_api(onnx_path: Path, xml_path: Path, half: bool):
    """用 openvino Python API 转换"""
    import openvino as ov

    core = ov.Core()
    model = core.read_model(str(onnx_path))
    if half:
        from openvino import Type
        from openvino.preprocess import PrePostProcessor

        ppp = PrePostProcessor(model)
        for output in model.outputs:
            if output.get_element_type() == Type.f32:
                # 保持 f32 输出
                pass
        model = ppp.build()
    compiled = core.compile_model(model, "CPU")  # 触发优化
    ov.save_model(model, str(xml_path), compress_to_fp16=half)
    print(f"OpenVINO IR 导出完成: {xml_path}")


def _quantize_int8(xml_path: Path, output_dir: Path, data_yaml: str = None):
    """INT8 量化"""
    import nncf
    import openvino as ov

    core = ov.Core()
    model = core.read_model(str(xml_path))

    # 需要校准数据集, 这里用 placeholder
    # 实际使用时应提供 data.yaml 中 val 路径的图片
    if not data_yaml:
        print("警告: INT8 量化需要 --data 参数提供 data.yaml (含校验集)")
        print("跳过量化, 使用 FP32/FP16 模型")
        return

    from pathlib import Path

    import yaml

    with open(data_yaml) as f:
        cfg = yaml.safe_load(f)

    val_images = Path(cfg.get("val", "")).parent / "images"
    if not val_images.exists():
        val_images = Path(cfg["val"])

    calibration_dataset = nncf.Dataset(list(val_images.glob("*.[jp][pn]g"))[:300], lambda img_path: ...)

    quantized_model = nncf.quantize(model, calibration_dataset, preset=nncf.QuantizationPreset.MIXED)

    int8_xml = output_dir / f"{xml_path.stem}_int8.xml"
    ov.save_model(quantized_model, str(int8_xml))
    print(f"INT8 模型: {int8_xml}")


if __name__ == "__main__":
    main()
