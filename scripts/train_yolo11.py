"""
YOLO11 检测训练脚本（无关键点）
用法:
  python3 scripts/train_yolo11.py --data data.yaml --epochs 300 --batch 16
"""

import argparse


def main():
    parser = argparse.ArgumentParser(description="训练 YOLO11 检测模型")
    parser.add_argument("--data", required=True, help="data.yaml 路径")
    parser.add_argument("--model", default="yolo11n.pt", help="预训练权重 (yolo11n.pt)")
    parser.add_argument("--epochs", type=int, default=300, help="训练轮数")
    parser.add_argument("--batch", type=int, default=16, help="batch size")
    parser.add_argument("--imgsz", type=int, default=640, help="输入图像尺寸")
    parser.add_argument("--device", default="0", help="GPU 设备")
    parser.add_argument("--workers", type=int, default=8, help="数据加载线程数")
    parser.add_argument("--lr0", type=float, default=0.01, help="初始学习率")
    parser.add_argument("--name", default="train", help="实验名称 (保存到 runs/detect/<name>)")
    parser.add_argument("--patience", type=int, default=50, help="早停耐心值")
    parser.add_argument("--resume", action="store_true", help="恢复上次训练")
    parser.add_argument("--close-mosaic", type=int, default=10, help="最后N轮关闭mosaic增强")
    args = parser.parse_args()

    from ultralytics import YOLO

    model = YOLO(args.model)

    results = model.train(
        data=args.data,
        epochs=args.epochs,
        batch=args.batch,
        imgsz=args.imgsz,
        device=args.device,
        workers=args.workers,
        lr0=args.lr0,
        name=args.name,
        patience=args.patience,
        resume=args.resume,
        close_mosaic=args.close_mosaic,
        degrees=15.0,
        translate=0.1,
        scale=0.5,
        shear=0.0,
        perspective=0.0001,
        flipud=0.0,
        fliplr=0.5,
        mosaic=1.0,
        mixup=0.1,
        hsv_h=0.015,
        hsv_s=0.7,
        hsv_v=0.4,
        optimizer="auto",
        save=True,
        save_period=10,
    )

    print(f"训练完成, 最佳权重: {results.save_dir}/weights/best.pt")


if __name__ == "__main__":
    main()
