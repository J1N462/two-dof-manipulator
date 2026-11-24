"""
06_train_yolo.py — 불 검출 YOLO 학습 + ONNX 변환 (학습 컴퓨터에서만: pip install ultralytics)

처음 학습
  python 06_train_yolo.py --data dataset/yolo/ds_xxx/data.yaml --name fire_v1

장소가 바뀌었을 때 (예전 모델에서 이어서 학습 = 파인튜닝, 빠르고 적은 사진으로 됨)
  python 06_train_yolo.py --data dataset/yolo/demo_hall_adapt/data.yaml --base models/fire_v1/best.pt \
                          --name fire_v2_demo_hall --epochs 40

결과를 바로 쓰기 (config/fire_model.yaml의 model_path를 이 모델로 바꿈)
  ... --activate

Colab에서
  1) 이 폴더(turret_tools)와 dataset/yolo/<이름> 폴더를 zip으로 올리고 풀기
  2) !pip install ultralytics
  3) !python 06_train_yolo.py --data dataset/yolo/<이름>/data.yaml --name fire_v1 --device 0
  4) models/fire_v1/ 폴더를 내려받아 로봇 컴퓨터의 turret_tools/models/에 넣기

결과: models/<name>/best.pt, fire.onnx, train_info.yaml, (선택) fire_openvino_model/
※ 이 스크립트는 ultralytics가 설치된 환경에서 처음 실행할 때 동작을 꼭 확인할 것 (제작 환경에서는 설치 불가로 실행 시험 못 함)
"""
import argparse
import os
import shutil
import tempfile
import time

import yaml

import common


def fixed_data_yaml(data_path):
    """다른 컴퓨터(Colab 등)로 옮기면 data.yaml의 path가 틀리므로 yaml이 있는 폴더로 고친 임시본을 만듦"""
    d = yaml.safe_load(open(data_path, encoding="utf-8"))
    root = os.path.dirname(os.path.abspath(data_path))
    if not os.path.isdir(str(d.get("path", ""))):
        d["path"] = root
        tmp = os.path.join(tempfile.gettempdir(), f"data_{int(time.time())}.yaml")
        yaml.safe_dump(d, open(tmp, "w", encoding="utf-8"), allow_unicode=True)
        print("data.yaml 경로를 현재 위치로 고쳐서 사용:", root)
        return tmp, d
    return data_path, d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--name", required=True, help="모델 이름 (예: fire_v1)")
    ap.add_argument("--base", default="yolo11n.pt", help="시작 가중치: yolo11n.pt(처음) 또는 예전 best.pt(장소 적응)")
    ap.add_argument("--epochs", type=int, default=None, help="기본: 처음 100, 이어서 학습 40")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=16, help="메모리 부족하면 8")
    ap.add_argument("--device", default=None, help="0(GPU) 또는 cpu. 기본은 자동")
    ap.add_argument("--patience", type=int, default=20, help="이만큼 좋아지지 않으면 일찍 멈춤")
    ap.add_argument("--openvino", action="store_true", help="Intel CPU용 OpenVINO도 내보내기")
    ap.add_argument("--activate", action="store_true", help="학습 후 config/fire_model.yaml이 이 모델을 쓰게 함")
    a = ap.parse_args()

    try:
        from ultralytics import YOLO
    except ImportError:
        raise SystemExit("ultralytics가 없음: pip install ultralytics (학습 컴퓨터/Colab에서)")

    finetune = a.base != "yolo11n.pt"
    epochs = a.epochs or (40 if finetune else 100)
    data_path, data = fixed_data_yaml(a.data)
    out = common.path("models", a.name)
    os.makedirs(out, exist_ok=True)

    model = YOLO(a.base)
    t0 = time.time()
    # 증강: 색(hsv_h)은 약하게 — 불은 색이 중요해서 색을 크게 바꾸면 빨간 물체와 헷갈리기 쉬움
    model.train(data=data_path, epochs=epochs, imgsz=a.imgsz, batch=a.batch, device=a.device,
                patience=a.patience, project=common.path("models", "_runs"), name=a.name, exist_ok=True,
                hsv_h=0.005, hsv_s=0.5, hsv_v=0.4, degrees=5, translate=0.1, scale=0.5, fliplr=0.5,
                mosaic=1.0, close_mosaic=10, lr0=0.002 if finetune else 0.01, plots=True)
    run_dir = common.path("models", "_runs", a.name)
    best = os.path.join(run_dir, "weights", "best.pt")
    shutil.copy2(best, os.path.join(out, "best.pt"))

    # 시험 세트 점수
    m = YOLO(best)
    test = m.val(data=data_path, split="test", imgsz=a.imgsz, device=a.device, plots=False)
    # ONNX (torch 없이 추론용)
    onnx = m.export(format="onnx", imgsz=a.imgsz, opset=12, simplify=True, dynamic=False)
    shutil.copy2(onnx, os.path.join(out, "fire.onnx"))
    if a.openvino:
        ov = m.export(format="openvino", imgsz=a.imgsz)
        dst = os.path.join(out, "fire_openvino_model")
        if os.path.exists(dst):
            shutil.rmtree(dst)
        shutil.copytree(ov, dst)

    info = {"name": a.name, "date": time.strftime("%Y-%m-%d %H:%M"), "data": os.path.abspath(a.data),
            "base": a.base, "finetune": finetune, "epochs": epochs, "imgsz": a.imgsz,
            "train_minutes": round((time.time() - t0) / 60, 1),
            "test_mAP50": round(float(test.box.map50), 4), "test_mAP50_95": round(float(test.box.map), 4),
            "test_precision": round(float(test.box.mp), 4), "test_recall": round(float(test.box.mr), 4),
            "classes": data["names"]}
    yaml.safe_dump(info, open(os.path.join(out, "train_info.yaml"), "w", encoding="utf-8"), allow_unicode=True)
    print("\n학습 끝:", out)
    for k in ("test_mAP50", "test_precision", "test_recall", "train_minutes"):
        print(f"  {k}: {info[k]}")
    print("학습 곡선·혼동행렬:", run_dir)

    if a.activate:
        cfg = common.load_yaml("fire_model.yaml")
        cfg["model_path"] = f"models/{a.name}/fire.onnx"
        common.save_yaml("fire_model.yaml", cfg)
        print("config/fire_model.yaml → 이 모델 사용")
    print("다음: python 07_eval_detector.py --model", os.path.join("models", a.name, "fire.onnx"),
          "--data", a.data, " (임계값 정하기 + 오탐 확인)")


if __name__ == "__main__":
    main()
