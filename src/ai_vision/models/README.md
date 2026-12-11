# YOLO model

The node uses the NCNN export by default. The expected layout is:

`open_hand_yolov8n_ncnn_model/best_ncnn_model/`

The inner `best_ncnn_model/` directory must contain `model.ncnn.param`,
`model.ncnn.bin`, and `metadata.yaml`. The metadata/model must define a class
named exactly `open_hand`.

You can keep the original PyTorch weights here too, named
`open_hand_yolov8n.pt`. To use them instead, pass the file as `model_path`:

```bash
ros2 launch ai_vision vision_pipeline.launch.py \
  model_path:=/path/to/open_hand_yolov8n.pt
```

The package declares `ultralytics`, `ncnn`, and `mediapipe>=0.10.30` in its
Python installation requirements. Rebuild the package after copying the model
so its files are installed into the package share directory.
