[basic]
type = axmodel
model_npu = changdi_yolo11_npu.axmodel
model_vnpu = changdi_yolo11_vnpu.axmodel

[extra]
model_type = yolo11
type = detector
input_type = rgb
input_cache = true
output_cache = true
input_cache_flush = false
output_cache_inval = true
labels = purple_zone, black_boundary
mean = 0, 0, 0
scale = 0.00392156862745098, 0.00392156862745098, 0.00392156862745098
