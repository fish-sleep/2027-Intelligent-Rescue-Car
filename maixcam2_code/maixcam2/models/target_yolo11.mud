[basic]
type = axmodel
model_npu = target_yolo11_npu.axmodel
model_vnpu = target_yolo11_vnpu.axmodel

[extra]
model_type = yolo11
type = detector
input_type = rgb
input_cache = true
output_cache = true
input_cache_flush = false
output_cache_inval = true
labels = ordinary_supply, core_supply, casualty, hazard
mean = 0, 0, 0
scale = 0.00392156862745098, 0.00392156862745098, 0.00392156862745098
