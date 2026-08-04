#pragma once

#include "yolov8.h"

// The bundled model detects only tennis balls. rknn_model_zoo defaults this
// value to the 80 COCO classes and defines it unconditionally in postprocess.h.
#undef OBJ_CLASS_NUM
#define OBJ_CLASS_NUM 1
