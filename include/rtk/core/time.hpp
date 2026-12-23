#pragma once

// 时间模块的公共入口。具体类型保留在 gnss_time.hpp 中，便于协议适配器
// 在适当场景下包含更窄的头文件。
#include "rtk/core/gnss_time.hpp"
#include "rtk/core/time_system.hpp"
