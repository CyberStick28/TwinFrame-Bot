# 固件源码

## C3 下体

在 ESP-IDF 环境进入 c3。把 main/local_wifi.h.example 复制为 main/local_wifi.h，填写独立的 12 至 63 字节热点口令。示例留空，未配置时构建会失败。这个头文件已排除在 Git 之外。

    idf.py set-target esp32c3
    idf.py build

从 main/main.c 查看入口，网页在 main/web，电机、测距和保护逻辑分别在 motor_control.c、range_diag.c 和 guard_service.cpp。热点只用于隔离的本地调试，勿暴露到公网。未标定前保持驱动轮架空。

## S3 上体

基于 [xiaozhi-esp32 v2.6.0 源码基线](https://github.com/78/xiaozhi-esp32/tree/64fce182127080bcb7854c13206dc37a60ccd217)。使用单独检出的上游工作副本，对照 s3/main 合入同路径的板型、应用和构建配置。目标 esp32s3，板型 desktop-xiaozhi-s3。建议使用 ESP-IDF release/v6.1。

此目录用于阅读和移植，尚未验证可单独编译。保护提示音未分发。合入前需自行提供同名 Ogg Opus 文件，放在 main/boards/desktop-xiaozhi-s3/sounds 目录，文件名为 xz_guard_front.ogg、xz_guard_rear.ogg、xz_guard_fault.ogg、xz_guard_unlocked.ogg 和 xz_guard_unsafe.ogg。上游联网、激活和云端服务仍需使用者自行配置。

## 第三方来源

- [小智 ESP32](s3/LICENSE) 及其原有文件头
- [VL53L0X 组件](c3/components/vl53l0x/LICENSE)，内部传感器驱动保留各文件原始声明
- [PAJ7620](s3/main/boards/desktop-xiaozhi-s3/third_party/LICENSE)
