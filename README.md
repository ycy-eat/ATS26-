# ATS27赛季战队的源码
1.备注好自己的兵种代码
2.上传时最好附加一份使用手册为其他人阅读提供便捷

## ATS-26 赛季哨兵上场代码

本仓库现已上传 2026 赛季哨兵上场代码，包含以下三套 Keil MDK-ARM 工程：

- 底盘：`Chassis - 底盘/Chassis退导航/MDK-ARM/PROJECT.uvprojx`
- 云台：`gimbal - 云台/MDK-ARM/PROJECT.uvprojx`
- 导航云台：`gimbal  - 导航/MDK-ARM/PROJECT.uvprojx`

使用 Keil MDK-ARM 打开对应的 `PROJECT.uvprojx` 即可。仓库保留了源码、工程文件、必要的 ARM 算法库和调参记录；`OBJ/`、`*.o`、`*.crf`、`*.axf`、`*.hex` 等编译产物不入库，首次编译时会自动重新生成。
