# RTK-program

[English](README.md) · 简体中文

RTK-program 可处理 GNSS 观测文件和接收机实时数据。使用 C++17 命令行工具可以批量解算，使用 Windows 桌面控制台可以配置基站和流动站、监测解状态并查看轨迹。

- 读取 RINEX 3 文件、NovAtel OEM 二进制文件和 TCP 数据流。
- 支持 GPS、北斗和 Galileo 的静态与动态解算。
- 提供单点定位、伪距双差和载波相位 RTK。RTK 使用扩展卡尔曼滤波器估计浮点解，再进行整周模糊度固定。

## 在 Windows 上构建

将 CMake 3.20 及以上版本、MSYS2 UCRT64 GCC 和 MinGW Make 加入 PATH。在仓库根目录打开 PowerShell 7，运行以下命令。引导脚本按[依赖清单](third_party/dependencies.lock.json)下载并校验依赖。

```powershell
./tools/bootstrap-deps.ps1
cmake --preset ucrt64-release
cmake --build --preset ucrt64-release
$cli = "./build/ucrt64-release/bin/rtk_cli.exe"
& $cli --self-check
New-Item -ItemType Directory -Force config, data, outputs
```

## 解算静态基线

将以下配置保存为 `config/static.json`。示例使用两台 Leica 接收机以 1 Hz 采集 GPS 观测数据。将两站观测文件和广播星历文件放入 `data/`。配置中的相对路径以 JSON 文件所在目录为起点。

示例坐标位于赤道上。运行前请填入实测的基站天线参考点地心地固坐标（ECEF，单位为米），并按观测记录填写测站信息、接收机组合和采样间隔。

```json
{
  "schema_version": 1,
  "estimator": "gps_float_ekf",
  "mode": "static",
  "receiver_pair_class": "leica_leica",
  "systems": ["G"],
  "sample_interval_s": 1,
  "reset_gap_s": 10,
  "navigation_policy": "postprocess",
  "input": {
    "base": "../data/base.rnx",
    "rover": "../data/rover.rnx",
    "navigation": ["../data/nav.rnx"]
  },
  "base_station": {
    "station": "BASE",
    "ecef_m": [6378137, 0, 0],
    "frame": "WGS84",
    "coordinate_epoch_year": 2026,
    "coordinate_source": "example",
    "receiver": "example",
    "antenna": "example",
    "reference": "antenna_reference_point"
  },
  "ambiguity": {"enabled": true, "allow_single_constellation": true},
  "output": {"solution_file": "../outputs/solution.jsonl", "format": "jsonl"}
}
```

示例使用只含 GPS 星历的导航文件。如果使用的混合导航文件还包含北斗星历，请先[生成北斗轨道分类表](#北斗轨道分类)，再在 `input` 中添加 `"bds_orbit_catalog": "bds.txt"`。

按顺序检查配置、核对输入文件路径并启动解算。

```powershell
& $cli check-config --config config/static.json
& $cli validate-config --config config/static.json
& $cli solve --config config/static.json
```

`outputs/solution.jsonl` 每行记录一个历元。`status` 表示解状态，`position_ecef_m` 给出位置坐标，`fix_reason` 记录模糊度固定判定原因。再次运行时请更换输出文件名。

## 桌面控制台

构建命令行工具后，安装 Node.js 22 和 npm，运行以下命令。在 `desktop/` 下执行 `npm run package` 可将 Windows 应用打包到 `desktop/out/`。

```powershell
Push-Location desktop
npm ci
npm run dev
Pop-Location
```

进行实时 RTK 解算时，将两站输入均设为 NovAtel OEM 二进制 TCP 数据流，填写接收机地址、端口和基站坐标。

## 北斗轨道分类

将 [IGS / DLR](https://files.igs.org/pub/station/general/igs_satellite_metadata.snx) 卫星元数据保存为 `data/metadata.snx`，按观测时段生成轨道分类表，再将 `input.bds_orbit_catalog` 设为 `"bds.txt"`。日期采用 GPS 时间，结束日期当天不计入时段。

```powershell
python tools/prepare_orbit_catalog.py data/metadata.snx config/bds.txt --window-start 2025-01-01 --window-end 2026-01-01
```

## 轨迹可视化

在 Python 3.10 或更高版本的虚拟环境中运行以下命令，生成图表、JSON 报告和可交互的 HTML 轨迹。可追加 `--reference-ecef X Y Z` 指定已知参考点，计算东、北、天三个方向的偏移量，单位为米。

```powershell
python -m pip install -r tools/visualization/requirements.txt
python tools/visualization/visualize_rtk.py outputs/solution.jsonl --output-dir outputs/plots
```

## 许可证

RTK-program 采用 [MIT 许可证](LICENSE)。构建依赖为 [Eigen](https://eigen.tuxfamily.org/) (MPL-2.0) 和 [nlohmann/json](https://github.com/nlohmann/json) (MIT)。桌面端与 Python 依赖各自沿用原许可证。IGS 卫星元数据按提供方的使用条款使用。
