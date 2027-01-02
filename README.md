# UniXNU-dijun — macOS 27.3 on Xiaomi 15S Pro (`dijun` / XRING O1)

[![Platform](https://img.shields.io/badge/Device-Xiaomi%2015S%20Pro%20(dijun)-orange)]()
[![SoC](https://img.shields.io/badge/SoC-Xiaomi%20XRING%20O1%20(O2S)-blue)]()
[![OS](https://img.shields.io/badge/macOS-27.3%20(26C5035r%20arm64e)-black)]()
[![License](https://img.shields.io/badge/License-BSD--2--Clause--Patent-green)](LICENSE)

小米 15S Pro（代号 **`dijun` / `O2S` / `25042PN24C`**，玄戒 **XRING O1** 10 核 3 集群 AMP + **16 GiB LPDDR5T** + **Immortalis-G925 MC16** GPU）的 **macOS 27.3 (`26C5035r`, arm64e, 16 KiB 页)** UniXNU 设备仓、全套原生驱动源码、补丁、状态栏助手 (`DijunStatus.app` v1.1 含 macOS 内 OTA 更新引擎) 与构建工具集（当前实机基线：**Boot 6g**）。

> **免责声明 / Legal Notice**  
> 本仓库及 GitHub Releases 外置适配包 (`O1-macOSPack-dijun`) 仅包含自主编写与开源协议下的驱动源码、设备树、补丁、构建脚本及开源编译产物，**不包含**任何 Apple 闭源系统文件（IPSW / DMG / kernelcache / kext）、小米专有硬件固件（`.bin` / `.wmfw` / `.fw` / `.ta`）、超声波指纹出厂校准数据（`reefs.bin`）或个人设备三码/密钥。用户需自行从官方渠道或本机 Android 分区只读提取所需系统镜像与专有固件。

---

## 核心特性与硬件适配状态（Boot 6g 实机基线）

| 模块 | 状态 | 实机验证详情 |
| --- | :---: | --- |
| **多系统引导 (Project Silicium UEFI v84)** | ✅ | 集成 `UniXNU.efi` + `DarwinBoot.efi` 于 [Mu-XringO1](https://github.com/ayyy7128/Mu-XringO1)，与 Windows 11 / Android HyperOS / Linux 共存，支持 **O1 多系统一键部署工具** (`o1_macospack_v1`) 与 macOS 内一键 OTA 更新 (`DijunStatus.app` v1.1) |
| **XNU 27.3 内核、10 核 AMP & 11.81 GiB 内存** | ✅ | 10 核 SMP + 24 MHz 时基、16 GiB LPDDR5T Bank 1 连续可用 **11.81 GiB** (`owned_memory_size=0x2F4000000`，完全避开 `0xC0000000..0xFFFFFFFF` MMIO)、`0xA0040000` RAMOOPS 崩溃日志 |
| **UFS 4.1 持久化存储（零改 GPT）** | ✅ | 动态匹配 LUN2 (`sdc`) 独立分区 (`unixnu` / `linux`) + 6 层硬件写围栏 (`JinghuShngPartition.h`) + `SHNGROOT v2` 锚定槽与持久化 APFS Data，支持围栏化 ESP Wi-Fi OTA 刷写 |
| **1440×3200 120Hz 竖屏 OLED** | ✅ | RT (`pri=81`) DPU TBU 零拷贝直出、14-bit DBV 原生亮度调节、SensorHub 光线传感器 (`ALS`)、瞬态保帧防闪屏 |
| **Immortalis-G925 MC16 GPU (`NativeMaliMetalV2`)** | ⚠️ | WindowServer、桌面、Safari、常规应用 120Hz 硬件加速流畅，TILER_OOM 动态 Chunk 扩容、AFBC 16×16、CSF 硬件复位自愈；源码已同步 `UniXNU-jinghu` v1.0.9 **Stage 2O 跨进程 IOSurface 同步（防黑壁纸/闪屏）+ Stage 2P-r2 唯一 CSG 槽位优先级（防登录风暴 `blk=0x5` 死锁）+ Mali KMD V28**（待 Linux/macOS 环境重编 `kernel.macho` 与 `NativeMaliMetalV2.bundle` 打包发布） |
| **VC9000D 4K 10-bit 硬件视频解码** | ✅ | H.264 / HEVC 8-bit & 10-bit 4K 硬解，空闲自动下电 |
| **MT6639 Wi-Fi 7 & 蓝牙 (`UART3 4Mbps`)** | ✅ | PCIe1 MT6639 Wi-Fi 7 (`en0 IOBuiltin/IOPrimaryInterface`) + `/dev/cu.BLTH` Type-0 `bluetoothd` |
| **Synaptics S3910P 多点触控、锁屏/桌面虚拟键盘 & 物理按键** | ✅ | SPI 触控原生 HID、屏下指纹圆区 (`(720, 2502)`, `r=195px`) 内核级 FOD 触摸拦截门控、LoginWindow 锁屏与 Aqua 桌面自动弹出原生辅助功能虚拟键盘 (`dijun-login-kb` + `dijun-desktop-kb-watch.sh`)、SPMI 电源/音量键与硬件 RTC |
| **原生 Apple Touch ID（Goodix 超声波屏下指纹）** | ✅ | 完整逆向并实现 Goodix Pacific/Tokyo 超声波 TEE/SPI 协议 + `UsAlgo::updateBase` 空屏基线 + `dijun-biometricd` + `MinimalAppleACM` Policy 1/2 + `DijunFodOverlay.swift` 青/绿光环浮层；实机支持贴膜环境下录入指纹与锁屏解锁 |
| **双扬声器 Halo DSP & 音频** | ✅ | HiFi5 ADSP + 2× Halo DSP 功放 + `ShengAudio.driver` HAL |
| **USB-C Host (xHCI) & 快充 / 电池遥测** | ✅ | DWC3 xHCI Host + SC6601A PD / SC8577 电荷泵互锁 + 电量计遥测；USB-C DP Alt-Mode (`DijunDp.cpp`) 默认安全待命 |
| **SensorHub 传感器 & 6 核 NPU 遥测** | ✅ | SensorHub (ALS / 加速度 / 陀螺仪) 遥测；VIP9000 NanoQI MP6 NPU Stage 3 只读遥测 (`1.2 GHz`, SMC + vring 自检) 接入 `DijunStatus.app` |
| **Xiaomi 15S Pro 硬件助手 (`DijunStatus.app` v1.1)** | ✅ | 菜单栏与竖/横屏自适应监测面板（CPU/GPU/NPU/电池快充/无线/超声波指纹/音频/SensorHub），内置 **「系统更新 (OTA)」** 面板（自动检查 GitHub Release、本地选包、全量 SHA-256 + Mach-O 门禁校验、100% 回读验证直写 ESP） |

---

## 一键部署与 macOS 内 OTA 更新

### 方式 A：使用「O1 多系统一键部署工具」首次安装 / 跨版本保留数据升级（全自动零手工）
1. 在「O1 多系统一键部署工具」中选择小米 15S Pro（`dijun`），工具会自动从本仓库 **[GitHub Releases](https://github.com/ayyy7128/UniXNU-dijun/releases)** 拉取最新版 **`O1-macOSPack-dijun-27.3_26C5035r-vX.Y.Z.zip`**（遵循 `o1_macospack_v1` 规范）；
2. 自备苹果官方 `UniversalMac_27.3_26C5035r_Restore.ipsw`（或由工具自动生成 `SHNGROOT`）；
3. 部署过程中，一键工具会自动从您本机 Android 只读提取全部所需专有固件与超声波指纹资产至 ESP（零闭源合规，公开包绝不包含）：
   - Mali GPU (`mali_csffw.bin`) 与 MT6639 Wi-Fi 7 / 蓝牙固件（`/vendor/firmware/`）；
   - Goodix 超声波指纹 TA (`gf_ta.ta`，`/odm/mitee/ta/a734ee00-*.ta`)；
   - 本机出厂超声波校准数据（将 `/mnt/vendor/persist/data/` 只读打包为 JFFS v1 `dijun_reefs_factory.bin`，贴膜亦可直接录入）；
4. 首次进入 macOS 时，`kernel.macho.gpuaddon` 会自动释放 `Library/` 守护组件，随后 `org.unixnu.dijun-esp-bootstrap.pl` 自动完成：
   - 解压 `DijunStatus.app` 与系统浮层、以 `0600` 权限校验导入 `gf_ta.ta` 及出厂校准 `reefs.bin`（已录入指纹不会被覆盖）并热重启 `biometrickitd`；
   - **导入核验通过后立即自动清理 ESP 上的临时暂存文件**（`gf_ta.ta`、`dijun_reefs_factory.bin`、`o1-system-overlay.tar`、`oobe-seed-manifest.json`），释放 ESP 空间并避免校准文件滞留明文分区；
   - 同时兼容后续 **WoA (Windows on ARM)** 侧在 `ESP:\EFI\UniXNU\Firmware\` 写入更新固件与 `sync_manifest.json`（`o1_esp_sync_v1`），切回 macOS 后自动导入核验并清理 ESP！

### 方式 B：已在 macOS 27.3 内直接一键 OTA 更新
1. 打开状态栏 **DijunStatus**（v1.1+）→ 切换到 **「系统更新 (OTA)」** 标签页（或菜单栏 **`⌘U`**）；
2. 点击 **「检查更新」** 自动检测本仓库最新 Release，或点击 **「选择本地包」** 导入 `O1-macOSPack-dijun-*.zip`；
3. 内置 `dijun_ota_updater.pl` 引擎会自动执行：
   - 硬件锁校验（严格锁定 `XiaoMi,Xring_o1-o2s`，拦截非 `dijun` 机型包）；
   - `o1_macospack_v1` 清单 + `SHA256SUMS.txt` 逐文件完整校验 + `kernel.macho` arm64e 头部 (`@0x8=0xc0000002`, `@0x8008=0xc0000002`) 门禁；
   - 同 `os_build` (`27.3_26C5035r`) 安全门禁（跨 macOS 大版本自动拦截并引导使用一键工具保数据升级）；
   - 动态识别 4096B FAT32 ESP (`FAT1==FAT2`)，外科手术式合并 `unixnu.toml`（保留本机 `[storage]` 动态 LBA，剔除 `data-reset`），所有载荷写入后 100% SHA-256 回读核验并同步更新 `system_overlay`。

---

## 已知问题（Known Issues）

1. **GPU 渲染局限**：与同 SoC 的 `UniXNU-jinghu` 共享 `NativeMaliMetalV2` / Mesa Panfrost Valhall 栈，常规桌面与软件流畅，但部分依赖 Apple 私有 VFX / VectorKit 管线的系统应用（如天气 VFX、地图 3D 视图）仍有渲染异常，欢迎社区共同排查。
2. **无物理 SEP 限制**：非苹果硬件缺少物理 SEP，内核保持 `vmm-present=1` 并对部分进程做真机隐藏；BAA 硬件证明不可用。
3. **USB-C DP 外接输出与 NPU 推理**：USB-C DP Alt-Mode 与 VIP9000 NPU Stage 4/5 NNRT 计算仍在持续开发中。

---

## 仓库目录结构

```text
UniXNU-dijun/
├── board.toml                         # UniXNU Format 2 板级定义 (dijun / O2S)
├── feeds.toml                         # 上游 SoC (xring-o1) 与 NativeMaliMetal 依赖锁定
├── porting.toml                       # UniXNU 官方端口适配进度记录 (schema_version = 1)
├── unixnu.lock                        # 上游组件 commit 锁文件
├── configs/
│   ├── dijun_macos_defconfig          # macOS 27.3 defconfig
│   └── unixnu.toml.example            # Boot 6g 启动配置模板 (含动态 [storage] 占位符)
├── dts/
│   └── dijun.dts                      # Xiaomi 15S Pro (O2S) 16 GiB 内存映射与外设设备树
├── drivers/                           # 板级原生驱动源码
│   ├── DijunAudio/                    # HiFi5 ADSP + 双扬声器 Halo DSP
│   ├── DijunDisplay/                  # 1440x3200 OLED 背光、DVFS 性能调度、USB-C DP
│   ├── DijunPower/                    # 电池/快充、按键/RTC、超声波指纹桥接、SensorHub、NPU、摄像头、HID
│   ├── DijunStubs/                    # 板级符号桥接
│   ├── DijunTouch/                    # Synaptics S3910P SPI 多点触控 + 屏下 FOD 拦截门控
│   ├── DijunUsb/                      # DWC3 xHCI Host + SC660X DRP + SC8577 互锁
│   ├── JinghuBt/                      # MT6639 UART3 蓝牙与 /dev/cu.BLTH
│   ├── JinghuRamOverlay/              # 内存覆盖层辅助
│   ├── JinghuVdec/                    # VC9000D 硬件视频解码桥接
│   ├── JinghuWifi/                    # MT6639 Wi-Fi 7 NVRAM 与 PCIe 胶水层
│   ├── MinimalAppleACM/               # 原生 Apple ACM / Touch ID Policy 1 & 2 (KofN)
│   ├── NativeMaliMetal/               # macOS 27.3 Metal v2 ObjC++ 封装
│   ├── XringMaliCsf/                  # Mali-G925 CSF 内核态驱动与硬件自动复位自愈
│   └── XringUfs/                      # 6 层围栏化 UFS 存储驱动
├── package/                           # 源码级根绑定与 DPU TBU/心跳服务 (DijunSourceStorage.cpp)
├── patches/
│   ├── xnu/                           # XNU 26C5035r 补丁序列
│   └── upstream/                      # 相对上游仓库的完整 diff 补丁
├── scripts/
│   ├── fp/                            # 原生超声波 Touch ID (jinghu_biometricd.m, jinghu_goodix_bridge.c, DijunFodOverlay.swift)
│   ├── od/                            # OpenDirectory / iconservicesagent / nehelper 自愈守护与 LoginWindow/Aqua 锁屏+桌面虚拟键盘 (dijun_login_kb.c, dijun-desktop-kb-watch.sh)
│   └── status/                        # Xiaomi 15S Pro 硬件助手 (DijunStatus.swift v1.1) 与 OTA 引擎 (dijun_ota_updater.pl)
└── tools/                             # 交叉构建、打包、UEFI 合成、TrustCache 与 OTA 辅助脚本
```

---

## 致谢（Credits）

- **[UniXNU](https://github.com/UniXNU)** — 非苹果 ARM64e 设备运行 XNU / macOS 的核心框架、工具链与 `porting.toml` 生态
- **[liang1228](https://github.com/liang1228)** — `UniXNU-xring-o1-common` 与 `NativeMaliMetal` 开创性适配
- **[UniXNU-jinghu](https://github.com/ayyy7128/UniXNU-jinghu)** — 同 SoC 小米平板 7 Ultra macOS 27.3 已验收基线
- **[Project Silicium / Mu-XringO1](https://github.com/ayyy7128/Mu-XringO1)** — 多系统 ARM64 UEFI 底座
- **[Mesa Panfrost](https://mesa3d.org/)** — Valhall 着色器编译器与硬件描述符定义

---

## 开源协议

本项目采用 **[BSD-2-Clause-Patent](LICENSE)** 协议开源。
