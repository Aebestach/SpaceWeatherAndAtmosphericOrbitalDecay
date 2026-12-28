# Space Weather And Atmospheric Orbital Decay
# 空间天气与大气轨道衰减

<div align="center">

<img src="https://imgur.com/2bk9Zad.jpg" alt="Banner"/>

[![License](https://img.shields.io/github/license/Aebestach/SpaceWeatherAndAtmosphericOrbitalDecay)](LICENSE)
[![Release](https://img.shields.io/github/v/release/Aebestach/SpaceWeatherAndAtmosphericOrbitalDecay)](https://github.com/Aebestach/SpaceWeatherAndAtmosphericOrbitalDecay/releases)

[English](README.md) | [中文](README_CN.md)

</div>

---

## 简介 | Introduction

**Space Weather And Atmospheric Orbital Decay (SWAOD)** 是一款为 **Kerbal Space Program (KSP)** 设计的模组，旨在引入真实的轨道衰减机制。

原版游戏中，飞船在真空中永远不会受到阻力影响。本模组改变了这一点：它模拟了高层大气对飞船的持续阻力，并与 **Kerbalism** 集成，模拟太阳风暴期间因大气膨胀导致的剧烈轨道衰减。

<div align="center">
    <img src="https://imgur.com/n6RjwUC.jpg" alt="UI Screenshot" width="600" />
</div>

## 功能特性 | Features

*   **自然轨道衰减**
    *   模拟高层大气/外逸层中未加载和加载飞船的大气阻力。
    *   有效清理轨道碎片，防止低轨道垃圾永久滞留。
    *   **真实物理模拟**：根据飞船面质比与实时大气密度，通过能量/角动量损失推导 `a`、`e` 的变化；高偏心轨道在近地点大气弧段自适应采样。
    *   外逸层密度采用指数标高外推；轨道演化与阻力积分基于上述物理模型。

*   **太阳风暴效应** (需要 Kerbalism)
    *   仅在安装 Kerbalism 且载具处于太阳风暴时启用。
    *   风暴作为**额外大气拖曳倍率**并入统一阻力模型，模拟太阳活动导致的大气膨胀。
    *   仅对有大气天体的在轨载具生效。

*   **实时监控 UI**
    *   提供控制面板监控在轨/次轨载具的状态。
    *   实时查看远/近地点轨道高度、衰减状态及**远/近地点的预计再入时间**。
    *   支持按状态筛选飞船列表。

*   **智能预警系统**
    *   当载具首次再入大气层和载具自动销毁开始时发送通知。

## 依赖项 | Dependencies

*   **Click Through Blocker**
    *   本模组 UI 所必需。

*   **Kerbalism** (可选)
    *   *推荐安装*：以获得完整的太阳风暴衰减体验。
    *   *如果不安装*：本模组仍可作为独立的“自然大气衰减”模组运行。
    *   模组会在运行时自动检测 Kerbalism，无需手动选择或替换不同版本的 DLL。

## 兼容性 | Compatibility

*   ✅ **星球包 (Planet Packs)**: 理论上兼容所有星球包。
*   ❌ **Principia**: 不支持。

## 安装说明 | Installation

1.  下载 [最新版本 (Latest Release)](https://github.com/Aebestach/SpaceWeatherAndAtmosphericOrbitalDecay/releases)。
2.  将 `GameData` 文件夹解压到您的 KSP 安装目录中：
    *   `Kerbal Space Program/GameData/SpaceWeatherAndAtmosphericOrbitalDecay/`
3.  确保已安装 **Click Through Blocker**（必需）。
4.  **Kerbalism** 为可选依赖：模组会在运行时自动检测。安装了 Kerbalism 时启用太阳风暴衰减；未安装时仍可使用自然大气衰减，无需任何额外操作。

## 使用指南 | Usage

### 快捷键
*   **打开/关闭 UI**：`Alt + Q`

### 界面功能
*   **监控列表**：列出所有在轨飞船及其状态。
*   **筛选器**：
    *   `Stable` (稳定)
    *   `Natural` (自然衰减)
    *   `Storm` (风暴衰减)
*   **配置面板**：开启调试模式后，点击「显示配置」可查看衰减参数、为新存档保存默认值或导出大气诊断日志。

### 注意事项
*   UI 中显示的再入时间为估算值，与实际衰减共用同一套阻力模型；高偏心轨道按近/远地点衰减速率逐步积分估算。
*   长时间高倍速、载具质量变化，以及**已加载**载具采用沿速度方向的简化阻力施加方式，可能造成估算与实际轨道之间的差异。

## 配置 | Configuration

按存档的选项位于 **难度设置 → 空间天气与大气轨道衰减**（创建或编辑存档时）。鼠标悬停各项可查看说明。

### 在新存档中复用衰减参数

要复用当前生涯的参数，在模组的常规难度设置里启用调试模式，打开 **Alt + Q → 显示配置 → 将当前衰减设置保存为新存档默认值**，再确认「覆盖 Settings.cfg」。SWAOD 会写入 14 项衰减设置，原文件备份为 `Settings.cfg.bak`。KSP 会缓存难度预设，请重启游戏后再创建新存档。

也可以在关闭游戏后编辑 `GameData/SpaceWeatherAndAtmosphericOrbitalDecay/PluginData/Settings.cfg`。首次使用时，若文件不存在，SWAOD 会从[示例文件](GameData/SpaceWeatherAndAtmosphericOrbitalDecay/PluginData/Settings.cfg.example)复制一份。去掉所需参数前的 `//` 即可，也可以直接放入旧版的 `ORBITAL_DECAY` 配置文件。下面的示例只修改自然衰减倍率。

```cfg
ORBITAL_DECAY
{
    naturalDecayMultiplier = 1.125
}
```

每项参数优先使用存档中已有的值，缺失时依次读取 `PluginData`、游戏数据库中的旧版 `ORBITAL_DECAY` 配置和内置默认值。请使用英文小数点，取值范围见示例文件。平时调整滑块只影响当前存档。界面缩放、快捷键和调试选项仍按存档保存。

## 公共 API | Public API

其他模组可通过 `SpaceWeatherAndAtmosphericOrbitalDecay.OrbitalDecayApi` 读取 SWAOD 的衰减节奏估算：

| 方法 | 用途 |
| :--- | :--- |
| `TryEstimateStationKeepingCadence(Vessel, 目标Ap, 目标Pe, 容差%, out estimate)` | 飞行中已发射载具的估算；仅在安装 Kerbalism 且该载具处于太阳风暴时，结果会包含风暴增强的大气拖曳衰减。 |
| `TryEstimateStationKeepingCadenceForOrbit(CelestialBody, 目标Ap, 目标Pe, 容差%, 质量, out estimate)` | VAB/装配规划，无 `Vessel` 实例；仅按目标轨道自然衰减估算（不含风暴）。 |
| `TryEstimateCurrentDecayRates(Vessel, out rates)` | 查询载具当前瞬时衰减率；同样仅在 Kerbalism 风暴进行时包含风暴增强。 |

上述接口均返回只读估算结果，不会修改载具轨道。`StationKeepingEstimate` 与 `CurrentDecayRates` 包含到达容差带所需时间、综合衰减速率、`DaDt`/`DeDt`/`PeriapsisDaDt`/`ApoapsisDaDt`、是否风暴估算、容差掉高，以及恢复该掉高的预计 delta-v（`CurrentDecayRates` 不含容差相关字段）。风暴衰减作为大气拖曳增强倍率并入统一阻力模型。[Orbital Keeper](https://github.com/Aebestach/OrbitalKeeper) 的寿命估算与 VAB 规划功能使用这些接口。

## 致谢 | Credits

*   感谢 **Gemini 3 Pro** 对本 Mod 开发的协助。
