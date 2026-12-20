# Tawami `alpha v0.2.2` 更新日志 / Release Notes

## 中文

### 🆕 v0.2.2 新增内容

- **Minecraft 原生图形界面**：按 `F7` 或输入 `/tawami menu` 打开 Tawami 菜单，使用 Minecraft 自带 UI API 实现。生成车辆、车漆颜色、变速箱/驾驶辅助、灯光、调试开关、手柄设置和碰撞软硬全部集成到界面中，界面文字跟随游戏语言自动切换中文/英文，原有命令全部保留。
- **碰撞软硬调节**：新增“碰撞软硬”滑块（0.5x–2.0x，默认 1.0x 为 BeamNG 原始梁参数），只调整车身梁的塑性屈服阈值，让碰撞更容易/更难产生永久变形（溃缩），不改变弹性弹簧和阻尼，因此不会影响正常悬挂软硬与操控；`config/tawami.json` 新增 `collision.softness`、`collision.relaxation`（接触松弛）和 `collision.plasticRelaxation`（塑性松弛），Debug 页也提供两个松弛滑块。
- **车轮高速旋转修复**：渲染插值改为绕车轴旋转插值，修复高转速下车轮不断胀缩/抽搐。
- **第一人称座椅镜头**：驾驶员眼点高度重新下调。
- **其余 v0.2.1 内容**：行驶镜头晃动与回正、第三人称追尾镜头抬高、车漆颜色、机盖/尾箱锁扣撑开/拉紧力、互动按钮渐显微光。

以下为此前 alpha v0.2 的六项主要功能说明。

这次更新带来六个新功能，下面逐项说明。

### 🔋 新功能 ①：纯电动力总成

车辆可以纯电驱动了！新增电机解算（扭矩曲线、转速、惯量、直驱差速器与半轴），默认 D 挡。带电池 SOC、动能回收（放电效率 0.92、回收 0.65，松油门回收 45% 最大扭矩，刹车 100% 回收）、低电量提示。

### 💡 新功能 ②：完整灯光系统

新增灯光解析与状态机：大灯、远近光、转向、双闪（0.72 秒周期）、刹车、倒挡、点火、雾灯、日行灯、仪表背光全部动态点亮。

灯光操作单独分配按键：

- `U`：大灯
- `,`（`<`）：左转向
- `.`（`>`）：右转向
- `;`（`:`）：双闪
- `'`（`"`）：雾灯

可在 `config/tawami.json` 的 `input` 里自定义。

### ✨ 新功能 ③：车灯 HUD

HUD 新增 `Lights: OFF/LOW/HIGH`、`L/R/HAZ`、`BRAKE`、`REV`、`FOG`；电车额外显示电机转速与电量条。

### 📱 新功能 ④：安卓 / 低配 OpenGL 兼容渲染

GL 低于 3.2 时自动切 CPU 蒙皮（权重、法向、形变基公式与 GPU 版一致），贴图自动降级 `GL_RGBA8`，着色器切到不依赖光照贴图的 emissive 通道。手机直接进，不用外挂渲染器，不黑车、不塌原点。

### 🌐 新功能 ⑤：多人同步

现在你可以与你的伙伴一起联机玩碰碰车了！联机时你能看到别人的车在动、灯在闪。

### 🎮 新功能 ⑥：手柄驾驶

新增 Xbox 与 PS4/DS4 两套映射，DS4 被识别为普通手柄时自动走原生轴回退、L2/R2 自动基线校准。可开关手柄、调死区、逐功能改键，键鼠与手柄同时可用。

### ⚠️ 目前的边界

驾驶者掉线保留最后状态；车门、引擎盖开合与增压压力暂未同步，无法确保 PS4 手柄是否可用，灯光无法打亮周围。

### 声明

- 原模组 BeamCraft，因版权问题改名为 Tawami。
- 本 Mod 无任何抄袭 BeamNG Lua。

---

## English

### 🆕 New in v0.2.2

- **Minecraft-native GUI**: Press `F7` or run `/tawami menu` to open the Tawami menu built with Minecraft's UI API. Vehicle spawning, paint color, transmission/driving assists, lights, debug toggles, gamepad settings and collision softness are all integrated; UI text follows the game language (Chinese for zh_* languages, English otherwise), and all existing commands remain available.
- **Collision softness**: New "Collision Softness" slider (0.5x–2.0x, default 1.0x keeps the authored BeamNG beam response) scales only the plastic yield threshold of non-wheel body beams for easier/harder crash crumple; elastic spring/damping rates stay untouched so normal suspension ride is unaffected. `collision.softness`, `collision.relaxation` (contact relaxation) and `collision.plasticRelaxation` (plastic relaxation) are available in `config/tawami.json`, with the relaxation sliders also on the Debug page.
- **High-RPM wheel fix**: Render interpolation now rotates wheel nodes around the axle, stopping the high-speed wheel pulsing/twitching.
- **First-person seat camera**: Driver eye height lowered.
- **Earlier v0.2.1 content**: driving camera shake/recenter, raised third-person chase camera, paint colors, hood/trunk coupler open/close forces, and smooth latch-button glow.

The six main features from alpha v0.2 are described below.

This update brings six new features, explained one by one below.

### 🔋 New Feature ①: Pure Electric Powertrain

Vehicles can now be driven purely by electric power! Added an electric motor solver (torque curve, RPM, inertia, direct-drive differential and half-shafts), defaulting to D gear. Includes battery SOC, regenerative braking (discharge efficiency 0.92, regen efficiency 0.65; lifting off the throttle recovers 45% of maximum torque, braking recovers 100%), and low-battery warnings.

### 💡 New Feature ②: Complete Lighting System

Added lighting parsing and a state machine: headlights, low/high beams, turn signals, hazard lights (0.72 s cycle), brake lights, reverse lights, ignition, fog lights, daytime running lights, and instrument backlight all light up dynamically.

Lighting controls have dedicated keys:

- `U`: Headlights
- `,` (`<`): Left turn signal
- `.` (`>`): Right turn signal
- `;` (`:`): Hazard lights
- `'` (`"`): Fog lights

These can be customized under `input` in `config/tawami.json`.

### ✨ New Feature ③: Vehicle Light HUD

The HUD now shows `Lights: OFF/LOW/HIGH`, `L/R/HAZ`, `BRAKE`, `REV`, `FOG`; electric vehicles additionally show motor RPM and a battery bar.

### 📱 New Feature ④: Android / Low-end OpenGL Compatible Rendering

Below GL 3.2 it automatically switches to CPU skinning (weights, normals, and deform-basis formulas match the GPU version), texture upload falls back to `GL_RGBA8`, and the shader switches to an emissive channel that does not depend on the lightmap. Phones can join directly without an external renderer — no black vehicles, no meshes collapsing to the origin.

### 🌐 New Feature ⑤: Multiplayer Sync

Now you can play bumper cars online with your friends! In multiplayer you can see other players' vehicles moving and their lights flashing.

### 🎮 New Feature ⑥: Gamepad Driving

Added Xbox and PS4/DS4 mappings. When a DS4 is recognized as a regular gamepad, it automatically uses the raw-axis fallback with automatic L2/R2 baseline calibration. Gamepad can be toggled on/off, deadzones adjusted, and each function rebound; keyboard/mouse and gamepad work at the same time.

### ⚠️ Current Boundaries

If the driver disconnects, the last state is kept; door and hood latch open/close state and boost pressure are not synced yet; PS4 controller availability cannot be guaranteed; lights do not illuminate the surroundings.

### Declarations

- The original mod BeamCraft was renamed Tawami due to copyright issues.
- This mod does not copy any BeamNG Lua.
