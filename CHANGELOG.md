# Tawami `alpha v0.2.2` 更新日志 / Release Notes

## 中文

### 🆕 v0.2.2 更新内容

- **Minecraft 原生图形界面**：按 `F7` 或输入 `/tawami menu` 打开 Tawami 菜单，使用 Minecraft 自带 UI API 实现。生成车辆、车漆颜色、变速箱/驾驶辅助、灯光、调试开关、手柄设置和碰撞软硬全部集成到界面中，界面文字跟随游戏语言自动切换中文/英文，原有命令全部保留。
- **碰撞软硬调节**：新增“碰撞软硬”滑块（0.5x–2.0x，默认 1.0x 为 BeamNG 原始梁参数），只调整车身梁的塑性屈服阈值，让碰撞更容易/更难产生永久变形（溃缩），不改变弹性弹簧和阻尼，因此不会影响正常悬挂软硬与操控；`config/tawami.json` 新增 `collision.softness`、`collision.relaxation`（接触松弛）和 `collision.plasticRelaxation`（塑性松弛），Debug 页也提供两个松弛滑块。
- **速度表 HUD**：新增参考 BeamNG 风格的圆形转速/速度表（默认更大），包含 0 到红线的转速刻度、指针、中央挡位显示、大号 KM/H 数字速度，以及 LC/TCR/ABS 装饰指示。可在菜单的“界面 / HUD”页开关速度表，并用滑块自由调整 X/Y 位置与大小，设置保存到 `config/tawami.json` 的 `hud` 字段。
- **第一人称座椅位置自由调整**：坐在 Tawami 车辆中按 `F9`（或输入 `/tawami seat on`）进入座椅调整模式：`W/S` 前后、`A/D` 左右、`PageUp/PageDown` 上下，按住 `Shift` 可精细微调，再按 `F9`（或 `/tawami seat off`）退出并自动保存。调整期间驾驶输入会被屏蔽；偏移按车辆系列（车架名，如 `sunburst2`）分别保存到 `config/tawami.json` 的 `seatOffsets`，每种车型打开第一人称视角时自动读取。菜单“界面 / HUD”页可开关调整模式、查看当前偏移并重置本车型座椅位置；`/tawami seat` 查看当前偏移，`/tawami seat reset` 重置本车型偏移。
- **车辆缩略图预览**：菜单“生成 / Spawn”页新增车辆卡片，显示所选车辆与配置自带的预览图（读取资产包内 `vehicles/<系列>/<配置名>.jpg/png`，缺失时依次回退到 `default.*`、`thumb.*`、`preview.*` 与 `<系列>.jpg/png`，都没有时显示占位框），缩略图切换车辆/配置后即时更新并带 LRU 纹理缓存。预览图（资产包内多为 JPEG）改用 Java 自带的 ImageIO 解码并预先缩放为 136×76 图标后上传为动态纹理（Minecraft 自带的 `NativeImage.read` 会以 “Bad PNG Signature” 拒绝 JPEG）。该页还支持用鼠标滚轮（按住 `Shift` 滚轮切换配置）以及方向键 `←/→` 切换车辆、`↑/↓` 切换配置。窄窗口下自动回退为原来的单列布局。
- **车轮高速旋转修复**：渲染插值改为绕车轴旋转插值，修复高转速下车轮不断胀缩/抽搐。
- **第一人称座椅镜头**：驾驶员眼点高度重新下调。
- **其他已包含的更新**：行驶镜头晃动与回正、第三人称追尾镜头抬高、`/spawnvehicle` 可选车漆颜色（颜色名或 `#RRGGBB`）、机盖/尾箱门锁扣撑开与拉紧力、互动按钮靠近时的柔和渐显微光（不再显示线框，调试线框仍可通过 `/tawami debug handles on` 开启）。

## English

### 🆕 New in v0.2.2

- **Minecraft-native GUI**: Press `F7` or run `/tawami menu` to open the Tawami menu built with Minecraft's UI API. Vehicle spawning, paint color, transmission/driving assists, lights, debug toggles, gamepad settings and collision softness are all integrated; UI text follows the game language (Chinese for zh_* languages, English otherwise), and all existing commands remain available.
- **Collision softness**: New "Collision Softness" slider (0.5x–2.0x, default 1.0x keeps the authored BeamNG beam response) scales only the plastic yield threshold of non-wheel body beams for easier/harder crash crumple; elastic spring/damping rates stay untouched so normal suspension ride is unaffected. `collision.softness`, `collision.relaxation` (contact relaxation) and `collision.plasticRelaxation` (plastic relaxation) are available in `config/tawami.json`, with the relaxation sliders also on the Debug page.
- **Speedometer HUD**: Added a larger BeamNG-inspired circular tachometer/speedometer with an RPM scale and redline, needle, central gear display, large KM/H readout, and decorative LC/TCR/ABS indicators. Toggle it and freely adjust its X/Y position and size with sliders on the menu's HUD page; settings are saved under `hud` in `config/tawami.json`.
- **Free first-person seat adjustment**: While seated in a Tawami vehicle press `F9` (or run `/tawami seat on`) to enter seat adjust mode: `W/S` moves forward/back, `A/D` left/right, `PageUp/PageDown` up/down, hold `Shift` for fine steps, and press `F9` (or `/tawami seat off`) again to finish and save. Driving inputs are suppressed while adjusting. Offsets are saved per vehicle series (root part name, e.g. `sunburst2`) under `seatOffsets` in `config/tawami.json` and applied automatically when entering first person in that vehicle. The menu's HUD page can toggle the mode, show the current offset and reset the seat for the current vehicle; `/tawami seat` prints the current offset and `/tawami seat reset` clears it.
- **Vehicle thumbnail preview**: The Spawn page now shows a vehicle card with the preview image bundled in the asset pack for the selected vehicle/config (`vehicles/<series>/<config>.jpg/png`, falling back to `default.*`, `thumb.*`, `preview.*` and `<series>.jpg/png`, or a placeholder box when none exists). Previews (most asset-pack files are JPEG) are now decoded with Java's built-in ImageIO and pre-scaled to a 136×76 icon before being uploaded as a dynamic texture — Minecraft's own `NativeImage.read` rejects JPEGs with "Bad PNG Signature". The preview updates as you change vehicle/config and textures are kept in a small LRU cache. The page also supports mouse wheel (hold `Shift` for configs) and arrow keys `←/→` for vehicles and `↑/↓` for configs. Narrow windows fall back to the previous single-column layout.
- **High-RPM wheel fix**: Render interpolation now rotates wheel nodes around the axle, stopping the high-speed wheel pulsing/twitching.
- **First-person seat camera**: Driver eye height lowered.
- **Other included updates**: driving camera shake and auto recenter, raised third-person chase camera, optional paint color for `/spawnvehicle` (color name or `#RRGGBB`), hood/trunk latch opening and closing forces, and smooth proximity glow for latch interaction buttons (no wireframe in normal mode; debug wireframes remain available via `/tawami debug handles on`).
