# songyuan kernel

本文件记录 Redmi K100 Pro Max（`songyuan`，SM8850 / Adreno 840v2）在 `hackios-xnu-kernel` 仓库的内核适配进展与过程（截至 2026-12-14 暂停）。

## 已完成并验证

1. **MiniSandbox `type 1`（Mach）扩展支持**：
   - 文件：`xnu/files/bsd/kern/kern_minisandbox_extension.inc`、`tools/tests/minisandbox-extension.fixture.c`。
   - 过程：针对 `extensionkitservice` 在沙盒扩展发放阶段触发 `type 1 flags 0x30000` `ENOTSUP` 的问题，补充 `MINISANDBOX_EXTENSION_TYPE_MACH`（`1`）的 targeted 与 untargeted 处理，并在 `minisandbox_extension_consume` 增加 `extension->vnode != NULLVP` 保护。
   - 验证：`python3 hackios-xnu-kernel/tools/tests/test-minisandbox-issue.py` 通过全部 348 项合约检查；实机日志确认 `extensionkitservice` 的 `type 1 flags 0x30000` `ENOTSUP` 错误已清零。

2. **MiniAMFI PosterKit 宿主 Entitlements 注入**：
   - 文件：`xnu/files/libkern/amfi/miniamfi_entitlements.cpp`。
   - 过程：针对 `PosterBoard` / `SpringBoard` 缺少 `com.apple.extensionkit.host.extension-point-identifiers` 导致的 `Host with PID is missing entitlements` 与 `[discovery] Cannot run query`，在 XML 与 DER 权限处理中为持有 `com.apple.runningboard.posterkit.host` 或 `com.apple.springboard.*` 的进程自动补充/追加 `com.apple.posterkit.provider`。
   - 验证：实机日志确认 `Host with PID is missing entitlements`、`Bootstrapping failed` 与 `[discovery] Cannot run query` 消失，`PosterBoard` 可原生发现扩展。

3. **显示与 GPU 基线**：
   - `MiniIOMobileFramebuffer.cpp`（支持 `1..240` Hz）与 `MiniFramebufferPacing.inc`（支持 `24..480` Hz）已支持 `185 Hz` 刷新率，实机日志确认 `IOMFBDisplayRefresh: 185 Hz (frames paced at 185: fb_hz)`。

## 遗留与注意

- 构建目录 `local/builds/runtime/xnu-src/xnu-12377.121.6/bsd/kern/kern_proc.c` 中存在 `CS_OPS_DER_ENTITLEMENTS_BLOB` 优先返回 `OSEntitlements_get_transmuted` 的局部修改，尚未导出到 `xnu26/patches/`。
- 目前已按用户要求暂停 HakiOS 线继续调试，保留当前可用内核构建与基线。
