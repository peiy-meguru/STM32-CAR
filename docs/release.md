# 公开源码发布

发布包只包含 Git 标签中受跟踪且通过隐私检查的源码。仓库 `.gitignore` 默认忽略文件；本地 SDK、构建树、记录样本、实验导出、私有备注和仓库外文件不会进入发布包。当前发布版本为 `v0.12.2`，CMake 与 Python 包版本必须一致。

推送 `vMAJOR.MINOR.PATCH` 标签后，`.github/workflows/release.yml` 会先在 Ubuntu、Windows 和 macOS 上构建并运行主机测试，再执行静态分析、Python 检查和消费者安装测试。所有检查成功后，工作流使用 `tools/release.py` 生成源码 ZIP，计算并验证 SHA-256，并创建公开 GitHub Release，附上 ZIP 和 `.sha256` 文件。已有的草稿会在补齐附件后发布；已发布的版本会校验附件并让重跑保持幂等。

工具拒绝未提交改动、与当前提交不一致的标签、与项目版本不一致的标签、异常路径及固件二进制/密钥类文件。归档目标必须是尚不存在且位于仓库目录之外的 `.zip` 文件。手动检查当前版本可运行：

```sh
python tools/release.py --tag v0.12.2 --output ../dist/trail-v0.12.2.zip
```

发布前确保 GitHub 仓库允许 Actions 使用 `GITHUB_TOKEN` 写入仓库内容（Release job 声明 `contents: write`）。将版本提交和标签推送到 GitHub 后即可触发发布，例如：

```sh
git push origin main v0.12.2
```

此流程发布经过隐私筛选的源码包，不构建或附加 MCU 固件二进制。
