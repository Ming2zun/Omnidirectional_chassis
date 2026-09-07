# 参与开发

请先阅读根目录 README，使用 Node.js 24、pnpm 11.19.0 和冻结锁文件安装。ROS 目标环境为 Ubuntu 22.04 / Humble。

- 网页修改运行 `pnpm test`、`pnpm exec tsc --noEmit --incremental false` 和 `pnpm build`。
- 控制/定位修改运行 Python 测试和相关闭环回放，说明是否验证过真实 ROS 节点通信。
- 新增传感器或坐标转换须说明话题、消息类型、frame_id、时间戳和单位。
- 避免在功能代码中写入本机绝对路径；生成数据放入被忽略的 outputs 或 log 目录。
- 不提交依赖目录、录包、密钥或未获许可的素材/第三方源码。
- PR 说明具体问题、行为变化、验证结果及尚未验证的部分。不要把未标定仿真结果描述为实车性能。

如需浏览器验收，可在仓库根目录安装可选测试工具：`npm install --prefix linux-tools playwright`，然后按照 Playwright 的提示安装浏览器；可选目录不提交。浏览器检查脚本位于 simworld/scripts，默认使用 /tmp/simworld-browsers 作为浏览器缓存（可用 PLAYWRIGHT_BROWSERS_PATH 覆盖）。
