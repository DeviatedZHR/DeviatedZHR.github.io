# 张皓然 · Haoran Zhang

哈尔滨工业大学（威海）机器人工程本科生，主要关注嵌入式运动控制、轮腿机器人与机械臂遥操作。

[首页](https://deviatedzhr.github.io/) · [项目](https://deviatedzhr.github.io/projects.html) · [技术笔记](https://deviatedzhr.github.io/notes.html) · [博客](https://deviatedzhr.github.io/blog.html) · [公开简历](cv/cv.pdf)

## 公开资料

- [个人简介与项目经历](profile.md) · [技能](skills.md) · [时间线](timeline.md)
- [四轮足机器人控制文档](files/quadruped_vmc_position/README.md)
- [Go2 步态控制与 CPG-RL 复现](files/go2/cpg-rl.md) · [仿真回放](files/go2/rollout.webm) · [位移记录](files/go2/trajectory.csv)
- [旋转倒立摆学习笔记](files/rl_pendulum_cylinder/RL_强化学习详解.md)
- [AI 阅读索引](llms.txt) · [RSS](feed.xml) · [站点地图](sitemap.xml)

## 本地维护

网页为预生成的静态 HTML。直接打开 `index.html` 即可阅读，GitHub Pages 不需要额外的服务器。部分插图、附件、外部视频和微信文章需要联网，第三方平台可能要求登录。

使用 Node.js 22.13 或更高版本，推荐 Node.js 24。在仓库根目录运行以下命令。

```sh
npm install
npm run build
npm run pdf
npm test
```

PDF 和自动检查使用已安装的 Chrome。使用 Edge 时可将环境变量 `BROWSER_CHANNEL` 设为 `msedge`。生成器只处理仓库内经过审核的 Markdown，支持代码、表格和 MathML 公式。

| 修改内容 | 来源 |
| --- | --- |
| 简介、经历、技能、项目和站内笔记目录 | [tools/content.cjs](tools/content.cjs) |
| 导航、页面结构、公开档案导出和订阅 | [tools/build.cjs](tools/build.cjs) |
| 技术文档与博客正文 | [files](files/)、[notes](notes/) 和 [blog](blog/) |
| 微信和赛事链接 | [tools/build.cjs](tools/build.cjs)、[tools/external.cjs](tools/external.cjs)、[tools/matches.json](tools/matches.json) |
| 页面样式和交互 | [css/style.css](css/style.css)、[assets/site.js](assets/site.js)、[assets/leg.js](assets/leg.js) |

改动源文件后再生成 HTML 和简历。新增文章时同步登记索引与订阅日期。不要直接维护生成的 HTML。交互图用两根等长连杆的简化几何关系绘制，尺寸仅用于演示。

## 站内文档与外部资源

[完整形态技术方案](notes/rm-full-scheme.md)、[轮腿 VMC 控制设计](notes/wheel-vmc-design.md)、三篇四足分析和两篇电控培训文档来自语雀导出的 Markdown。构建时将公式转为 MathML，正文和公式可离线阅读。插图和附件仍需联网，导出时未保留地址的嵌入内容已在正文标注。

Go2 三段回放采用随机种子 42，对应 100 Hz 轨迹和 25 fps 视频。另有 15 组同条件测试，见 [对照脚本](files/go2/compare_go2.py) 和 [逐次数据](files/go2/go2.csv)。原训练工程和策略权重未随站点分发。

旋转倒立摆的 [实验包](files/rl_pendulum_cylinder/experiment.zip) 包含两版权重和 LQR 对照。解压后运行 `python compare_balance.py` 可复测。两页实验表由 [生成器](tools/experiments.cjs) 从 CSV 计算，轨迹和视频需要同时更新。

此仓库全部公开。请仅提交已审核的公开内容，不放入原始简历、令牌、内部工程、个人工作档案或实验原始记录。
