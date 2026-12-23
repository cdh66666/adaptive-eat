# AdaptiveEat · 智能辅助进食设备

[![AdaptiveEat 总装：从左侧肘关节、前臂托架到右侧腕部机构](docs/images/cover.png)](docs/preview.stl)

**[旋转查看总装](docs/preview.stl)　·　[两页使用手册](docs/manual.pdf)　·　[总装 STEP](cad/01_总装/辅助进食系统最终.step)　·　[17 项物料](docs/BOM.csv)　·　[固件源码](firmware/AdaptiveEat_1204_5s_wifi)**

这是一套需要使用者主动配合的进食辅助装置。肘关节带动小臂往返于碗和嘴边，前臂与腕部配合调整勺子的姿态。**勺子停在嘴边时，使用者需要主动轻抬小臂取食。** 完成一轮后装置回到手肘位，下一口需再次触发。

> [!WARNING]
> 佩戴时正面朝上。首次使用或换碗后，先用空勺离身试跑，确认路径、限位及急停有效。暂停会保持位置，不等于卸力。调整前扶住前臂，确认「急停卸力」成功后再摆臂；出现卡滞或卸力未确认时断电，切勿硬掰。

## 从哪里开始

| 想做什么 | 对应资料 |
| :-- | :-- |
| 连接手机、设定位置、排查卡滞 | [使用手册 PDF](docs/manual.pdf) · [离线 HTML](docs/manual.html) |
| 看尺寸或修改结构 | [总装](cad/01_总装) · [7 份独立 STEP](cad/02_独立分件) · [垫高块与碗 STL](cad/03_垫高块与碗) |
| 核对器件和数量 | [在线物料表](docs/BOM.csv) · [下载 Excel](docs/BOM.xlsx) |
| 查看运行记录 | [日志回放页](logs/index.html) · [原始日志与 CSV](logs) |

在 GitHub 点 **Code → Download ZIP** 下载当前分支。解压后双击 `docs/manual.html` 或 `logs/index.html`，无需连接设备。在线三维预览使用简化网格，颜色仅用于区分零件；测量、加工和装配请使用原尺寸 STEP，不能将整机预览 STL 直接送印。

## 一次进食，如何操作

<table><tr><td width="32%" valign="top"><img src="docs/images/ready.png" alt="手机待机保平与三点设定界面"></td><td width="36%" valign="top">

**01　连接**  
手机连接 AdaptiveEat 热点，使用本机配置的口令。关掉移动数据，浏览器访问 `http://192.168.4.1/`，检查状态与实时步数。

**02　设点**  
确认卸力后，依次保存手肘位、碗位和嘴位。手肘位预留余量，嘴位停在嘴边前方。扶好小臂后恢复保平。

**03　取食**  
确认待机保平，点「开始吃一次」。到嘴边轻抬小臂；需要中止时使用急停。右图为锁定状态示例，排障后再恢复。

</td><td width="32%" valign="top"><img src="docs/images/stop.png" alt="急停锁定及恢复保平界面"></td></tr></table>

界面来自随包资料，步数仅为示例，请勿直接照抄。下方两页可点击放大。

| 连接与设点 | 进食与排障 |
| :--: | :--: |
| [![手册第一页](docs/images/manual-1.png)](docs/images/manual-1.png) | [![手册第二页](docs/images/manual-2.png)](docs/images/manual-2.png) |

## 结构与控制

| [掌托](cad/02_独立分件/12.17掌托.step) | [法兰与齿轮前端](cad/02_独立分件/12.17法兰与齿轮前端.step) | [前臂外壳](cad/02_独立分件/12.18前臂外壳.step) |
| :--: | :--: | :--: |
| ![掌托](docs/images/palm.png) | ![传动齿轮](docs/images/gear.png) | ![前臂外壳](docs/images/forearm.png) |

| 模块 | 随包设计 | 核对要点 |
| :-- | :-- | :-- |
| 控制与供电 | ESP32-C3 SuperMini、2S 电池、可调降压模块 | 接线前核对输出电压、极性与开关；2S 不代表所有模块可直连电池 |
| 总线舵机 | ID 1 肘部屈伸、ID 2 前臂旋转、ID 3 腕部保平 | 物料表注明肘部 C001、前臂和腕部 C046；与源码头注释简写有差异，采购前核对实物 |
| 总线通信 | Lygion U2，UART1，1 Mbps | 主控 RX GPIO20、TX GPIO21，按转接板实际标注复核 |
| 姿态反馈 | 两块 MPU6050，I²C 400 kHz | SDA GPIO8、SCL GPIO9；勺座 `0x68`、前臂 `0x69` |
| 机身按键 | GPIO7 | 区分暂停、继续与急停卸力 |

### 开发入口

打开 [Arduino 主程序](firmware/AdaptiveEat_1204_5s_wifi/AdaptiveEat_1204_5s_wifi.ino)，同目录包含 [手机页面与接口](firmware/AdaptiveEat_1204_5s_wifi/wifi_portal.h)。在本机将 `local_config.example.h` 复制为 `local_config.h`，设置独立的 8–63 位可打印 ASCII 热点口令，不提交本机配置。公开版不提供预置口令或已烧录固件。

源码开头仍有旧的「5 秒自动开始」描述，12-22 手册描述的是单次触发，当前源码有 `triggerEatOnce()` 和单轮结束逻辑。请先在离身条件下核对实际固件的上电、暂停和复位行为，不能把文档当作实机验证结果。

### 如何读日志

[连续记录 · 336 条](logs/stream.csv) 适合对照勺座、前臂角度与三个关节的目标步数；[水平样本 · 14 条](logs/horizontal.csv) 和 [USB 样本 · 9 条](logs/usb.csv) 用于对照静态读数。目标步数不是关节实测位置，样本也不能证明佩戴安全或临床效果。

---

资料版本 **2026-12-22** · 公开整理版。以随包最终两页手册替换旧索引内嵌说明；去除热点口令及个人元数据。源码和机械设计按提供的版本归档，不含后续手机界面改版。
