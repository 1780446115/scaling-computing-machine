# esp32-relay r5 — 乐校通 BLE 水控中转固件（三版合并）

```
乐校通 App ──BLE──▶ ESP32（外设，广播成 003-003112）──BLE──▶ 真表 00:0E:0B:0E:80:21
```

## 这一版从哪来

| 块 | 取自 | 理由 |
|---|---|---|
| `relay.c` | 第三版（最优） | API 基本干净、MTU-3 双向守卫、10s 退避、广播载荷用目标 MAC、`RELAY_SET_MAC` 前置 |
| `patch.c/h` | 第三版 | 校验覆盖「除校验字段外全部字节」（支持帧中间校验）+ 标准向量单测 |
| `tests/test_patch.c` | 第三版 | PC 单测：全部模式 + 8 种校验标准向量 + 回滚 |
| `tools/*` | 第二版 | `#RAW` 解析容空格、锚点/区间/余额语义 |
| `README.md` | 本方合并 | 阶段一操作单 + 失败对照 + 结算链路 + 锚点 + 红线 |

### 本版对第三版做的 6 处修正

| # | 原写法 | 修正 | 不改的后果 |
|---|---|---|---|
| 1 | `esp_attr_control_t{.response_type = …}` | `.auto_rsp = …` | 编不过（字段名不存在） |
| 2 | `attr_max_len = 6`（FFE1） | `512` | App 写 20B 帧被协议栈直接拒掉，**阶段二零帧** |
| 3 | `esp_iface_mac_addr_set(mac, ESP_MAC_BT)` | `(ESP_MAC_BT, mac)` | 参数序反，编不过 |
| 4 | 广播载荷 MAC 用本机 BD_ADDR | 默认用 `s_target_bda`（`RELAY_ADV_MAC_FROM_TARGET 1`） | App 设备列表按载荷 MAC 匹配，可能不出现 |
| 5 | 占位常量 `WM-0001` / `AA:BB:…` | `003-003112` / `00:0E:0B:0E:80:21` | 扫到也连不上 |
| 6 | FFE1 值初值 `00 01 02 03 04 05` | 目标 MAC 6 字节 | Read 回来的 MAC 不对 |
| 7 | Manufacturer 只比公司 ID | 公司 ID + 6B MAC 都命中 | 会把自己（也广播 0x4D48）认成目标 → 自连/反复重连 |
| 8 | 名字只查主包 | adv + scan_rsp 两段都查 | 目标名字在扫描响应里，主包查不到 → 名字兑底失效 |
| 9 | 扫描结果不排除自身地址 | 先比 `esp_bt_dev_get_address()`，相同则跳过 | 同上，自连隐患 |
| 10 | App 写入无日志 | 每次写打 `app write h=0x… len=…` | 零 ATT 时无法区分「没写」还是「没收到」 |

---

## 文件

| 文件 | 内容 |
|---|---|
| `main/relay.c` | GAP / GATTS（对 App）/ GATTC（对表）/ bridge，`#RAW` `#PKT` 帧行 |
| `main/patch.c` | 改写引擎：`g_frame_table` / `g_field_table` / `g_cksum_table` + `patch_apply()` |
| `main/patch.h` | 规则结构 + `PATCH_ENABLE`（默认 0） |
| `main/cfg.c/h` | 限额计数（NVS）+ 运行时金额/用量 + 配置服务 0xFFF0 |
| `tests/test_patch.c` | PC 单测（无需 ESP-IDF） |
| `tools/btsnoop_to_raw.py` | btsnoop(H4) → `#RAW` |
| `tools/patch_calibrate.py` | 锚点法定偏移 + 8 种校验全 cluster 试算 + 余额语义 |
| `tools/serial_capture.py` | 串口原样落盘（避开 PowerShell 的 UTF-16 重编码） |

---

## 构建

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COM5 flash monitor
```

编译期开关（`-DCMAKE_C_FLAGS="-DXXX=1"` 或改文件头）：

| 宏 | 默认 | 作用 |
|---|---|---|
| `PATCH_ENABLE` | 0 | 0=纯透传（表也默认空） |
| `RELAY_SET_MAC` | 0 | 1=开机前把 BT 接口 MAC 设为 `s_mac_override` |
| `RELAY_ADV_MAC_FROM_TARGET` | 1 | 广播载荷 MAC 用目标 MAC |
| `RELAY_MATCH_BY_ADDR/MFG/NAME` | 1/1/1 | 目标匹配方式，任一命中即连 |

## PC 单测（不冿要 ESP-IDF）

```bash
cc -std=c99 -Wall -Wextra -Werror -c main/patch.c -o /tmp/patch.o
cc -std=c99 -Wall -Wextra -DPATCH_ENABLE=1 -DPATCH_CUSTOM_TABLES \
   -Imain tests/test_patch.c main/patch.c -o /tmp/test_patch && /tmp/test_patch
```

标准向量（`"123456789"`）：CCITT-FALSE `29B1` / XMODEM `31C3` / MODBUS `4B37` / ARC `BB3D` / CRC8-MAXIM `A1` / SUM8 `DD` / SUM16 `01DD` / XOR8 `31`。

---

## 阶段一：纯透传（默认）

`RELAY_SET_MAC 0` + `PATCH_ENABLE 0`。期望日志：

```
relay: BD_ADDR XX:XX:XX:XX:XX:XX
relay: service 0xFFE0 started, char 0xNNNN cccd 0xNNNN
relay: adv started
relay: target found 00:0E:0B:0E:80:21, opening
relay: peer svc 0xFFE0 [..-..]
relay: peer char 0xFFE1 handle 0xNNNN
relay: peer link ready (cccd subscribed)
relay: app connected conn=0
relay: app notify on
#RAW 0 6 A55A...
```

### 操作单

1. 烧完先抓日志（另开一个窗口）：
   `python tools\serial_capture.py COM5 stage1_A.log`
   然后按一下板子 EN，看到 `adv started`
2. 唤表（按键/刷卡）→ 等 `target found` 到 `peer link ready`
3. 五行齐了再开 App，选 `003-003112`
4. `app connected` / `app notify on`
5. 开/关闸 **≥5 轮**，让用量字段走多步
6. 存 `stage1.log`

### 失败对照

| 现象 | 原因 | 处理 |
|---|---|---|
| `set BT MAC failed` | MAC 非单播/控制器拒绝 | 首字节最低位须为 0；或关 `RELAY_SET_MAC` |
| 无 `target found` | 表不广播 / 匹配参数错 | 唤表；核对 `s_target_bda`、公司 ID、名字；确认表没被手机直连 |
| `peer svc 0xFFE0 not found, close & backoff` | 服务表不符 | 10s 后自动重扫；nRF 核 UUID |
| `peer cccd write failed` | 对端要求加密/配对 | 本固件未开 SMP；先解绑或加 SMP |
| `dir=0 对侧 30s 未就绪，丢弃` | 表链路未建 | 看 GATTC 日志；超时帧不重发 |
| `dir=1 对侧 30s 未就绪，丢弃` | App 未连或未订阅 | 先让 App 写 CCCD=01 00 |
| `超对端 MTU-3` / `超 App MTU-3` | 帧过长 | 本端 local MTU=517；表侧多为 23（净荷 20） |
| `patch: 命中字段规则但无校验规则，整帧回滚` | 缺 cksum 条目 | 补 `g_cksum_table` |
| `second app conn rejected` | 第二台手机 | 设计如此 |
| `队列满，丢弃` | 突发超 12 | 降速或调 `QUEUE_DEPTH` |

---

## 帧行格式

```
#RAW <dir> <len> <HEX>    每帧必打（改写前）
#PKT <dir> <len> <HEX>    仅实际改写时打
```

`dir 0=App→设备 / 1=设备→App`；HEX 大写无空格；超 64B 截断但 `len` 写真值。工具两种写法都吃。

---

## 限额与运行参数（0xFFF0）

### 限额

| 项 | 默认 | 存哪 |
|---|---|---|
| 会话计数 | 0 | NVS（重启不丢） |
| 上限 | **30** | NVS |

- 计数时机：**只有真正改写了一帧（`#PKT` 出现）才计**，且两次间隔 < 120s 视为同一场不重复计
- 达到上限：**停止改写**（仍正常透传），串口打 `限额已满 30/30，本帧不改写`
- 归零方式：下发 `RESET`，或 `idf.py erase-flash` / 重刷固件

### 配置服务

ESP32 同时广播两个服务：

```
0xFFE0 / 0xFFE1   镜像表（App 用）
0xFFF0 / 0xFFF1   配置通道（你控制用，独立 GATTS app，不影响镜像表）
```

用 **nRF Connect** 连中转，展开 `0xFFF0`：

- **读 0xFFF1** → `count=7 limit=30 fee=1 usage=18`
- **写 0xFFF1** → 文本命令（选 **Text / UTF-8**，不用 hex）

| 命令 | 作用 |
|---|---|
| `GET` | 回显当前状态（同时 notify） |
| `RESET` | 计数归 0 |
| `LIMIT=30` | 改上限 |
| `FEE=1` | 改结算金额（分） |
| `USAGE=18` | 改用量（0.01L） |

改完写 `GET` 读一次确认。参数存 NVS，重启仍在。

### 规则表要配合的那一行

金额那条规则把 `slot` 设为 1（第 13 个值），金额就变成**运行时可变**，不用重编：

```c
g_field_table[] = {
    /* frame, off, width, endian, mode, operand, label, src_off, src_width,
       src_endian, num, den, slot */
    { "METER_REPORT", FEE_OFF, 2, PATCH_LE, PATCH_SET, 0, "fee_fen",
      -1, 0, 0, 0, 0, 1 },
    { "METER_REPORT", USE_OFF, 2, PATCH_LE, PATCH_FROM_FIELD, 0, "usage_0.01L",
      FEE_OFF, 2, PATCH_LE, 1000, 55, 0 },
    { NULL, 0, 0, 0, 0, 0, NULL, -1, 0, 0, 0, 0, 0 }
};
```

用量那条是 `FROM_FIELD`，从金额派生 —— 所以改 `FEE` 就同时改了用量，两者不会错配。

### 手机 app 的位置

配置协议是纯文本，nRF Connect 已经能改全部参数。以后要包 app，只需实现“连 0xFFF0 → 写这几条命令”再加个输入框；固件侧不用再改。

---

## 阶段二：改写

### 表结构（`main/patch.c`，默认空表 + NULL 哨兵）

```c
/* 帧识别：name, dir(0xFF=通配), hdr指针, hdr_len, min_len, max_len, disc_off(-1=无), disc_val */
static const uint8_t HDR_RPT[] = { 0xA5, 0x5A };          /* 以实测为准 */

g_frame_table[] = { { "METER_REPORT", PATCH_DIR_ANY, HDR_RPT, 2, 10, 20, -1, 0 } };

/* 字段：frame, off, width, endian, mode, operand, label, src_off, src_width, src_endian, num, den */
/* 注意：PATCH_BE = 0，PATCH_LE = 1 —— 与通常直觉相反，写 E 时必须显式指定 */
g_field_table[] = {
    { "METER_REPORT", FEE_OFF, 2, PATCH_LE, PATCH_SET,        1, "fee_fen" },
    { "METER_REPORT", USE_OFF, 2, PATCH_LE, PATCH_FROM_FIELD, 0, "usage_0.01L",
      FEE_OFF, 2, PATCH_LE, 1000, 55 },
    /* 仅在帧内余额为「扣后值」时加： */
    /* { "METER_REPORT", BAL_OFF, 2, PATCH_LE, PATCH_BAL_FROM_SUM, 1, "balance_fen",
         FEE_OFF, 2, PATCH_LE, 0, 0 }, */
};

/* 校验：frame, alg, off(-1=帧尾), endian；宽度由算法决定 */
g_cksum_table[] = { { "METER_REPORT", PATCH_CRC16_MODBUS, -1, PATCH_LE } };
```

- 校验覆盖范围 = **除校验字段本身以外的全部字节**（支持帧中间校验）
- 命中字段规则但无校验规则 → 整帧回滚 + WARN + 按原帧转发
- 只改等长字段，不改帧长

### 流程

1. `python tools\patch_calibrate.py A.log --pair B.log --expect-fee 1 73 --expect-usage-range 1300 1340`
2. 填三表 → `patch.h` 里 `#define PATCH_ENABLE 1`（或用 `-DPATCH_ENABLE=1`）
3. 判据：同一帧 `#RAW` 与 `#PKT` 不同 + 启动行 `relay up (PATCH_ENABLE=1)`

---

## 结算链路（实测，决定改哪一帧）

```
设备本次金额 → 关闸帧 → App 扣余额 → 上报服务端
```

- App 不实时扣：开闸/用水期间余额不动，**只有关闸结算才扣**
- 开闸后清后台 → 不扣；重连再关闸 → 才扣
- **扣费值 = 表盘本次金额**（073 → 0.73 元）
- 表盘：屏一 = 余额（元，持久）；屏二 = 本次金额（分，3 位，每场清零，开闸即 `001` = 预扣 1 分）
- 上限 9.99 元 = 初始余额 − 1 分

目标帧只有一个：**关闸帧**。

## 固定报 0.01 元

金额是源、用量是派生（`1 分 → 18 = 0.18 L`，反算 0.99 → 1 分）。
把金额钉在**最低消费 1 分**，与一次「开闸即关」的合法会话同形。

| App 表现 | 含义 |
|---|---|
| 显示 0.01 元，扣 0.01 元 | 上报值即结算依据 |
| 显示 0.01 元，扣费按真实水量 | 屏幕与结算分离 |
| 拒绝/掉线/金额不变 | 金额在别的字段或校验错 |
| 余额不减或跳变 | 余额字段未同步 |

## 表盘锚点与余额语义

A 场（开闸即关）= `001`，B 场（13 升量级）= `073`。金额锚点 `1 → 73` 精确；用量给区间。

| 含义 | 十进制 | LE hex |
|---|---|---|
| 余额 9.27 元 | 927 | `9F03` |
| 余额 10.00 元 | 1000 | `E803` |
| 本次 73 分 | 73 | `4900` |

```powershell
Select-String -Path B.log -Pattern '9F03|E803|4900'
```

`9F03`+`4900` → 扣后值（三字段全改）；`E803`+`4900` → 扣前值（余额不动）。

---

## 验证矩阵与幂等性

| | A 基线 | B 改写 |
|---|---|---|
| App 显示/上报 | U | Z |
| 实扣 | D_a | D_b |
| 表盘余额变化 | Δ_a | Δ_b |

`D_b ≈ f(Z)` → 结算吃上报值；`D_b ≈ f(U)` → 表码权威，只写「仅显示层」。
**幂等性（V-15）**：同场关两次闸 / 重连再关，看是否重复扣。

## 红线

- 未测出「扣费跟随篡改值」前，不写「可绕过计费」
- 表盘是独立显示面，设备账本照走
- 表码 / 校表命令**只读**
- 只用自己账号的最小金额（1 分 = 最低消费），不做批量、不做他人会话

---

## 已验证 / 未验证

- ✅ `patch.c`：PC 编译 + 单测全覆盖（全部模式、8 种校验标准向量、回滚、方向/长度守卫）
- ✅ `tools/*`：合成 H4 转换、合成 A/B 錨点、余额语义判定
- ✅ `relay.c`：API 逐条对过签名；AD 长度字节 `09`/`0B` 正确；本版 6 处修正已落地
- ⚠️ `relay.c` 未在真机 IDF 编译（三版均未在此环境编译过）
- ⚠️ 端到端未实测

## 边界

- 只改等长字段；无帧长变化/分包
- 长帧超对侧 MTU-3 直接丢弃并 WARN（未分片）
- 单手机单表；第二台 App 连接拒绝
- 阶段三（纯虚拟）未实现
