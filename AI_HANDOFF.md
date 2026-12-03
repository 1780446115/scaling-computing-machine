# AI_HANDOFF — 交给 AI 的交接卡

本文件是给 AI（GitHub Copilot / Copilot Workspace / Codespaces 里的助手）看的。
目标只有一个：**让 CI 把固件编出来，产出 `esp32-relay-merged.bin` artifact。**

---

## 1. 这是什么

ESP-IDF 固件（C99，目标芯片 ESP32-WROOM-32）。BLE 双角色：
向外模拟一台水控表（GATTS 0xFFE0/0xFFE1），同时连真实表（GATTC），双向透传，
串口打 `#RAW`/`#PKT` 帧行；可选对指定帧做字段级改写（规则表驱动）。

另有独立配置服务 0xFFF0/0xFFF1（纯文本命令），用于运行时改限额与金额。

## 2. 目录

```
CMakeLists.txt            顶层工程
sdkconfig.defaults        BLE-only + Bluedroid + GATTS + GATTC
.github/workflows/build.yml   已写好的 CI（建 → 单测 → merge-bin → artifact）
main/CMakeLists.txt       SRCS = relay.c patch.c cfg.c
main/relay.c              GAP / GATTS 镜像 / GATTC / bridge / 帧行
main/patch.c/.h           改写引擎 + 规则表（默认空表，PATCH_ENABLE=0）
main/cfg.c/.h             限额计数(NVS) + 运行时金额/用量 + 0xFFF0 服务
tests/test_patch.c        PC 单测（8 种校验标准向量）
tools/                    离线工具（不需编译）
```

## 3. 构建

```bash
idf.py set-target esp32
idf.py build
idf.py merge-bin -o esp32-relay-merged.bin
```

IDF 版本：**v5.2**（CI 用 `espressif/idf:v5.2` 容器）。

## 4. 硬约束：这些 API 签名不能改错

如果编译报错，请**按报错修正参数与字段名**，但不要重写调用结构：

```c
esp_ble_gatts_create_service(gatts_if, &srvc_id, num_handle)
esp_ble_gatts_add_char(gatts_if, service_handle, &uuid, perm, props, &attr_val, &attr_ctrl)
esp_ble_gatts_add_char_descr(gatts_if, service_handle, &uuid, perm, &val, &ctrl)
esp_attr_value_t       字段：attr_max_len / attr_len / attr_value
esp_attr_control_t     字段：auto_rsp
esp_gatt_rsp_t         取值：rsp.value.len / rsp.value.value
服务发现事件             param->search_res.srvc_id.id.uuid
esp_ble_gattc_register_for_notify(gattc_if, remote_bda, handle)   // 第二参是 bda
esp_iface_mac_addr_set(iface_type, mac)                            // 第一参是类型
```

顺序约束：`create_service` → `add_char` → `add_char_descr` → `start_service`。

## 5. 禁止改动（会直接弄坏功能）

1. 广播 AD 长度字节：Manufacturer 是 `0x09`、ServiceData 是 `0x0B`（写大 1 就整包错位）。
2. 目标常量：设备名 `003-003112`、MAC `00 0E 0B 0E 80 21`、公司 ID `0x4D48`。
3. 扫描自匹配防护：Manufacturer 要比对 6 字节 MAC，并跳过自身 BD_ADDR。
4. `PATCH_ENABLE` 默认必须是 **0**（纯透传），否则未填规则表时会报回滚噪声。
5. GATTS 回调全局唯一：配置服务只能 `app_register`，**不得**再调 `esp_ble_gatts_register_callback`（会覆盖 relay 回调）。
6. `patch_rt_fee` / `patch_rt_usage`：patch.c 里是 weak 默认，cfg.c 里是强符号，两边名字不能改。
7. 字节序枚举：`PATCH_BE = 0`、`PATCH_LE = 1`（与直觉相反，不要“修正”它）。

## 6. 验收标准

1. `idf.py build` 成功，无 `error:`。
2. CI 的 host 单测步骤输出 `ALL PASS`（含 `cksum vectors OK`）。
3. artifact `esp32-relay-firmware` 里有：
   `esp32-relay-merged.bin`、`build/esp32-relay.bin`、
   `build/bootloader/bootloader.bin`、`build/partition_table/partition-table.bin`。

## 7. 常见报错 → 处置

| 报错 | 处置 |
|---|---|
| `has no member named 'auto_rsp'` | 改为 `.response_type` |
| `attr_max_len` 不存在 | 改为 `attr_maxlen` |
| `esp_iface_mac_addr_set` 未声明 | IDF 4.x 分支；本工程 `RELAY_SET_MAC 0` 时该段不参与编译 |
| `'cfg_event' undeclared` | relay.c 漏 include `cfg.h` |
| `'strncasecmp' undeclared` | cfg.c 漏 include `<strings.h>` |
| `idf.py: command not found` | 未 source `$IDF_PATH/export.sh` |

## 8. 不要做的事

- 不要重写架构、不要引入第三方库。
- 不要为了“干净”删掉日志行（`#RAW`/`#PKT`/`cfg:` 是外部工具的输入）。
- 不要改规则表内容（空表是正确的初始状态）。
