# Changelog

本项目遵循 [语义化版本](https://semver.org/lang/zh-CN/)。

## [3.1.0] - 2026-11-27

围绕"设备可识别、读取不丢数据、并发不出错"三件事做了一轮系统性补强，
并补齐了工程化基础设施（CI、实机测试、安装消费验证）。

### 新增 API

- `SerialPort::enumerate(bool probeAvailability = false)`：默认**不打开端口**，
  避免探测占用时拉低 DTR 复位 Arduino/ESP32 等板卡
- `PortInfo` 扩展 `manufacturer`、`serialNumber`、`instanceId`、`vid`、`pid`、
  `isUsb` 与 `sameDevice()`，支持按设备身份而非端口号识别
- `SerialPort::findByName()` / `findByVidPid()` / `portAt()`：按名字、USB VID/PID、
  序号定位设备（0 表示通配）
- `PortWatcher`：串口热插拔监听器，支持轮询间隔、回调、快照查询
- `SerialPort::waitForData(Duration)`：等待数据就绪但不消费，替代空轮询
- `SerialPort::drain(Duration)`：等待发送缓冲区清空（`tcdrain` 语义），
  避免 `close()` 前数据截断
- `SerialPort::modemStatus()`：一次系统调用读取 CTS/DSR/CD/RI，
  返回 `ModemStatus`
- `SerialPort::validateConfig()`：打开前校验配置，不依赖设备
- `SerialConfig::validateMessage()` / `isValid()`：配置自校验
- `SerialConfig::readIntervalTimeout`：字符间超时（帧间隔）可配置
- `SerialConfig::enableDTR` / `enableRTS`：控制打开时是否置位 DTR/RTS
- `parseUsbIds()`：从硬件 ID 解析 VID/PID，大小写不敏感
- macOS 平台支持（IOKit 枚举、`IOSSIOSPEED` 自定义波特率）

### 修复

- **`readUntil()` / `readLine()` 丢数据**：一次读取多于单行的数据时，剩余字节原先被
  直接丢弃，表现为连续 `readLine()` 只有第一行成功。现引入内部回推缓冲区，
  跨调用保留数据，且计入 `available()`、被 `flushInput()` 清空
- **回调内停止接收会死锁或崩溃**：`stopAsyncReceive()` 从接收回调内部调用时会对
  自身 `join`。现区分调用上下文，回调内仅置停止标志
- **接收线程与 `close()` 的句柄竞争**：`close()` 原先在持有 I/O 锁时等待线程退出，
  而线程退出又需要该锁。现调整为"先停线程、再关句柄"
- **重启接收可能 `std::terminate`**：线程因错误自行退出后仍处于 joinable 状态，
  直接赋值给 `std::thread` 会终止进程。现在重启前先 `join`
- **异步接收期间同步 `read()` 抢数据**：两者竞争同一 OVERLAPPED 事件与数据流，
  现返回 `ErrorCode::Busy` 并提示改用回调
- **Windows 错误消息乱码**：`FormatMessageA` 返回本地代码页文本，改为
  `FormatMessageW` + UTF-8 转换
- **打开失败时错误消息为空**：`mapOpenError()` 只返回错误码，现构造带端口名与
  系统错误文本的消息
- **Linux 运算符优先级 bug**：`ioctl(fd_, TIOCMSET, &status & ~TIOCM_DTR)` 实际是对
  临时值取地址，DTR 从未被清除
- **Linux 自定义波特率被覆盖**：`termios2`/`BOTHER` 设置发生在 `tcsetattr()` 之前，
  会被随后的标准设置覆盖；且 glibc 下 `asm/termbits.h` 与 `termios.h` 冲突导致
  编译失败。现按内核 ABI 自定义声明 `Termios2` 并用 `_IOR/_IOW` 计算 ioctl 号
- **枚举在 USB 设备上缺少信息**：Windows 从实例 ID 补充真实序列号（含 `&` 的位置路径
  不再冒充序列号，改存 `instanceId`），Linux 从 sysfs 读取厂商/产品/序列号/VID/PID
- **枚举结果乱序**：`COM10` 原先排在 `COM2` 之前，现按自然序排序并去重
- **`write()` 部分写入**：超时返回已写入字节数而非丢弃进度（已有逻辑，
  本次补充端到端验证）
- **虚拟设备控制线查询**：`modemStatus()` 在 pty 等设备上返回 `Unsupported`
  而非误报 `ReadFailed`
- **macOS 编译**：`__APPLE__` 原先被误判为 Linux 路径，现独立出
  `CSERIALPORT_PLATFORM_MACOS`

### 其他

- 新增 `.github/workflows/ci.yml`：Windows(MSVC/MinGW)、Ubuntu(GCC/Clang)、
  macOS 五套矩阵，含单元测试、Linux pty 实机回环、`find_package` 消费验证
- 新增 `tests/test_loopback.cpp`（46 项端到端断言）与
  `scripts/run_pty_loopback.sh`（pty 虚拟串口对，无需硬件）
- 新增 `LICENSE`（MIT）
- 单元测试从 32 项扩展到 58 项
- 公共接口统一 `[[nodiscard]]`，moved-from 对象所有方法安全返回
- Windows MinGW 链接 `GUID_DEVCLASS_PORTS` 失败：改为本地定义串口类 GUID
- `example_enumerate` 增加 `--watch` 模式、VID/PID 识别、CJK 宽度对齐表格

## [3.0.0] - 2026-01-01

- 使用现代 C++17 重写，`Result<T>` 错误处理、RAII、异步 I/O、回调机制
- 跨平台支持 Windows / Linux
- 串口枚举、控制线操作、Break 信号、统计信息

## [2.0.0] - 2014-01-10

- 添加串口枚举功能

## [1.0.0] - 1997-09-15

- 初始版本