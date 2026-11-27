# CSerialPort - 现代C++跨平台串口通信库

[![CI](https://github.com/liquanhai/CSerialPort/actions/workflows/ci.yml/badge.svg)](https://github.com/liquanhai/CSerialPort/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-blue.svg)](https://isocpp.org/std/the-standard)
[![Platform](https://img.shields.io/badge/Platform-Windows%20%7C%20Linux%20%7C%20macOS-green.svg)]()

## 简介

CSerialPort 是一个使用现代 C++17 编写的跨平台串口通信库，支持 Windows、Linux 与 macOS。本库提供了简洁易用的 API，支持同步和异步操作、回调机制、设备枚举与热插拔监听。

## 特性

- **现代 C++17** - 使用 `std::optional`、`std::future`、RAII、`[[nodiscard]]` 等特性
- **跨平台支持** - Windows（Overlapped I/O）、Linux（poll + termios2）、macOS（IOKit）
- **设备信息完整** - 枚举时返回描述、厂商、序列号与 USB VID/PID，支持按 VID/PID 定位设备
- **热插拔监听** - 内置 `PortWatcher`，可实时感知串口插入/移除
- **线程安全** - 内置互斥锁保护，原子操作统计，接收线程与关闭流程无死锁
- **异步操作** - 支持 `std::future` 异步读写与回调式连续接收
- **语义化读取** - `read` / `readExact` / `readUntil` / `readLine`，跨多次读取不丢帧
- **零副作用枚举** - 默认枚举不打开端口，不会因 DTR 抖动复位 Arduino/ESP32
- **精确配置校验** - 打开前即可验证波特率、数据位、停止位、校验位与缓冲区合法性
- **错误信息可读** - 失败原因包含系统错误文本，便于排查
- **统计信息** - 线程安全的收发字节数、错误次数与运行时长

## 版本历史

| 版本 | 日期 | 说明 |
|------|------|------|
| 3.1.0 | 2026-11-27 | 设备信息与热插拔、读取语义修正、零副作用枚举、CI 与实机回环测试 |
| 3.0.0 | 2026-01-01 | 使用现代C++17重写，支持跨平台 |
| 2.0.0 | 2014-01-10 | 添加串口枚举功能 |
| 1.0.0 | 1997-09-15 | 初始版本 |

## 快速开始

### 编译要求

- C++17 兼容的编译器
  - GCC 7+
  - Clang 5+
  - MSVC 2017+
- CMake 3.14+
- Windows: Windows SDK（链接 `setupapi`）
- Linux: 无额外依赖（使用 `poll`、`termios`、`sysfs`）
- macOS: 无额外依赖（使用 IOKit）

### 编译

```bash
mkdir build && cd build
cmake .. -DCSERIALPORT_BUILD_EXAMPLES=ON -DCSERIALPORT_BUILD_TESTS=ON
cmake --build .

# 运行测试
cmake --build . --target run_tests
```

### CMake 选项

| 选项 | 默认值 | 说明 |
|------|--------|------|
| `CSERIALPORT_BUILD_SHARED` | ON | 构建动态库 |
| `CSERIALPORT_BUILD_STATIC` | ON | 构建静态库 |
| `CSERIALPORT_BUILD_EXAMPLES` | ON | 构建示例程序 |
| `CSERIALPORT_BUILD_TESTS` | OFF | 构建单元测试 |

### 基本使用

```cpp
#include "SerialPort.h"
#include <iostream>

int main() {
    // 创建串口对象
    csp::SerialPort port;

    // 打开串口（Windows: "COM1", Linux: "/dev/ttyUSB0"）
    auto result = port.open("COM1", csp::SerialConfig::config_115200_8N1());

    if (!result) {
        std::cerr << "打开串口失败: " << result.errorMessage() << std::endl;
        return 1;
    }

    // 发送数据
    std::string message = "Hello, Serial Port!";
    auto writeResult = port.write(message);

    if (writeResult) {
        std::cout << "发送了 " << writeResult.value() << " 字节" << std::endl;
    }

    // 接收数据
    auto readResult = port.read(100);

    if (readResult) {
        auto& data = readResult.value();
        std::cout << "接收了 " << data.size() << " 字节" << std::endl;
    }

    // 串口会在析构时自动关闭
    return 0;
}
```

## API 参考

### 命名空间

所有类型和函数都在 `csp` 命名空间中。

### 枚举类型

#### BaudRate - 波特率

```cpp
enum class BaudRate : uint32_t {
    BR_110    = 110,
    BR_300    = 300,
    BR_600    = 600,
    BR_1200   = 1200,
    BR_2400   = 2400,
    BR_4800   = 4800,
    BR_9600   = 9600,
    BR_14400  = 14400,
    BR_19200  = 19200,
    BR_38400  = 38400,
    BR_57600  = 57600,
    BR_115200 = 115200,
    BR_230400 = 230400,
    BR_460800 = 460800,
    BR_921600 = 921600,
    Custom    = 0  // 自定义波特率
};
```

#### DataBits - 数据位

```cpp
enum class DataBits : uint8_t {
    Five  = 5,
    Six   = 6,
    Seven = 7,
    Eight = 8
};
```

#### StopBits - 停止位

```cpp
enum class StopBits : uint8_t {
    One     = 1,
    OneHalf = 2,  // 仅Windows支持
    Two     = 3
};
```

#### Parity - 校验位

```cpp
enum class Parity : uint8_t {
    None  = 0,
    Odd   = 1,
    Even  = 2,
    Mark  = 3,  // 仅Windows支持
    Space = 4   // 仅Windows支持
};
```

#### FlowControl - 流控制

```cpp
enum class FlowControl : uint8_t {
    None     = 0,
    Hardware = 1,  // RTS/CTS
    Software = 2   // XON/XOFF
};
```

### SerialConfig - 配置结构体

```cpp
struct SerialConfig {
    BaudRate baudRate = BaudRate::BR_9600;
    DataBits dataBits = DataBits::Eight;
    StopBits stopBits = StopBits::One;
    Parity parity = Parity::None;
    FlowControl flowControl = FlowControl::None;
    uint32_t customBaudRate = 0;
    Duration readTimeout = Duration(1000);
    Duration writeTimeout = Duration(1000);
    size_t readBufferSize = 4096;
    size_t writeBufferSize = 4096;

    // 字符间超时（帧间隔）。0 = 平台默认（Windows 50ms / POSIX 由 poll 控制）
    Duration readIntervalTimeout = Duration(0);

    // 打开后置位 DTR / RTS。部分 USB 转串口设备依赖 DTR 才能正常收发；
    // 对 Arduino 等板卡关闭 DTR 可避免自动复位。
    bool enableDTR = true;
    bool enableRTS = true;

    // 校验：返回空字符串表示合法
    std::string validateMessage() const;
    bool isValid() const;

    // 便捷工厂方法
    static SerialConfig defaultConfig();
    static SerialConfig config_9600_8N1();
    static SerialConfig config_115200_8N1();
};
```

### PortInfo - 端口信息

```cpp
struct PortInfo {
    std::string portName;      // "COM3" / "/dev/ttyUSB0"
    std::string description;   // 友好名称
    std::string hardwareId;    // 硬件 ID / 设备路径
    std::string manufacturer;  // 厂商
    std::string serialNumber;  // 设备真实上报的序列号（无则为空）
    std::string instanceId;    // 系统实例 ID，用于区分同型号设备
    uint16_t vid = 0;          // USB Vendor ID（0 表示未知/非 USB）
    uint16_t pid = 0;          // USB Product ID
    bool isUsb = false;
    bool isAvailable = true;

    std::string displayName() const;
    // 同一物理设备判定：优先序列号，其次实例 ID，最后端口名
    bool sameDevice(const PortInfo& other) const;
};

// 从硬件 ID 解析 USB VID/PID（大小写不敏感）
bool parseUsbIds(const std::string& hardwareId, uint16_t& vid, uint16_t& pid);
```

> **`isAvailable` 的含义**：`enumerate()` 默认 `probeAvailability=false`，此时不会打开端口，
> 所有已注册端口都报告 `isAvailable=true`，表示"设备存在"。传入 `probeAvailability=true`
> 才会实际尝试打开以判断是否被占用——注意这会短暂拉低 DTR，可能复位 Arduino/ESP32 等板卡。

### SerialPort - 主类

#### 构造函数

```cpp
SerialPort();  // 默认构造
```

> **注意**: 使用 `open()` 方法打开串口，构造函数不会自动打开串口。

#### 静态方法

```cpp
// 枚举系统中的所有串口（probeAvailability=false 时不打开端口）
static std::vector<PortInfo> enumerate(bool probeAvailability = false);

// 取第 index 个端口，越界返回 std::nullopt
static std::optional<PortInfo> portAt(size_t index, bool probeAvailability = false);

// 按端口名查找
static std::optional<PortInfo> findByName(const std::string& portName);

// 按 USB VID/PID 查找（0 表示通配）
static std::optional<PortInfo> findByVidPid(uint16_t vid, uint16_t pid);

// 检查串口是否存在
static bool exists(const std::string& portName);

// 打开前校验配置（不依赖设备）
static VoidResult validateConfig(const SerialConfig& config);

// 获取库版本
static std::string version();
```

#### 打开/关闭

```cpp
VoidResult open(const std::string& portName, const SerialConfig& config);
VoidResult close();
bool isOpen() const;
```

#### 配置

```cpp
SerialConfig config() const;
VoidResult setConfig(const SerialConfig& config);
VoidResult setBaudRate(BaudRate baudRate);
VoidResult setDataBits(DataBits dataBits);
VoidResult setStopBits(StopBits stopBits);
VoidResult setParity(Parity parity);
VoidResult setFlowControl(FlowControl flowControl);
VoidResult setReadTimeout(Duration timeout);
VoidResult setWriteTimeout(Duration timeout);
```

#### 同步读取

```cpp
// 读取最多 maxBytes 字节
Result<ByteBuffer> read(size_t maxBytes, std::optional<Duration> timeout = std::nullopt);

// 精确读取 exactBytes 字节
Result<ByteBuffer> readExact(size_t exactBytes, std::optional<Duration> timeout = std::nullopt);

// 读取直到遇到分隔符
Result<ByteBuffer> readUntil(Byte delimiter, size_t maxBytes = 4096,
                              std::optional<Duration> timeout = std::nullopt);

// 读取一行
Result<std::string> readLine(size_t maxBytes = 4096,
                              std::optional<Duration> timeout = std::nullopt);

// 阻塞等待数据就绪（不消费数据），返回可读字节数；超时返回 0
Result<size_t> waitForData(Duration timeout);
```

> **读取语义说明**：`readUntil()` / `readLine()` 内部会一次从驱动拉取多于单行的数据，
> 多出的字节会暂存在库内部的回推缓冲区中，供下一次读取消费，因此连续调用
> `readLine()` 不会丢行。该缓冲区计入 `available()`，并会被 `flushInput()` 清空。
>
> **互斥说明**：异步接收（`startAsyncReceive()`）运行期间，同步 `read()` 会返回
> `ErrorCode::Busy`，避免两个消费者争抢同一数据流。此时请使用数据回调。

#### 同步写入

```cpp
Result<size_t> write(const Byte* data, size_t size, std::optional<Duration> timeout = std::nullopt);
Result<size_t> write(const ByteBuffer& data, std::optional<Duration> timeout = std::nullopt);
Result<size_t> write(const std::string& str, std::optional<Duration> timeout = std::nullopt);
Result<size_t> writeLine(const std::string& line, std::optional<Duration> timeout = std::nullopt);

// 等待发送缓冲区数据全部交给硬件（类似 tcdrain）；关闭端口前调用可避免数据截断
VoidResult drain(Duration timeout = Duration(1000));
```

> `write()` 会循环重试部分写入，直到写完全部数据或超时；若超时，返回值是已写字节数，
> 可通过 `result.value()` 判断实际写入量。

#### 异步操作

```cpp
std::future<Result<ByteBuffer>> readAsync(size_t maxBytes);
std::future<Result<size_t>> writeAsync(ByteBuffer data);
std::future<Result<size_t>> writeAsync(std::string str);
```

#### 回调模式

```cpp
void setDataCallback(DataCallback callback);
void setEventCallback(EventCallback callback);
void setErrorCallback(ErrorCallback callback);
VoidResult startAsyncReceive();
void stopAsyncReceive();
bool isAsyncReceiving() const;
```

#### 缓冲区操作

```cpp
Result<size_t> available() const;  // 获取可读字节数
VoidResult flushInput();           // 清空接收缓冲区
VoidResult flushOutput();          // 清空发送缓冲区
VoidResult flush();                // 清空所有缓冲区
```

#### 控制线

```cpp
// 设置控制线
VoidResult setDTR(bool state);
VoidResult setRTS(bool state);

// 读取单个控制线状态（各触发一次系统调用）
Result<bool> getCTS() const;
Result<bool> getDSR() const;
Result<bool> getCD() const;
Result<bool> getRI() const;

// 一次读取全部控制线，推荐优先使用
Result<ModemStatus> modemStatus() const;

// 发送 Break 信号
VoidResult sendBreak(Duration duration = Duration(250));
```

> 伪终端等虚拟设备不实现 `TIOCMGET`，此时 `modemStatus()` 返回
> `ErrorCode::Unsupported`，而非把它当成读取失败。

#### 状态和统计

```cpp
std::string portName() const;
PortStatistics statistics() const;
void resetStatistics();
```

### PortWatcher - 串口热插拔监听

```cpp
PortWatcher(Duration pollInterval = Duration(1000));
void setCallback(PortChangeCallback callback);  // void(PortChangeType, const PortInfo&)
VoidResult start();
void stop();
bool isRunning() const;
std::vector<PortInfo> ports() const;            // 最近一次轮询的快照
```

示例：

```cpp
csp::PortWatcher watcher(csp::Duration(500));
watcher.setCallback([](csp::PortChangeType change, const csp::PortInfo& info) {
    if (change == csp::PortChangeType::Added) {
        std::cout << "插入: " << info.displayName() << std::endl;
    } else {
        std::cout << "移除: " << info.portName << std::endl;
    }
});
watcher.start();
// ... 业务逻辑
watcher.stop();
```

### PortStatistics - 统计信息（线程安全）

```cpp
struct PortStatistics {
    std::atomic<uint64_t> bytesReceived{0};
    std::atomic<uint64_t> bytesSent{0};
    std::atomic<uint64_t> readErrors{0};
    std::atomic<uint64_t> writeErrors{0};

    // 便捷获取方法
    uint64_t getBytesReceived() const noexcept;
    uint64_t getBytesSent() const noexcept;
    uint64_t getReadErrors() const noexcept;
    uint64_t getWriteErrors() const noexcept;

    // 时间相关方法
    Duration getUptime() const noexcept;              // 获取运行时长
    Duration getLastActivityOffset() const noexcept;  // 获取最后活动时间偏移
    Duration getTimeSinceLastActivity() const noexcept; // 获取自最后活动以来的时间

    void reset() noexcept;
};
```

## 使用示例

### 示例1：枚举串口

```cpp
#include "SerialPort.h"
#include <iostream>

int main() {
    auto ports = csp::SerialPort::enumerate();

    std::cout << "发现 " << ports.size() << " 个串口:" << std::endl;

    for (const auto& port : ports) {
        std::cout << "  " << port.portName;
        if (!port.description.empty()) {
            std::cout << " - " << port.description;
        }
        std::cout << (port.isAvailable ? " (可用)" : " (占用)") << std::endl;
    }

    return 0;
}
```

### 示例2：异步接收

```cpp
#include "SerialPort.h"
#include <iostream>
#include <thread>
#include <chrono>

int main() {
    csp::SerialPort port;

    if (!port.open("COM1", csp::SerialConfig::config_115200_8N1())) {
        std::cerr << "打开串口失败" << std::endl;
        return 1;
    }

    // 设置数据接收回调
    port.setDataCallback([](const csp::Byte* data, size_t size) {
        std::cout << "收到 " << size << " 字节: ";
        for (size_t i = 0; i < size; ++i) {
            std::cout << std::hex << static_cast<int>(data[i]) << " ";
        }
        std::cout << std::endl;
    });

    // 设置错误回调
    port.setErrorCallback([](csp::ErrorCode error, const std::string& message) {
        std::cerr << "错误: " << message << std::endl;
    });

    // 启动异步接收
    port.startAsyncReceive();

    // 主线程等待
    std::cout << "按 Enter 键退出..." << std::endl;
    std::cin.get();

    // 停止异步接收
    port.stopAsyncReceive();

    return 0;
}
```

### 示例3：使用 Future 异步操作

```cpp
#include "SerialPort.h"
#include <iostream>
#include <future>

int main() {
    csp::SerialPort port;

    if (!port.open("COM1", csp::SerialConfig::config_115200_8N1())) {
        return 1;
    }

    // 异步发送
    auto writeFuture = port.writeAsync("Hello, World!");

    // 异步接收
    auto readFuture = port.readAsync(100);

    // 等待发送完成
    auto writeResult = writeFuture.get();
    if (writeResult) {
        std::cout << "发送了 " << writeResult.value() << " 字节" << std::endl;
    }

    // 等待接收完成
    auto readResult = readFuture.get();
    if (readResult) {
        std::cout << "接收了 " << readResult.value().size() << " 字节" << std::endl;
    }

    return 0;
}
```

### 示例4：控制线操作

```cpp
#include "SerialPort.h"
#include <iostream>

int main() {
    csp::SerialPort port;

    if (!port.open("COM1", csp::SerialConfig::config_115200_8N1())) {
        return 1;
    }

    // 设置 DTR 和 RTS
    port.setDTR(true);
    port.setRTS(true);

    // 读取控制线状态
    auto cts = port.getCTS();
    auto dsr = port.getDSR();
    auto cd = port.getCD();
    auto ri = port.getRI();

    if (cts) std::cout << "CTS: " << (cts.value() ? "高" : "低") << std::endl;
    if (dsr) std::cout << "DSR: " << (dsr.value() ? "高" : "低") << std::endl;
    if (cd)  std::cout << "CD:  " << (cd.value() ? "高" : "低") << std::endl;
    if (ri)  std::cout << "RI:  " << (ri.value() ? "高" : "低") << std::endl;

    // 发送 Break 信号
    port.sendBreak(csp::Duration(500));  // 500ms

    return 0;
}
```

### 示例5：自定义配置

```cpp
#include "SerialPort.h"

int main() {
    csp::SerialPort port;

    // 创建自定义配置
    csp::SerialConfig config;
    config.baudRate = csp::BaudRate::BR_38400;
    config.dataBits = csp::DataBits::Seven;
    config.stopBits = csp::StopBits::Two;
    config.parity = csp::Parity::Even;
    config.flowControl = csp::FlowControl::Hardware;
    config.readTimeout = csp::Duration(2000);  // 2秒超时
    config.writeTimeout = csp::Duration(2000);

    if (!port.open("COM1", config)) {
        return 1;
    }

    // 动态修改配置
    port.setBaudRate(csp::BaudRate::BR_115200);

    return 0;
}
```

## 错误处理

本库使用 `Result<T>` 类型进行错误处理，类似于 Rust 的 `Result` 或 C++23 的 `std::expected`。

```cpp
auto result = port.read(100);

if (result) {
    // 成功
    auto& data = result.value();
    // 或使用 *result
} else {
    // 失败
    std::cerr << "错误码: " << static_cast<int>(result.error()) << std::endl;
    std::cerr << "错误信息: " << result.errorMessage() << std::endl;
}

// 使用 valueOr 提供默认值
auto data = result.valueOr(csp::ByteBuffer{});
```

### 错误码

| 错误码 | 说明 |
|--------|------|
| Success | 成功 |
| InvalidParameter | 无效参数 |
| NotOpen | 串口未打开 |
| AlreadyOpen | 串口已打开 |
| Timeout | 操作超时 |
| OpenFailed | 打开失败 |
| PortNotFound | 串口不存在 |
| PermissionDenied | 权限不足 |
| PortBusy | 串口被占用 |
| ConfigFailed | 配置失败 |
| ReadFailed | 读取失败 |
| WriteFailed | 写入失败 |
| BufferOverflow | 缓冲区溢出 |
| Busy | 资源被另一模式占用（如异步接收期间调用同步 `read`） |
| Unsupported | 当前平台/设备不支持该功能 |

## 平台特定说明

### Windows

- 串口名称格式：`COM1`、`COM2`…；也接受 `\\.\COM3` 形式
- 支持 1.5 停止位、Mark/Space 校验
- 使用 SetupAPI 枚举串口，读取描述、厂商、硬件 ID、实例 ID
- 使用 Overlapped I/O 实现读写超时与异步接收
- 缓冲区与超时通过 `SetCommState` / `SetCommTimeouts` 设置

### Linux

- 串口名称格式：`/dev/ttyS*`、`/dev/ttyUSB*`、`/dev/ttyACM*`、`/dev/ttyAMA*`、
  `/dev/ttyTHS*`、`/dev/rfcomm*` 等
- 从 `/sys/class/tty/*/device` 读取 USB 厂商、产品名、序列号与 VID/PID
- **不支持** 1.5 停止位、Mark/Space 校验（返回 `InvalidParameter`）
- 使用 `poll()` 精确控制超时，不依赖 `VTIME` 的 100ms 粒度
- 非标准波特率通过 `termios2` + `BOTHER` 设置（需驱动支持）

### macOS

- 通过 IOKit 枚举 `/dev/tty.*` 与 `/dev/cu.*`
- 非标准波特率通过 `IOSSIOSPEED` 设置
- 其余功能与 Linux 共享 termios 实现路径

## 线程安全

- 所有公共方法都是线程安全的，可从多个线程并发调用
- 设备 I/O 由内部互斥锁串行化，元数据（端口名、配置）使用独立锁，避免读写阻塞配置查询
- `PortStatistics` 全部为原子操作，可无锁并发读取
- 回调在接收线程中执行；**在回调内调用 `stopAsyncReceive()` / `close()` 是安全的**
  （不会自我 `join` 造成死锁），但不要在回调内销毁 `SerialPort` 对象本身
- 异步接收运行期间调用同步 `read()` 会返回 `Busy`，避免两个消费者抢同一数据流

## 示例程序

编译后的示例程序位于 `build/bin/examples/` 目录：

```bash
# 基本使用示例
./example_basic [端口名] [波特率]
./example_basic COM1 115200

# 串口枚举示例（-v 显示厂商/序列号/VID:PID，--watch 监听插拔）
./example_enumerate [-v] [--watch]

# 异步接收示例
./example_async [端口名] [波特率]
```

## 测试

### 单元测试（无需硬件）

覆盖 `Result`/`PortInfo`/`SerialConfig` 校验、错误码、moved-from 对象安全、枚举排序、
`PortWatcher` 生命周期等纯逻辑路径，可在任何环境运行：

```bash
cmake -S . -B build -DCSERIALPORT_BUILD_TESTS=ON
cmake --build build
ctest --test-dir build --output-on-failure -LE manual
# 或使用便捷目标
cmake --build build --target run_tests
```

### 实机 / 回环测试

`tests/test_loopback.cpp` 会打开真实串口，验证读写、统计、异步回调、重启接收、
回调内停止、4096 字节大块传输等端到端行为。它被标记为 `manual`，
不会进入默认 ctest 全量运行。

```bash
# 指定两个物理串口（需交叉连接 TX/RX 或用 USB-TTL 对连线）
./build/bin/tests/test_loopback COM3 COM4

# 不传参数：自动挑选可用端口，只有单端口时降级为单端口自测
./build/bin/tests/test_loopback
```

Linux/macOS 上可以用 pty 虚拟串口对运行，无需任何硬件：

```bash
./scripts/run_pty_loopback.sh build
```

### CI

GitHub Actions（`.github/workflows/ci.yml`）覆盖：

| 平台 | 编译器 |
|------|--------|
| Windows | MSVC 2022 (x64) |
| Windows | MinGW-w64 (GCC) |
| Ubuntu 24.04 | GCC |
| Ubuntu 24.04 | Clang |
| macOS 14 | AppleClang |

CI 会构建静态库/动态库/示例/测试，运行单元测试，在 Linux 上用 pty 运行实机回环，
并验证 `cmake --install` 后其他项目能通过 `find_package(CSerialPort)` 正常消费。

## 集成到自己的项目

### 作为子目录（推荐）

```cmake
add_subdirectory(third_party/CSerialPort)
target_link_libraries(my_app PRIVATE CSerialPort::CSerialPort)
```

`CSerialPort::CSerialPort` 优先指向静态库；只构建动态库时指向动态库。
也可显式使用 `CSerialPort::static` 或 `CSerialPort::shared`。

### 安装后使用

```bash
cmake -S . -B build -DCMAKE_INSTALL_PREFIX=/usr/local
cmake --build build && cmake --install build
```

```cmake
find_package(CSerialPort CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE CSerialPort::CSerialPort)
```

## 许可证

本项目采用 MIT 许可证。详见 [LICENSE](LICENSE) 文件。

## 贡献

欢迎提交 Issue 和 Pull Request！提交前请确认：

1. 在 Windows 与 Linux 上均能编译通过（`-Wall -Wextra -Wpedantic` 无警告）
2. `ctest -LE manual` 全部通过
3. 涉及读写路径的改动，补充 `tests/test_loopback.cpp` 中的端到端用例
4. 公共 API 变更需同步更新 README 的 API 参考

## 联系方式

- 作者：CSerialPort Team
- 博客：https://blog.csdn.net/liquanhai
