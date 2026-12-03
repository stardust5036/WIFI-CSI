# Rust CSI 存在检测服务

服务接收本仓库 `wifi_sensing_demo` 固件发送的 CSIU v1 原始 IQ 数据，默认监听 UDP `0.0.0.0:5005`，无需第三方 Rust crate。固件需能把 UDP 数据发到服务所在主机。如果两个 CSI 服务运行在同一台主机，请为它们配置不同端口。

## 编译与运行

在本目录执行以下命令。Windows 下可执行文件为 `target\release\csi_presence_service.exe`。

```sh
cargo build --release
./target/release/csi_presence_service --collect
./target/release/csi_presence_service
```

两个模式均支持 `--bind <IPv4>` 和 `--port <端口>`。`room` 保存在可执行文件所在目录，部署时该目录须可写。

## 采集空房基准

1. 保持 ESP 设备发包，启动 `--collect`，在 10 秒倒计时内离开房间。
2. 房间保持无人 30 秒。服务按秒汇总 CSI。每个有效窗口至少需要 5 个有效帧，每个链路至少需要 20 个有效窗口。
3. 服务写入 `room` 后退出。没有任何链路达到要求时，服务报错退出并保留旧基准。

基准按源 MAC、IQ 格式和子载波数区分。传感器位置、信道或主要室内布局变化后，应重新采集。固定同一个接收设备向此服务发送数据。

## 读取结果

标准输出每秒更新，`present` 表示有人，`absent` 表示无人，`unknown` 表示有效 CSI 不足或状态待确认。多条链路各自输出结果。

```text
link=001122334455/0/64 presence=present mode=calibrated score=1.542
```

校准模式同时比较归一化子载波幅度形状与帧间变化，连续异常才判定有人，并用更长的回落时间确认无人。首次运行会创建默认 `room`，没有对应基准的链路使用固定动态阈值并标记 `mode=default`。默认模式对静止人员的检出能力有限，实际准确率需在部署房间验证。
