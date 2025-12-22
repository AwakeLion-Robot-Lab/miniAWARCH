# 开发环境搭建指南

*适用于 LicheeRV Nano 和 MilkV Duo (256M)*

## 1. 简介

为 **LicheeRV Nano** 或 **MilkV Duo (256M)** 搭建开发环境非常便捷，因为这两款开发板都搭载了基于 `XuanTie C906` RISC-V 核心的 **SG2002** SoC。

在此感谢PLCT实验室提供的开源 **RuyiSDK** 工具链，以及 **XMake** 构建系统，只需简洁的几行代码就能高效编译，同时可以像pip一样高效管理构建和包的 CI/CD。

> [!IMPORTANT]
> 在开始搭建之前，请根据下方的 CoreMark 跑分数据选择适合你的操作系统。这两项测试均在 SG2002 SoC 上进行，使用 `gnu-plct-xthead` 工具链，并开启了优化参数：`-O3 -funroll-loops -march=rv64gc_xtheadc -mabi=lp64d`。
>
> | 操作系统镜像 | 分数 | 特性 | 推荐用途 |
> | :--- | :--- | :--- | :--- |
> | **官方 Buildroot** | **3219.3** | 轻量级，无后台开销，启动极快。 | 生产环境，实时控制，边缘 AI 推理（性能最大化）。 |
> | **Ubuntu 22.04** | 2403.1 | 功能齐全，支持 `apt`，系统开销较高（约 20%）。 | 板上开发，Python/Docker 用户，初学者。 |
>
> * 如果你需要**极致性能**或**快速启动**，请选择 **Buildroot**。
> * 如果你需要**在板子上舒适地编译代码**，请选择 **Ubuntu**。

## 2. 硬件规格与差异

两款开发板均由 SG2002 驱动，因此软件环境（编译器/工具链）是完全通用的。主要区别在于外形尺寸和引脚定义。

![sg2002-arch](./assets/sg2002_arch.jpg)

| 特性     | LicheeRV Nano                         | MilkV Duo (256M)                                           |
| :------- | :------------------------------------ | :--------------------------------------------------------- |
| **SoC**  | SG2002                                | SG2002                                                     |
| **核心** | C906 @ 1GHz (RV64GCV + XThead)        | C906 @ 1GHz (RV64GCV + XThead)                             |
| **内存** | 256MB DDR3 (SIP)                      | 256MB DDR3 (SIP)                                           |
| **NPU**  | 1 TOPS @ INT8                         | 1 TOPS @ INT8                                              |
| **网络** | **板载 WiFi 或以太网** (仅限特定版本) | **无** (无板载 WiFi/网口，需通过 USB-C RNDIS 或外部扩展板) |

> [!TIP]
> **对于 MilkV Duo 用户：**
> 由于 MilkV Duo (256M) 缺少板载网络功能，除非你外接 USB WiFi 适配器或以太网扩展板，否则在 **步骤 1.4** 中你需要依赖 USB-C RNDIS（模拟网卡）进行初始设置。
> 我的建议是直接参考MilkV Duo (256M)的[官方教程](https://milkv.io/zh/docs/duo/getting-started/duo256m)。

### LicheeRV Nano 引脚图
![licheerv-nano-pinout](./assets/licheerv_nano_pinout.jpg)

## 步骤 1：目标板环境

### 1.1 下载操作系统镜像

根据你的需求下载镜像（Ubuntu 或 Buildroot）。这里我们以 LicheeRV Nano 的 Ubuntu 镜像为例：

> [!TIP]
> 如果你想构建别的镜像，可以看看[支持矩阵](https://matrix.ruyisdk.org/)上的教程。

```bash
wget https://github.com/Z841973620/licheervnano-ubuntu/releases/download/jammy/licheervnano-ubuntu22.04.img.xz
xz -d licheervnano-ubuntu22.04.img.xz
```

### 1.2 烧录到 SD 卡

**警告：** 使用 `of=/dev/sdX` 命令时要极其小心。选错磁盘将会擦除你电脑上的数据。

1.  **确认你的 SD 卡设备名：**
    运行 `lsblk` 并寻找与你的 SD 卡容量相符的设备（例如 `/dev/sdb` 或 `/dev/mmcblk0`）。

2.  **烧录镜像：**
    ```bash
    # 将 /dev/sdX 替换为你的实际 SD 卡设备名
    sudo dd if=licheervnano-ubuntu22.04.img of=/dev/sdX bs=1M status=progress conv=fsync
    ```

3.  **验证成功：**
    *   **无错误信息：** `dd` 应该报告读写记录和传输速度。
    *   **分区检查：** 再次运行 `lsblk`。你应该能看到 SD 卡上出现了两个分区（通常是一个较小的 FAT32 boot 分区和一个较大的 EXT4 root 分区）。
    *   **挂载检查：** 拔出并重新插入 SD 卡。你的操作系统应该会自动挂载这些分区（例如 `boot` 和 `rootfs`）。如果你能看到里面的文件，说明烧录成功。

### 1.3 配置 WiFi（首次启动前，可选）

为了避免需要串口线或键盘，建议在首次启动前配置好 WiFi。

1.  **找到 Netplan 配置文件：**
    进入 SD 卡的 `root` 分区。
    ```bash
    # 示例路径，请根据你电脑实际挂载 SD 卡的位置进行调整
    sudo gedit /media/$USER/root/etc/netplan/01-netcfg.yaml
    ```

2.  **编辑配置：**
    *请确保严格遵守缩进（2个空格）。*
    
    ```yaml
    network:
      version: 2
      renderer: networkd
      ethernets:
        eth0:
          dhcp4: yes
          dhcp6: yes
        usb0:
          dhcp4: no
          dhcp6: no
          addresses: [192.168.137.2/24]
          routes:
            - to: default
              via: 192.168.137.1
          nameservers:
            addresses: [192.168.137.1]
      wifis:
        wlan0:
          dhcp4: yes
          dhcp6: yes
          access-points:
            "YOUR_WIFI_SSID":
              password: "YOUR_WIFI_PASSWORD"
    ```

    编辑完成后：
    ```bash
    # 安全卸载以防止数据损坏
    sudo umount /media/$USER/boot  
    sudo umount /media/$USER/root 
    sudo sync
    ```

### 1.4 启动与 SSH 设置

将 SD 卡插入开发板，通过 USB-C 接口连接到你的电脑。

1.  **主机网络设置 (RNDIS)：**
    开发板会作为一个 USB 网络设备出现。
    ```bash
    # 找到新的 USB 网络接口名称 (例如 enx..., usb0)
    ip addr
    
    # 分配在 netplan 中定义的网关 IP
    sudo ip addr add 192.168.137.1/24 dev ${USB_PORT_NAME}
    sudo ip link set ${USB_PORT_NAME} up
    ```

2.  **SSH 连接：**
    ```bash
    ssh root@192.168.137.2
    # 默认密码: ubuntu
    ```

3.  **安装后设置（可选但推荐）：**
    规范化你的开发环境（例如命名为 "Awakelion Dart Board"）。

    ```bash
    # 创建名为 'rm' 的新用户
    sudo useradd -m -s /bin/bash rm
    sudo passwd rm
    sudo usermod -aG sudo rm

    # 设置主机名
    sudo hostnamectl set-hostname awakelion-dartboard

    # 重启以应用更改
    sudo reboot
    ```

    现在你可以通过以下方式登录：`ssh rm@awakelion-dartboard.local`

## 步骤 2：主机开发环境

### 2.1 安装 `ruyi` 包管理器

`Ruyi` 用于管理 RISC-V 工具链和环境。这里教程是以`gnu-plct-xthead`作为交叉编译工具链，且没有使用ruyisdk提供的`qemu`，若需要用别的工具链或要集成`qemu`,请参考[ruyisdk虚拟环境例程](https://ruyisdk.org/docs/Package-Manager/intergration/)。官方提供了多种安装途径，这里展示通过`wget`和`pip`安装。

```bash
# 方式一：wget安装

# 检查主机架构
uname -m

# 如果主机是 x86_64:
wget https://mirror.iscas.ac.cn/ruyisdk/ruyi/tags/0.43.0/ruyi-0.43.0.amd64
# 如果主机是 aarch64:
wget https://mirror.iscas.ac.cn/ruyisdk/ruyi/tags/0.43.0/ruyi-0.43.0.arm64
# 如果主机是 riscv64: 
wget https://mirror.iscas.ac.cn/ruyisdk/ruyi/tags/0.43.0/ruyi-0.43.0.riscv64

# 下载完成后
chmod +x ./${DOWNLOAD_THING}
sudo cp -v ./${DOWNLOAD_THING} /usr/local/bin/ruyi

# 检查版本
ruyi version

# 方式二：pip安装（venv自行管理）
pip install ruyi
```

如果终端输出类似以下内容：

```bash
Ruyi x.xx.x

Running on xxx/xxx.
...
```

这意味着安装成功，否则请查看 [官网](https://ruyisdk.org/docs/Package-Manager/installation) 进行故障排查。

### 2.2 创建虚拟环境

我们使用 **gnu-plct-xthead** 工具链，它支持特定的 C906 向量指令和优化。

```bash
# 下载目标工具链
ruyi install gnu-plct-xthead

# 为 MilkV Duo / LicheeRV Nano (均为 SG2002) 创建环境
ruyi venv -t gnu-plct-xthead milkv-duo ./sg2002-venv

# 在 bash 中激活环境
source ./sg2002-venv/bin/ruyi-activate

# 验证编译器是否可用
riscv64-plctxthead-linux-gnu-gcc --version
```

如果终端输出类似以下内容：

```bash
riscv64-plctxthead-linux-gnu-gcc (RuyiSDK ...)
...
```

这意味着构建环境阶段大功告成！

## 步骤 3：在 `ruyi` 中使用 `xmake`

答案是 **1 + 1 > 2**！

### 3.1 安装 XMake

```bash
curl -fsSL https://xmake.io/shget.text | bash
source ~/.bashrc
```

### 3.2 集成到你自己的项目中

请参考本仓库提供的 [xmake.lua](./../xmake.lua)。
由于工具链配置已经硬编码在 `xmake.lua` 文件中，你不需要编写复杂的构建命令。

**1. 激活环境**
```bash
source ./${YOUR_RUYI_VENV_FOLDER}/bin/ruyi-activate
```

**2. 编译**
```bash
xmake f -m release && xmake
```

### 3.3 部署与运行

将二进制文件传输到开发板。

```bash
# 上传到目标板子
scp build/linux/riscv64/release/demo_sg2002 rm@awakelion-dartboard.local:/home/rm/
```

现在你可以在板子上成功运行你的项目了！

## 步骤 4：集成 `ruyi-vscode-extension`（可选）

现在你可以在[ruyi-vscode-extension releases](https://github.com/ruyisdk/ruyisdk-vscode-extension/releases/)下载vscode `.vsix`文件，在vscode的活动栏点击`拓展`，然后点击右上角的`...`，最下面一条就是`从VSIX安装...`，直接把下载的`.vsix`文件丢进去即可安装成功。