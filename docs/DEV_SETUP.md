# Development Environment Setup

*For LicheeRV Nano & MilkV Duo (256M)*

## 1. Introduction

It is convenient to set up a development environment for **LicheeRV Nano** or **MilkV Duo (256M)**, as both share the **SG2002** SoC with the `XuanTie C906` RISC-V core.

Thanks to the open-source **RuyiSDK** from PLCT Lab for the toolchain, and **XMake** for an efficient build system like brief code and package CI/CD.

> [!IMPORTANT]
> Before setting up, please choose the operating system that fits your needs based on the CoreMark benchmarks below. Both tests were conducted on the SG2002 SoC using the `gnu-plct-xthead` toolchain with optimization flags: `-O3 -funroll-loops -march=rv64gc_xtheadc -mabi=lp64d`.
>
> | OS Image | Score | Characteristics | Recommended For |
> | :--- | :--- | :--- | :--- |
> | **Official Buildroot** | **3219.3** | Lightweight, No background overhead, Fast boot. | Production, Real-time control, Edge AI inference (max performance). |
> | **Ubuntu 22.04** | 2403.1 | Full-featured, `apt` support, High system overhead (~20%). | On-board development, Python/Docker users, Beginners. |
> * **Choose Buildroot** if you need raw performance or fast startup.
> * **Choose Ubuntu** if you need a comfortable compilation environment on the board itself.

## 2. Hardware Specifications & Differences

Both boards are powered by the SG2002, so the software environment (Compiler/Toolchain) is identical. The main differences lie in form factor and pin definitions.

![sg2002-arch](./assets/sg2002_arch.jpg)

| Feature     | LicheeRV Nano                                             | MilkV Duo (256M)                                                                |
| :---------- | :-------------------------------------------------------- | :------------------------------------------------------------------------------ |
| **SoC**     | SG2002                                                    | SG2002                                                                          |
| **Core**    | C906 @ 1GHz (RV64GCV + XThead)                            | C906 @ 1GHz (RV64GCV + XThead)                                                  |
| **Memory**  | 256MB DDR3 (SIP)                                          | 256MB DDR3 (SIP)                                                                |
| **NPU**     | 1 TOPS @ INT8                                             | 1 TOPS @ INT8                                                                   |
| **Network** | **Built-in WiFi or Ethernet** (ONLY for specific version) | **None** (No built-in WiFi/Ethernet, requires USB-C RNDIS or external IO Board) |

> [!TIP]
> **For MilkV Duo Users:**
> Since the MilkV Duo (256M) lacks built-in networking, you will rely on the USB-C RNDIS (simulated network card) for the initial setup in **STEP 1.4**, unless you attach an external USB WiFi dongle or an Ethernet expansion board.
> It's more directly to follow the [getting started](https://milkv.io/docs/duo/getting-started/duo256m) of  MilkV Duo (256M) .

### LicheeRV Nano Pinout
![licheerv-nano-pinout](./assets/licheerv_nano_pinout.jpg)

## STEP 1: Target Board Environment

### 1.1 Download OS Image

Download the image according to your choice (Ubuntu or Buildroot). Here we use the Ubuntu image as an example for the LicheeRV Nano:

> [!TIP]
> if you wanna flash other images，you can check [ruyi support matrix](https://matrix.ruyisdk.org/) out for every singal board.

```bash
wget https://github.com/Z841973620/licheervnano-ubuntu/releases/download/jammy/licheervnano-ubuntu22.04.img.xz
xz -d licheervnano-ubuntu22.04.img.xz
```

### 1.2 Flash to SD Card

**Warning:** Be extremely careful with the `of=/dev/sdX` command. Selecting the wrong drive will wipe your computer's data.

1.  **Identify your SD card:**
    Run `lsblk` and look for a device matching your SD card's size (e.g., `/dev/sdb` or `/dev/mmcblk0`).

2.  **Flash the image:**
    ```bash
    # Replace /dev/sdX with your actual SD card device
    sudo dd if=licheervnano-ubuntu22.04.img of=/dev/sdX bs=1M status=progress conv=fsync
    ```

3.  **Verify Success:**
    *   **No Error Message:** `dd` should report records in/out and transfer speed.
    *   **Partition Check:** Run `lsblk` again. You should now see two distinct partitions on the SD card (usually a smaller FAT32 boot partition and a larger EXT4 root partition).
    *   **Mount Check:** Unplug and replug the SD card. Your OS should automatically mount the partitions (e.g., `boot` and `rootfs`). If they mount and you can see files inside, flashing was successful.

### 1.3 Configure WiFi (Before first booting, Optional for WIFI Connection)

To avoid needing a serial cable or keyboard, configure WiFi before the first boot.

1.  **Locate the Netplan config:**
    Navigate to the `root` partition of the SD card.
    ```bash
    # Example path, adjust to where your PC mounted the SD card
    sudo gedit /media/$USER/root/etc/netplan/01-netcfg.yaml
    ```

2.  **Edit Configuration:**
    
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

    and then finish with:
    ```bash
    # Safely unmount to prevent data corruption
    sudo umount /media/$USER/boot  
    sudo umount /media/$USER/root 
    sudo sync
    ```

### 1.4 Boot and SSH Setup

Insert the SD card into the board, connect the USB-C port to your computer.

1.  **Host Network Setup (RNDIS):**
    The board acts as a USB network device.
    ```bash
    # Find the new USB network interface name (e.g., enx..., usb0)
    ip addr
    
    # Assign the gateway IP defined in netplan
    sudo ip addr add 192.168.137.1/24 dev ${USB_PORT_NAME}
    sudo ip link set ${USB_PORT_NAME} up
    ```

2.  **SSH Connection:**
    ```bash
    ssh root@192.168.137.2
    # Default Password: ubuntu
    ```

3.  **Post-Install Setup (Optional but Recommended):**
    Standardize your development environment (e.g., for "Awakelion Dart Board").

    ```bash
    # Create a new user 'rm'
    sudo useradd -m -s /bin/bash rm
    sudo passwd rm
    sudo usermod -aG sudo rm

    # Set Hostname
    sudo hostnamectl set-hostname awakelion-dartboard

    # Reboot to apply changes
    sudo reboot
    ```

    You can now login via: `ssh rm@awakelion-dartboard.local`

## STEP 2: Host Developing Environment

### 2.1 Install `ruyi` Package Manager

`Ruyi` manages the RISC-V toolchains and environments. here we use `gnu-plct-xthead` as cross compiling toolchain, and do not integrate with `qemu`, if you choose other toolchains or `qemu`, please refer to [env tutorial of ruyisdk](https://ruyisdk.org/docs/Package-Manager/intergration/). ruyi provides several ways to install, here choose `wget` and `pip`.

```bash
# approach 1: wget installation

# check host platform
uname -m

# if host platform is x86_64:
wget https://mirror.iscas.ac.cn/ruyisdk/ruyi/tags/0.43.0/ruyi-0.43.0.amd64
# if host platform is aarch64:
wget https://mirror.iscas.ac.cn/ruyisdk/ruyi/tags/0.43.0/ruyi-0.43.0.arm64
# if host platform is riscv64: 
wget https://mirror.iscas.ac.cn/ruyisdk/ruyi/tags/0.43.0/ruyi-0.43.0.riscv64

# after downloading
chmod +x ./${DOWNLOAD_THING}
sudo cp -v ./${DOWNLOAD_THING} /usr/local/bin/ruyi

# approach 2: pip installation (you should manage venv by yourself)
pip install ruyi

# check it out
ruyi version
```

if terminal output is like:

```bash
Ruyi x.xx.x

Running on xxx/xxx.

Copyright (C) Institute of Software, Chinese Academy of Sciences (ISCAS).
All rights reserved.
License: Apache-2.0 <https://www.apache.org/licenses/LICENSE-2.0>

This distribution of ruyi contains code licensed under the Mozilla Public
License 2.0 (https://mozilla.org/MPL/2.0/). You can get the respective
project's sources from the project's official website:

* certifi: https://github.com/certifi/python-certifi

```

that mean success, or check [website](https://ruyisdk.org/docs/Package-Manager/installation) for troubleshooting.

### 2.2 Create Virtual Environment

well, in my opinion, the anwser is **1 + 1 > 2**!

```bash
#download target toolchain
ruyi install gnu-plct-xthead

# Create environment for MilkV Duo / LicheeRV Nano (Both are SG2002)
ruyi venv -t gnu-plct-xthead milkv-duo ./sg2002-venv

# Activate the environment on bash
source ./sg2002-venv/bin/ruyi-activate

# Verify the compiler is accessible
riscv64-plctxthead-linux-gnu-gcc --version
```

if terminal output is like:

```bash
riscv64-plctxthead-linux-gnu-gcc (RuyiSDK 20XXXXXX Xuantie-Sources Xuantie-binutils-8ee62aac8606 Xuantie-gcc-c2e0bcc86d1f Xuantie-glibc-29dd660835c5) XX.X.X 20XXXXXX
Copyright (C) 20XX Free Software Foundation, Inc.
This is free software; see the source for copying conditions.  There is NO
warranty; not even for MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
```

that mean another big W you obtained.

### STEP 3: `ruyi` with `xmake`?

Here is the continuation of your document. I have incorporated the final, tested `xmake.lua` configuration that solves the cross-compilation path issues and enables C++20/C906 optimizations automatically.

***

## STEP 3: Build with `xmake`

We will now configure `xmake` to automatically use the `gnu-plct-xthead` toolchain from the Ruyi environment. This setup ensures that every build uses the correct C906 optimizations (`xtheadc` extensions) and handles static linking for portability.

### 3.1 Install XMake

```bash
curl -fsSL https://xmake.io/shget.text | bash
source ~/.bashrc
```

### 3.2 Integrate with your own project
Please refer to [xmake.lua](./../xmake.lua).
Since the toolchain is hardcoded in the `xmake.lua` file, you don't need code complex commands.

**1. Activate the Environment**
```bash
source ./${YOUR_RUYI_VENV_FOLDER}/bin/ruyi-activate
```

**2. Compile**
```bash
xmake f -m release && xmake
```

### 3.3 Deploy and Run

Transfer the binary to the board.

```bash
# 1. Upload
scp build/linux/riscv64/release/demo_sg2002 rm@awakelion-dartboard.local:/home/rm/
```
Now you can run your project on-board successfully! 

### STEP 4: Integrate with `ruyi-vscode-extension` (Optional)

Now you can download ruyi vscode-extension file (file extension: `.vsix`) from [github releases](https://github.com/ruyisdk/ruyisdk-vscode-extension/releases/), after downloading, you can install it in `extension` of dock, then click `...` upper right corner of current page, the last step just click `load VSIX file...` and load your downloaded vscode-extension file. 