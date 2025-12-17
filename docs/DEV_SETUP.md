# Development Environment Setup

*For LicheeRV Nano or MilkV Duo (256M)*

## Introduction

It's convenient to set up a development environment for `LicheeRV Nano` or `MilkV Duo (256M)` since both use the `SG2002` SoC with the `XuanTie C906` RISC-V core.

Thanks to the open-source `RuyiSDK` from PLCT Lab, we have access to useful toolkits specifically designed for RISC-V chip development.

On the other hand, `xmake` is an awesome build tool for easy cross-compiling with more concise syntax than `cmake`, and enables fast CI/CD workflows. Don't miss `xrepo` which integrates with `xmake`, it provides a large collection of open-source libraries like `opencv`, `ceres-solver`, and etc. You can even build private repositories for third-parties or your own packages.

## Hardware Specifications

| Item         | Specification                                     |
| ------------ | ------------------------------------------------- |
| Board        | LicheeRV Nano / MilkV Duo 256M                    |
| SoC          | SG2002                                            |
| CPU          | XuanTie C906 @ 1GHz (RV64GCV + XThead extensions) |
| Architecture | RISC-V 64-bit                                     |

## Tools

| Tool                                                                                      | Description                               |
| ----------------------------------------------------------------------------------------- | ----------------------------------------- |
| [Ruyi Package Manager](https://ruyisdk.org/)                                              | RISC-V toolchain and SDK manager          |
| [Ruyi Support Matrix](https://github.com/ruyisdk/support-matrix)                          | Board compatibility information           |
| [Ruyi VSCode Extension](https://marketplace.visualstudio.com/items?itemName=ruyisdk.ruyi) | IDE integration                           |
| [XMake](https://xmake.io/)                                                                | Build tool with cross-compilation support |
| [XRepo](https://xrepo.xmake.io/)                                                          | Package repository for `xmake`            |

---

## SETP 1: Target board environment

### 1.1 Download OS image

> [!NOTE]
> you can find different os images from [support matrix](https://matrix.ruyisdk.org/table/), including various linux distro(Debian, Ubuntu, Buildroot and etc.), RTOS(FreeRTOS, zephyr, RTThread and etc.), according to [PLCT's platform support](https://ruyisdk.org/docs/Other/platform-support/).
> 
```bash
wget https://github.com/Z841973620/licheervnano-ubuntu/releases/download/jammy/licheervnano-ubuntu22.04.img.xz
xz -d licheervnano-ubuntu22.04.img.xz
```

### 1.2 Flash to SD card

```bash
# Check SD card device name
lsblk

# Flash (assuming SD card is /dev/sda)
sudo dd if=${SPECIFIC_IMG_NAME}.img of=/dev/sda bs=1M status=progress
sudo sync
```

### 1.3 Configure WIFI (before first booting)

after flashing, the SD card will have two partitions: boot and root. you gonna configure the WIFI you wanna connect to.

```bash
# open WIFI configuration
sudo gedit /media/$USER/root/etc/netplan/01-netcfg.yaml
```

Configuration is here, **NOTE that** you should configure WIFI name and its password on yourself.

```bash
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
        "WIFI_NAME":
          password: "WIFI_PASSWORD"
```

after that, sync and umount SD card and insert it into your board.

```
# Finish flashing
sudo umount /media/$USER/boot  
sudo umount /media/$USER/root 
```

### 1.4 Boot and SSH

Insert SD card into the board, connect USB to your computer.

```bash
# Configure host USB network IP
sudo ip addr add 192.168.137.1/24 dev ${USB_PORT_NAME}
sudo ip link set ${USB_PORT_NAME} up

# SSH connection
ssh root@192.168.137.2
# Or use mDNS
ssh root@licheervnano.local
# Password: ubuntu
```
for board integration in the future (assume that you gotta make a lot of this boards), you should setup name and host. here i provide a standard for `awakelion dart board`. 

```bash
# Create new user named `rm`
sudo useradd -m -s /bin/bash rm
sudo passwd rm
sudo usermod -aG sudo rm

# Change hostname like `awakelion-dartboard`
sudo hostnamectl set-hostname awakelion-dartboard

# Reboot
sudo reboot
```

now you can login with `ssh rm@awakelion-dartboard.local`, and password is `rm`.

## STEP 2: Host developing environment

### 2.1 Install `ruyi` package manager

```bash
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

### 2.2 Create virtual environment
we just mentioned that licheerv-nano and milkv-duo(256M) use both SoC, so the virtual environment should be the same as:

```bash
# create development environment with `gnu-plct-xthead` toolchain
ruyi venv -t gnu-plct-xthead milkv-duo ./${YOUR_VENV_FOLDER_NAME}

# activate environment
source ./${YOUR_VENV_FOLDER_NAME}/bin/ruyi-activate

# verify toolchain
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