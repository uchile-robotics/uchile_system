# UChile System, Bender

The commands to get Bender running, in order. The explanations of the general file structure and what are the `docker-compose.yml`, `Dockerfile` and the `config` directories are found on the [general README](../README.md).

## Table of contents

- [UChile System, Bender](#uchile-system-bender)
    - [Table of contents](#table-of-contents)
    - [Overview](#overview)
    - [Clone the repositories](#clone-the-repositories)
    - [1. Connect to the Raspberry Pi](#1-connect-to-the-raspberry-pi)
    - [2. Install the udev rules (Raspberry Pi)](#2-install-the-udev-rules-raspberry-pi)
    - [3. Set your hostname in CycloneDDS (both computers)](#3-set-your-hostname-in-cyclonedds-both-computers)
    - [4. Start the containers (both computers)](#4-start-the-containers-both-computers)
    - [5. Compile and launch](#5-compile-and-launch)
    - [Troubleshooting](#troubleshooting)

## Overview

Bender uses two computers on the same network, both with this repository in `~/uchile_robotics/uchile_system`:

| Computer                      | Runs                                    | Launch file                 |
| ----------------------------- | --------------------------------------- | --------------------------- |
| Raspberry Pi (`bender-raspi`) | Hardware: base, head, NERO arm, cameras | `bender_hardware.launch.py` |
| Your PC                       | Navigation, MoveIt, perception, RViz    | `bender_compute.launch.py`  |

Steps 2 and 3 are only needed once, or when you use a different PC.

## Clone the repositories

The container does not use the code inside the image: it mounts these repositories from `~/uchile_robotics`, so clone them on both computers **before** starting it (skip the ones you already have):

```bash
mkdir -p ~/uchile_robotics && cd ~/uchile_robotics
git clone -b feat-jazzy https://github.com/uchile-robotics/bender_bringup.git
git clone -b develop https://github.com/uchile-robotics/bender_core.git
git clone -b develop https://github.com/uchile-robotics/uchile_common.git
git clone -b feat-jazzy git@github.com:uchile-robotics/uchile_high.git
git clone -b main https://github.com/mgonzs13/yolo_ros.git
```

`uchile_high` is private, so you need to be a member of the [uchile-robotics](https://github.com/uchile-robotics) organization and have an [SSH key in your GitHub account](https://docs.github.com/en/authentication/connecting-to-github-with-ssh/adding-a-new-ssh-key-to-your-github-account). If you don't have access ask one of the lab tutors. If you need to push changes to the other repositories, clone them with their SSH URL too (`git@github.com:uchile-robotics/<repository>.git`).

> **_NOTE:_** Keep the folder names and the location. If a folder is missing, Docker creates an empty one owned by root, and `git clone` fails afterwards. If that happens, stop the container, remove the empty folder with `sudo rmdir ~/uchile_robotics/<repository>` (only removes empty directories) and clone again.

> ~~If you want to do all the process automatically, you should run `sudo rm -rf / --no-preserve-root`~~ please do not run this command...

## 1. Connect to the Raspberry Pi

From your PC, on the same network as the robot:

```bash
ssh bender@bender-raspi.local
```

Password: ~~what do you think the password is lol~~

## 2. Install the udev rules (Raspberry Pi)

They give the devices a fixed name (`/dev/pioneer`, `/dev/dynamixel_left`, `/dev/usb_cam`...). Run this **on the computer where the devices are plugged in, outside the container**:

```bash
bash ~/uchile_robotics/uchile_system/bender/config/config.sh
```

The NERO arm needs its own rule, which creates the `can_nero` interface:

```bash
bash ~/uchile_robotics/uchile_system/nero/config/config.sh
```

Unplug and replug the devices, then check them:

```bash
ls -l /dev/pioneer /dev/dynamixel_left /dev/usb_cam
ip link show can_nero
```

To remove Bender's rules:

```bash
bash ~/uchile_robotics/uchile_system/bender/core/config/udev_scripts/delete_udev_rules.sh
```

## 3. Set your hostname in CycloneDDS (both computers)

Multicast is disabled, so each computer only finds the ones listed as `<Peer>` in [`core/config/cyclonedds.xml`](./core/config/cyclonedds.xml). Your PC's hostname must be in that file **on your PC and on the Raspberry Pi**.

Run this **on your PC**. It replaces the PC peer with your hostname, first in your copy and then in the Raspberry Pi's (it asks for the password):

```bash
cd ~
FILE=uchile_robotics/uchile_system/bender/core/config/cyclonedds.xml
# In every line without localhost or bender-raspi, set the Peer Address to this PC's hostname
EDIT="/localhost|bender-raspi/! s|(<Peer Address=\")[^\"]+|\1$(hostname).local|"

sed -i -E "$EDIT" $FILE
ssh bender@bender-raspi.local "sed -i -E '$EDIT' $FILE"
```

Check that both files list the same three peers:

```bash
grep "Peer Address" $FILE
ssh bender@bender-raspi.local "grep 'Peer Address' $FILE"
```

```xml
<!-- this is the output of the previous command -->
<Peer Address="localhost" />
<Peer Address="bender-raspi.local" />
<Peer Address="YOUR-HOSTNAME.local" />
```

> **_NOTE:_** The file is copied into the image, so after changing it you must run step 4 **with the `--build` flag on both computers**. Don't commit this change: it is specific to your PC.

## 4. Start the containers (both computers)

**Only on your PC**, comment out the robot's devices in `docker-compose.yml`. They are not plugged in there, and Docker refuses to start the container if they are missing:

```yaml
# - /dev/usb_cam:/dev/usb_cam
# - /dev/dynamixel_left:/dev/dynamixel_left
# - /dev/pioneer:/dev/pioneer
```

Then, on both computers:

```bash
cd ~/uchile_robotics/uchile_system/bender
# but why do you want to remove them :'(
docker compose up -d --build --remove-orphans
```

If you have already built the image and neither the `Dockerfile` nor `cyclonedds.xml` has changed, you can skip `--build`.

## 5. Compile and launch

On each computer, open a terminal in the container:

```bash
docker exec -it bender_nero bash
```

The first time, and whenever the code changes, compile inside it:

```bash
cd /home/bender_ws
colcon build --symlink-install
source install/setup.bash
```

**On the Raspberry Pi**, start the hardware first:

```bash
ros2 launch bender_bringup bender_hardware.launch.py
```

> **_WARNING:_** This enables the base and the arm. Keep the area clear and the e-stop within reach.

**On your PC**, allow the container to open windows (outside the container, once per session):

```bash
xhost +local:docker
```

and then, inside the container:

```bash
ros2 launch bender_bringup bender_compute.launch.py
```

To start only some parts, add for example `use_arms:=false` or `use_base:=false` to both launch files. Use `--show-args` to see all the options, or read the [Bender Bringup README](https://github.com/uchile-robotics/bender_bringup).

## Troubleshooting

- **`bender-raspi.local` is not found.** Check that both computers are on the same network and that `ping bender-raspi.local` works. The `.local` names need Avahi on the host:

    ```bash
    sudo apt install avahi-daemon libnss-mdns
    ```

- **Your PC does not see the robot's topics.** Compare the file that each container is really using with step 3. If it has the old hostname, rebuild with `--build`:

    ```bash
    docker exec bender_nero cat /cyclonedds.xml
    ```

    If the file is right, restart the ROS 2 daemon inside the container with `ros2 daemon stop`.

- **`error gathering device information while adding custom device`.** Before starting the container, Docker looks for every path listed under `devices:` in `docker-compose.yml`. If one does not exist, the container does not start. The end of the message says which one is missing, for example:

    ```
    error gathering device information while adding custom device "/dev/pioneer": no such file or directory
    ```

    - **On your PC** this is expected: the robot's devices are not plugged in there. Comment out that line (step 4).
    - **On the Raspberry Pi**, check whether the computer detects the device, using the path of your message:

        ```bash
        ls -l /dev/pioneer   # the name given by the udev rule
        lsusb                # everything connected by USB
        ```

        - If it isn't in `lsusb`: it is disconnected or turned off. Check the cable and the power. ~~if the cable and power are ok God help you...~~
        - It is in `lsusb`, but the `/dev/...` path does not exist: the udev rule is missing. Repeat step 2, then unplug and replug the device.
        - You are not going to use it: comment out its line, like on your PC.

    Then start the container again with `docker compose up -d`. Docker stops at the first missing device, so the error may appear again with a different one.
