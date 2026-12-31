[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](https://opensource.org/licenses/MIT)
[![ubuntu24](https://img.shields.io/badge/-UBUNTU_24.04-orange?style=flat-square&logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/noble/)
[![jazzy](https://img.shields.io/badge/-JAZZY-blue?style=flat-square&logo=ros)](https://docs.ros.org/en/jazzy/index.html)

# Polar-Two

Differential Drive based robot with ROS 2 support. This is similar what the Turtlebot4 is.

![featured](docs/pics/polar-two/featured.png)

![cinematic-intro](docs/pics/polar-two/cinematic-intro.gif)

## Software

The onboard computer runs `Ubuntu 24.04` with `Docker` to run ROS 2 Jazzy. 

I used Docker because I wanted a seamless workflow when testing on my desktop and running on the actual robot (onboard PC)

I've implemented my own `ros2_control` hardware interface to expose the STM32 communication to joints that you can control with `ros2_control`

### Features

**Notable Features**
- Encoder-based Odometry ([diff_drive_controller](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html))
- LiDAR and [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) integration
- [Nav2](https://docs.nav2.org/)
- Gazebo Harmonic Simulation

**Other Features**
- Onboard (MCU) PID for velocity control of motors
- Custom Serial communication bridge between MCU and PC
- RGB Camera stream with OAK-D

**Planned Goals**
- RTAB Map
- `.service` files to launch at startup
- Apriltag detection
- Docking Station


## Hardware

The chassis is made of [2020 Aluminum Extrusion](https://www.amazon.com/dp/B08Y8M383Q?ref_=ppx_hzsearch_conn_dt_b_fed_asin_title_2&th=1).

### Computing and Sensors

<table>
  <tr>
    <td align="center">
        <a href="https://www.gmktec.com/products/gmktec-nucbox-g5-mini-pc-intel%C2%AE-alder-lake-n97?srsltid=AY6E961xY3LLlZSv8pmSII2EgykpSlxUgKWCOfPDnV7tpy1B5t70drbD">
            <img src="docs/pics/parts/n97.png" width="280" alt="n97">
            <br>
            GMKtec G5 N97
        </a>
    </td>
    <td align="center">
        <a href="https://shop.luxonis.com/products/oak-d?srsltid=AY6E963o7Vo03DTTa87VAtZWWVz_8j3pd90N9nMLqobFTtFB6elpK1V_">
            <img src="docs/pics/parts/oakd.png" width="280" alt="oakd">
            <br>
            OAK-D Depth Camera
        </a>
    </td>
    <td align="center">
        <a href="https://www.slamtec.com/en/lidar/a1">
            <img src="docs/pics/parts/rplidar.png" width="280" alt="rplidar">
            <br>
            RPLiDAR A1
        </a>
    </td>
  </tr>
</table>

### Motor Control

The STM32 board runs the custom firmware that the ros2 hardware interface talks to

<table>
  <tr>
    <td align="center">
        <a href="https://www.amazon.com/dp/B07GNGQ24C?ref_=ppx_hzsearch_conn_dt_b_fed_asin_title_7&th=1">
            <img src="docs/pics/parts/dc-motor.png" width="280" alt="dc-motor">
            <br>
            Brushed DC Motor with Encoder
        </a>
    </td>
    <td align="center">
        <a href="https://www.amazon.com/dp/B07BK1QL5T?ref_=ppx_hzsearch_conn_dt_b_fed_asin_title_6">
            <img src="docs/pics/parts/l298n.jpeg" width="280" alt="l298n">
            <br>
            L298N Motor Driver
        </a>
    </td>
    <td align="center">
        <a href="https://github.com/awesomeyooner/Tiny-Thinker">
            <img src="docs/pics/parts/tinythinker.jpg" width="280" alt="tinythinker">
            <br>
            Custom STM32 Board
        </a>
    </td>
  </tr>
</table>

### Power

I chose to use the Kobalt battery since it has a build in BMS and Lowes also had a sale

<table>
  <tr>
    <td align="center">
        <a href="https://www.lowes.com/pd/Kobalt-24-Volt-Max-4-Amp-Hour-Lithium-Power-Tool-Battery/1000061179">
            <img src="docs/pics/parts/kobalt.png" width="280" alt="kobalt">
            <br>
            Kobalt 24V MAX 4.0Ah Battery
        </a>
    </td>
    <td align="center">
        <a href="https://www.amazon.com/dp/B08Q2YKJ6Q?ref_=ppx_hzsearch_conn_dt_b_fed_asin_title_4">
            <img src="docs/pics/parts/LM2596S.jpeg" width="280" alt="LM2596">
            <br>
            LM2596S Buck Converter
        </a>
    </td>
    <td align="center">
        <a href="https://github.com/awesomeyooner/Tiny-Thinker">
            <img src="docs/pics/parts/power-board.png" width="280" alt="power-board">
            <br>
            Terminal Block
        </a>
    </td>
  </tr>
</table>

## Pictures

<table>
    <tr>
        <td align="center">
            <img src="docs/pics/polar-two/ISO-IRL.png" width="540" alt="ISO-IRL">
        </td>
        <td align="center">
            <img src="docs/pics/polar-two/ISO-CAD.png" width="540" alt="ISO-CAD">
        </td>
    </tr>
    <tr>
        <td align="center">
            <img src="docs/pics/polar-two/Front-IRL.png" width="540" alt="Front-IRL">
        </td>
        <td align="center">
            <img src="docs/pics/polar-two/Front-CAD.png" width="540" alt="Front-CAD">
        </td>
    </tr>
</table>

<table>
    <tr>
        <td align="center">
            <img src="docs/pics/polar-two/driving-autonomously.gif" alt="driving-autonomously">
        </td>
    </tr>
    <tr>
        <td align="center">
            <img src="docs/pics/polar-two/nav2.gif" alt="nav2">
        </td>
    </tr>
</table>

![ISO-Rviz](docs/pics/polar-two/ISO-RViz.png)

## Public CAD

If you want to checkout the CAD, here's the link to [Onshape](https://cad.onshape.com/documents/75f9abc2df443876c839bd11/w/8dde25fcfa4d879104f6fd10/e/b0c6af94739787444a4ebe31?renderMode=0&uiState=6b2c68adc810b4aa59b75ec6)