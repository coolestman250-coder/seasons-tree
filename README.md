# 四季树 Seasons Tree

ESP32-S3 + 1.54 寸 ST7789 屏 + MPU6050 陀螺仪做的桌面小摆件。屏幕画面经 25.4mm 立方分光棱镜反射，一棵树悬浮在棱镜里，随敲击、摇晃、倾斜产生互动。

## 玩法

| 操作 | 效果 |
|---|---|
| 轻敲两下 | 切换春 / 夏 / 秋 / 冬 |
| 摇晃 | 树上的花、叶、雪掉落，停下后慢慢长回来 |
| 左右倾斜 | 飘落物往倾斜的方向飘 |
| 冬天左右倾斜 | 地上的雪球滚来滚去，越滚越大 |

## 硬件与接线

- 开发板：ESP32-S3（8MB Flash 及以上，例如 ESP32-S3-DevKitC-1）
- 屏幕：1.54 寸 240×240 IPS 彩屏，ST7789 驱动
- 陀螺仪：GY-521（MPU6050）
- 棱镜：25.4mm 立方分光棱镜，盖在屏幕上方

| 屏幕 | 开发板 | | 陀螺仪 | 开发板 |
|---|---|---|---|---|
| VCC | 3V3 | | VCC | 3V3 |
| GND | GND | | GND | GND |
| DIN | IO11 | | SCL | IO5 |
| CLK | IO12 | | SDA | IO4 |
| CS | IO13 | | XDA、XCL、AD0、INT | 不接 |
| DC | IO14 | | | |
| RST | IO9 | | | |
| BL | IO8 | | | |

## 直接烧录（不用编译）

到 [Releases](../../releases) 下载最新的 `SeasonsTree_vX.X.zip`，解压后：

1. 用能传数据的 USB 线把开发板接到电脑。
2. 双击 `1-一键烧录.bat`，输入开发板的串口号（例如 `COM6`）后回车。名字里带“蓝牙”的串口不要选。
3. 看到“烧录成功”后，屏幕出现一棵树。

烧录失败时：按住 BOOT 键，按一下 RST 键，松开 BOOT 键，再运行一次；或者换一根 USB 线。

**水平校准：**叶子一直往一边飘时，把装置水平放好，双击 `2-水平校准.bat`，结果保存在板子里，断电不丢。

**macOS / Linux：**安装 esptool（`pip install esptool`）后执行

```
esptool --chip esp32s3 --port <串口> --baud 921600 write-flash 0x0 firmware/seasons_tree_merged.bin
```

也可以用 Chrome / Edge 打开 [esptool-js](https://espressif.github.io/esptool-js/)，地址填 `0x0`，选择 `seasons_tree_merged.bin` 烧录。

## 从源码编译

需要 [PlatformIO](https://platformio.org/)。

```
pio run -t upload
pio device monitor
```

`src/main.cpp` 开头可以调整的参数：

| 参数 | 作用 |
|---|---|
| `VIEW_SIZE` | 画面边长（像素），被棱镜边缘切掉就调小 |
| `VIEW_OFFSET_X` / `VIEW_OFFSET_Y` | 棱镜不在屏幕正中时平移画面 |
| `MIRROR_X` / `MIRROR_Y` | 画面左右 / 上下翻转 |
| `TAP_THRESHOLD` | 敲击灵敏度 |
| `SHAKE_THRESHOLD` | 摇晃灵敏度 |
| `TILT_AXIS` / `TILT_INVERT` | 左右倾斜对应的陀螺仪轴和方向 |

串口调试命令（115200）：`n` 下一季、`s` 模拟摇晃、`a` / `d` 模拟左 / 右倾、`x` 取消模拟、`c` 水平校准、`i` 开关传感器数据打印。
