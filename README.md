<!-- en-overview-added -->
> **English Overview** · *Full Chinese documentation is preserved below.*

# stackchan-camerastream

Remote MJPEG camera streaming and pan/tilt control firmware for **StackChan**.

- **Hardware / Platform**: StackChan (ESP32-S3)
- **Author**: [Hebian (`wwhebian-sudo`)](https://github.com/wwhebian-sudo)

---

# StackChan 远程摄像头 (CameraStream)

把 M5Stack StackChan 变成局域网内可远程看、可远程转头的摄像头：MJPEG 视频流 HTTP 服务、云台舵机方向控制、多设备踢下线/接管、配网兜底。

## 硬件
- M5Stack StackChan（CoreS3，ESP32-S3，16MB Flash）+ 摄像头
- 云台舵机驱动在 `src/servo/`（SCSCL 协议）

## 编译与烧录
PlatformIO 6.x：

```bash
pio run -t upload --upload-port COM9
```

浏览器打开设备 IP 即可看实时画面并控制云台；无 Wi-Fi 凭据时自动进配网模式。

## 许可
MIT，见 [LICENSE](LICENSE)。
