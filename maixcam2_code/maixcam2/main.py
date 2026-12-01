# 程序入口:在设备上直接运行本文件即可启动 UART 检测主程序。
from rescue_detector_uart import main


if __name__ == "__main__":
    main()  # 进入检测主循环(相机 -> 模型 -> 串口/屏幕)
