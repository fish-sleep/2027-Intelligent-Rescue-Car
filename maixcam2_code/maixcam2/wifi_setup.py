# Wi-Fi 配网脚本:连接指定 SSID,成功后打印分配到的 IP 地址。
from maix import err, network


SSID = "17"  # 目标 Wi-Fi 名称
PASSWORD = "__REMOVED_AFTER_SETUP__"  # 配网完成后已清除的真实密码


wifi = network.wifi.Wifi()
print("WIFI_CONNECTING", SSID)
result = wifi.connect(SSID, PASSWORD, wait=True, timeout=60)  # 阻塞等待连接,最长 60 秒
err.check_raise(result, "connect wifi failed")  # 连接失败直接抛异常终止
print("WIFI_OK", wifi.get_ssid(), wifi.get_ip())  # 打印实际连接的 SSID 与 IP
