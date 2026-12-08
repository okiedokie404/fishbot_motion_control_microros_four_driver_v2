/**
 * @file fishbot_display.cpp
 * @author fishros (fishros@foxmail.com)
 * @brief FishBotOLED显示控制类
 * @version V1.0.0
 * @date 2023-01-05
 *
 * @copyright Copyright (c) fishros.com & fishros.org.cn 2023
 *
 */
#include "fishbot_display.h"

void FishBotDisplay::lock_()
{
    if (mutex_ != nullptr)
    {
        xSemaphoreTake(mutex_, portMAX_DELAY);
    }
}

void FishBotDisplay::unlock_()
{
    if (mutex_ != nullptr)
    {
        xSemaphoreGive(mutex_);
    }
}

void FishBotDisplay::init()
{
    if (mutex_ == nullptr)
    {
        mutex_ = xSemaphoreCreateMutex();
    }
    lock_();
    String version_code = version_code_;
    unlock_();

    Wire.begin(12, 13, 400000UL);
    _display = Adafruit_SSD1306(128, 64, &Wire, -1, 400000UL, 400000UL);
    _display.begin(SSD1306_SWITCHCAPVCC, 0x3C, true, false); // 设置OLED的I2C地址，复用已初始化的400kHz Wire总线
    _display.clearDisplay();                                 // 清空屏幕
    _display.setTextSize(1);                                 // 设置字体大小
    _display.setTextColor(SSD1306_WHITE);                    // 设置字体颜色
    _display.setCursor(0, 0);                                // 设置开始显示文字的坐标
    _display.print("    ");
    _display.println(version_code); // 输出的字符
    _display.println("");
    _display.println("syetem starting...");
    _display.display();
}

FishBotDisplay::FishBotDisplay()
{
    mutex_ = xSemaphoreCreateMutex();
}

void FishBotDisplay::updateDisplay()
{
    if (millis() - last_update_time > update_interval)
    {
        String timenow = String(hour()) + ":" + twoDigits(minute()) + ":" + twoDigits(second());
        last_update_time = millis();

        lock_();
        String version_code = version_code_;
        String mode = mode_;
        String motion_mode = motion_mode_;
        fishbot_wifi_status_t wifi_status = wifi_status_;
        String wifi_ip = wifi_ip_;
        String wifi_info = wifi_info_;
        String wifi_ssid = wifi_ssid_;
        String wifi_pswd = wifi_pswd_;
        String wifi_server_ip = wifi_server_ip_;
        uint32_t baudrate = baudrate_;
        float battery_info = battery_info_;
        float bot_linear = bot_linear_;
        float bot_angular = bot_angular_;
        unlock_();

        _display.clearDisplay();
        _display.setCursor(0, 0);
        _display.print("    ");
        _display.println(version_code);
        _display.print("mode:");
        _display.println(mode);
        _display.print("motion:");
        _display.println(motion_mode);
        if (mode == "udp_client")
        {
            // 连接成功显示当前ip，电压，线速度和角速度
            if (wifi_status == FISHBOT_WIFI_STATUS_OK)
            {
                _display.print("time :");
                _display.println(timenow);
                _display.print("ip:");
                _display.println(wifi_ip);
                _display.print("voltage :");
                _display.println(battery_info);
                _display.print("linear  :");
                _display.println(bot_linear);
                _display.print("angular :");
                _display.println(bot_angular);
            }
            // ping 失败，则显示当前ip，服务ip和wifi名称
            else if (wifi_status == FISHBOT_WIFI_STATUS_PING_FAILED || wifi_status == FISHBOT_WIFI_STATUS_GOT_IP)
            {
                _display.print("wifi:");
                _display.println(wifi_info);
                _display.print("ip:");
                _display.println(wifi_ip);
                _display.print("ssid:");
                _display.println(wifi_ssid);
                _display.print("sip:");
                _display.println(wifi_server_ip);
            }
            // 找不到wifi，密码错误，则显示wifi名称，密码
            else
            {
                _display.print("wifi:");
                _display.println(wifi_info);
                _display.print("ssid:");
                _display.println(wifi_ssid);
                _display.print("pswd:");
                _display.println(wifi_pswd);
            }
        }
        else
        {
            _display.print("time :");
            _display.println(timenow);
            _display.print("motion:");
            _display.println(motion_mode);
            _display.print("baud :");
            _display.println(baudrate);
            _display.print("voltage :");
            _display.println(battery_info);
            _display.print("linear  :");
            _display.println(bot_linear);
            _display.print("angular :");
            _display.println(bot_angular);
        }
        _display.display();
    }
}

void FishBotDisplay::updateVersionCode(String version_code)
{
    lock_();
    version_code_ = version_code;
    unlock_();
}

void FishBotDisplay::updateBatteryInfo(float &battery_info)
{
    lock_();
    battery_info_ = battery_info;
    unlock_();
}
void FishBotDisplay::updateUltrasoundDist(float &ultrasound_distance)
{
    lock_();
    ultrasound_distance_ = ultrasound_distance;
    unlock_();
}
void FishBotDisplay::updateBotAngular(float &bot_angular)
{
    lock_();
    bot_angular_ = bot_angular;
    unlock_();
}
void FishBotDisplay::updateBotLinear(float &bot_linear)
{
    lock_();
    bot_linear_ = bot_linear;
    unlock_();
}
void FishBotDisplay::updateTransMode(String mode)
{
    lock_();
    mode_ = mode;
    unlock_();
}
void FishBotDisplay::updateWIFIServerIp(String server_ip)
{
    lock_();
    wifi_server_ip_ = server_ip;
    unlock_();
}
void FishBotDisplay::updateWIFIIp(String ip)
{
    lock_();
    if (wifi_ip_ != ip)
    {
        wifi_ip_ = ip;
    }
    unlock_();
    // 判断LocalIP 和 Server IP 是否在同一个子网，不在则 WARN
}
void FishBotDisplay::updateWIFIInfo(String info, fishbot_wifi_status_t status)
{
    lock_();
    if (wifi_info_ != info)
    {
        wifi_info_ = info;
    }
    wifi_status_ = status;
    unlock_();
}
void FishBotDisplay::updateCurrentTime(int64_t current_time_)
{
    lock_();
    current_time = current_time_;
    unlock_();
}
String FishBotDisplay::twoDigits(int digits)
{
    if (digits < 10)
    {
        String i = '0' + String(digits);
        return i;
    }
    else
    {
        return String(digits);
    }
}

void FishBotDisplay::updateBaudRate(uint32_t baudrate)
{
    lock_();
    baudrate_ = baudrate;
    unlock_();
}
void FishBotDisplay::updateMotionMode(String mode)
{
    lock_();
    motion_mode_ = mode;
    unlock_();
}

void FishBotDisplay::updateStartupInfo()
{
    String timenow = String(hour()) + ":" + twoDigits(minute()) + ":" + twoDigits(second());
    last_update_time = millis();

    lock_();
    String version_code = version_code_;
    String mode = mode_;
    float battery_info = battery_info_;
    unlock_();

    _display.clearDisplay();
    _display.setCursor(0, 0);
    _display.print("    ");
    _display.println(version_code); // 输出的字符
    _display.print("mode:");
    _display.println(mode);
    _display.print("voltage:");
    _display.println(battery_info);
    _display.println("");
    _display.println("syetem starting...");
    _display.display();
}

void FishBotDisplay::updateDisplayMode(uint8_t display_mode)
{
    lock_();
    display_mode_ = display_mode;
    unlock_();
}

void FishBotDisplay::updateWIFISSID(String ssid)
{
    lock_();
    wifi_ssid_ = ssid;
    unlock_();
}
void FishBotDisplay::updateWIFIPSWD(String pswd)
{
    lock_();
    wifi_pswd_ = pswd;
    unlock_();
}