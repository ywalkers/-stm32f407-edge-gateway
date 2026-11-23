/*
 * wifi_config.example.h —— 凭据模板（可提交到版本库）
 *
 * 用法：复制本文件为同目录下的 wifi_config.h，再填入你自己的真实配置。
 *   cp MDK-ARM/upload/wifi_config.example.h MDK-ARM/upload/wifi_config.h
 *
 * 真正的 wifi_config.h 含明文密码，已在 .gitignore 中忽略，不要提交。
 */
#ifndef __WIFI_CONFIG_H__
#define __WIFI_CONFIG_H__

#include <stddef.h>   /* NULL */

/* ---- Wi-Fi（ESP8266 仅支持 2.4GHz，注意热点不要开 5GHz） ---- */
#define WIFI_SSID        "YOUR_WIFI_SSID"
#define WIFI_PASS        "YOUR_WIFI_PASSWORD"

/* ---- MQTT 认证 ----
 * 匿名 broker 置 0；自建需要认证的 broker 置 1 并填账号密码。 */
#define MQTT_AUTH_ENABLE 0

#if MQTT_AUTH_ENABLE
#define MQTT_USER        "your_mqtt_user"
#define MQTT_PASS        "your_mqtt_password"
#else
/* 匿名登录：用户名和密码都必须是 NULL（MQTT 3.1.1 规定无用户名就不能有密码）。 */
#define MQTT_USER        NULL
#define MQTT_PASS        NULL
#endif

#endif
