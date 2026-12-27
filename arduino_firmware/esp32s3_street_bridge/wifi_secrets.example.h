/*
 * wifi_secrets.example.h
 * Nusxa olib wifi_secrets.h deb nomlang (wifi_secrets.h gitignored).
 * BLE asosiy rejimda Wi-Fi umuman shart emas!
 * Wi-Fi faqat BLE uzilganda zaxira HTTPS Relay poll uchun ishlatiladi.
 */
#pragma once

// Agar Wi-Fi zaxira rejimini o'chirmoqchi bo'lsangiz WIFI_SSID ni bo'sh qoldiring: ""
#define WIFI_SSID        ""
#define WIFI_PASS        ""

// Masalan: "https://sizning-tunnel.trycloudflare.com"
#define RELAY_BASE_URL   ""
#define ROBOT_ID         "robot-1"
#define RELAY_AUTH_TOKEN ""
