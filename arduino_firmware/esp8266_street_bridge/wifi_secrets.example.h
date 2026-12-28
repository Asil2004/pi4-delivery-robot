/*
 * wifi_secrets.example.h
 * Nusxa olib wifi_secrets.h deb nomlang (wifi_secrets.h gitignored).
 *
 * IKKI XIL SOZLASH USULI:
 *   1) Eng oson: WIFI_SSID ni bo'sh qoldiring ("") — plata birinchi yoqilganda
 *      o'zi "StreetRobot-Setup" Wi-Fi ochadi. Telefondan ulanib http://192.168.4.1
 *      orqali istalgan 2.4 GHz Wi-Fi nomi/parolini kiritasiz (EEPROM ga saqlanadi).
 *   2) Standart qiymat: xohlasangiz WIFI_SSID va WIFI_PASS ni shu yerga yozib
 *      yuklasangiz ham bo'ladi (EEPROM bo'sh bo'lsa shundan foydalanadi).
 */
#pragma once

#define WIFI_SSID        ""
#define WIFI_PASS        ""
#define RELAY_BASE_URL   "https://street-robot-relay.onrender.com"
#define ROBOT_ID         "robot-1"
#define RELAY_AUTH_TOKEN ""
