// 複製成 secrets.h 再填（secrets.h 已在 .gitignore，不會進 git）：
//   cp secrets.example.h secrets.h
#pragma once

// ESP32 只有 2.4 GHz。手機熱點已改 2.4 GHz（2026-12-17）；切回 5 GHz 會連不上。
#define WIFI_SSID "Xiaomi 15"
#define WIFI_PASS "********"

// 和車上 agent 同一個 robot-api（vehicle.env 的 CONTROL_PLANE_URL）
#define API_BASE "https://aiuajbflpwdzkaeeocab.supabase.co/functions/v1/robot-api"

// ESP32 自己的機器人身分。網站 Edge secrets 要有：
//   ROBOT_GBM_01_LOCK_TOKEN      = 下面的 ROBOT_TOKEN
//   ROBOT_GBM_01_LOCK_VEHICLE_ID = 下面的 VEHICLE_ID（與車上 agent 相同的車輛 UUID）
#define ROBOT_CLIENT_ID "gbm-01-lock"
#define ROBOT_TOKEN "********"
#define VEHICLE_ID "52a9b769-0e51-4c9c-9490-1c0b4ca0f7d2"   // staging GBM-01
