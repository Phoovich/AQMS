// Copy this file to include/secrets.h and fill in your own values.
// include/secrets.h is gitignored, so real credentials never reach the repo.
#pragma once

// WiFi (sensor_node and sensor_gateway)
#define WIFI_SSID     "your-wifi-ssid"
#define WIFI_PASSWORD "your-wifi-password"

// Firebase Realtime Database (sensor_gateway)
#define API_KEY       "your-firebase-web-api-key"
#define DATABASE_URL  "https://your-project-default-rtdb.region.firebasedatabase.app/"
#define USER_EMAIL    "firebase-auth-user@example.com"
#define USER_PASSWORD "firebase-auth-password"

// NETPIE MQTT device credentials (sensor_gateway)
#define NETPIE_CLIENT_ID "your-netpie-client-id"
#define NETPIE_TOKEN     "your-netpie-token"
#define NETPIE_SECRET    "your-netpie-secret"
