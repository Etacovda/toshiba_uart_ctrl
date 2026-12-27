#pragma once
#include <cstdio>
extern int warnings;
#define ESP_LOGD(tag, ...) do { (void) tag; } while (0)
#define ESP_LOGI(tag, ...) do { (void) tag; } while (0)
#define ESP_LOGCONFIG(tag, ...) do { (void) tag; } while (0)
#define ESP_LOGW(tag, ...) do { (void) tag; warnings++; if (warnings <= 3) { printf("    log: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
#define ESP_LOGE ESP_LOGW
