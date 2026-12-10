// SPDX-License-Identifier: Apache-2.0
// Copyright 2019 Ricardo Quesada
// http://retro.moe/unijoysticle2

#include "sdkconfig.h"

#include <stddef.h>

#ifdef HW_CONNECTION_TEST
// Hardware test mode still boots Bluepad32/BTstack for testing Bluetooth hardware
#include <btstack_port_esp32.h>
#include <btstack_run_loop.h>
#include <arduino_platform.h>
#include <uni.h>
#else
#include <arduino_bootstrap.h>
#endif

//
// Autostart
//
#if CONFIG_AUTOSTART_ARDUINO
void initBluepad32() {
#else
int app_main(void) {
#endif  // !CONFIG_AUTOSTART_ARDUINO
#ifdef HW_CONNECTION_TEST
    btstack_init();
    uni_platform_set_custom(get_arduino_platform());
    uni_init(0 /* argc */, NULL /* argv */);
    btstack_run_loop_execute();
#else
    // Production firmware: Wi-Fi WebSocket control only — Bluetooth stays completely off
    // so Wi-Fi owns 100% of the 2.4 GHz radio with zero BT coexistence jitter.
    arduino_bootstrap();
#endif
#if !CONFIG_AUTOSTART_ARDUINO
    return 0;
#endif  // !CONFIG_AUTOSTART_ARDUINO
}
