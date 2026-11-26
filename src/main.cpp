#include <Arduino.h>
#include <ACAN2515.h>
#include "shared/flash_layout.h"
#include "shared/shared.h"

ACAN2515 can(CAN_CS, SPI1, CAN_INT);

void setup() {
    Serial.begin();

    SPI1.setSCK(CAN_SCK_PIN);
    SPI1.setTX(CAN_MOSI_PIN);
    SPI1.setRX(CAN_MISO_PIN);
    SPI1.begin();

    ACAN2515Settings canSettings(QUARTZ_FREQUENCY, CAN_BITRATE);

    const uint16_t errorCode = can.begin(canSettings, [] { can.isr(); });
    if (errorCode != 0) {
        Serial.print("CAN init error 0x");
        Serial.println(errorCode, HEX);
        while(1);
    }

    watchdog_enable(5000, true);
}

uint32_t lastPrintTime = 0;

void loop() {
    CANMessage msg;
    if(can.receive(msg)) {
        if(msg.id == 0x01) {
            jumpTo(BOOT_BASE);
        }
    }

    if(1000 < millis() - lastPrintTime) {
        lastPrintTime = millis();
        Serial.println("Application");
    }

    watchdog_update();
}
