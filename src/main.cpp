#include <Arduino.h>
#include <ACAN2515.h>
#include <rp2350_bootloader.h>

ACAN2515 can(CAN_CS, SPI1, CAN_INT);
BootloaderSettings bootloaderSettings;

void setup() {
    Serial.begin();

    // Add a watchdog timer to reboot to bootloader on fault
    watchdog_enable(5000, true);

    if (!bootloaderSettings.begin()) {
        Serial.println("No bootloader settings");
        while(true);
    }

    // Init CAN SPI
    SPI1.setSCK(CAN_SCK_PIN);
    SPI1.setTX(CAN_MOSI_PIN);
    SPI1.setRX(CAN_MISO_PIN);
    SPI1.begin();

    // Init CAN
    ACAN2515Settings canSettings(QUARTZ_FREQUENCY, bootloaderSettings.getBitrate());

    const uint16_t errorCode = can.begin(canSettings, [] { can.isr(); });
    if (errorCode != 0) {
        Serial.print("CAN init error 0x");
        Serial.println(errorCode, HEX);
        while(1);
    }

    // Init UDS (for firmware flashing)
    uds_server_init(can, bootloaderSettings);
}

uint32_t lastPrintTime = 0;

void loop() {
    CANMessage msg;
    while(can.receive(msg)) {
        isotp_recv(msg);
    }
    uds_server_poll();

    if(1000 < millis() - lastPrintTime) {
        lastPrintTime = millis();
        CAN.println("Application");
    }

    watchdog_update();
}
