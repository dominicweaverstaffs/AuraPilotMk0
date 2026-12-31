#pragma once
#include <Arduino.h>
#include <stm32f4xx_hal.h>
#include <stm32f4xx_hal_spi.h>

// This library also handles flash dumping to pc and flash clearing and communication involved with that.

// Commands sent FROM PC → Arduino (transmit / requests)
#define PING_CMD                0xAA   // Check if device is alive
#define FLASH_STATUS_CMD        0xB0   // Ask for number of used flash pages
#define DUMP_FLASH_CMD          0xC0   // Start full flash memory dump (raw bytes)
#define DUMP_FLASH_PAGE_CMD     0xD0   // Dump one specific page (you'll need to send page number after)
#define FLASH_CLEAR_CMD 0xE0
#define RUN_TEST_CMD 0xF0

// Responses sent FROM Arduino → PC (acknowledgements / replies)
#define PONG_CMD                  0xFF
#define FLASH_STATUS_RESPONSE     0xB1   // Followed by 4 bytes: page count (uint32_t little-endian)
#define DUMP_FLASH_RESPONSE       0xC1   // Signals: "ok, now sending raw flash bytes"
#define DUMP_FLASH_PAGE_RESPONSE  0xD1   // Signals: "ok, now sending one page (256 bytes)"
#define FLASH_CLEAR_CMD_RESPONSE 0xE1
#define FLASH_CLEAR_CMD_FINISHED 0xE2
#define RUN_TEST_CMD_RESPONSE 0xF1

#define FLASH_CS_PIN PA15

#define CMD_WRITE_ENABLE    0x06
#define CMD_PAGE_PROGRAM    0x02
#define CMD_READ_STATUS_REG1 0x05
#define CMD_SECTOR_ERASE    0x20
#define CMD_CHIP_ERASE      0xC7
#define CMD_READ_DATA       0x03
#define CMD_BLOCK_ERASE     0xD8

namespace Flash16MBConfig {
    inline constexpr uint32_t PAGE_SIZE        = 256;
    inline constexpr uint32_t SECTOR_SIZE      = 4096;
    inline constexpr uint32_t PAGES_PER_SECTOR = SECTOR_SIZE / PAGE_SIZE;
    inline constexpr uint32_t FLASH_MEMORY_SIZE = 16777216 - SECTOR_SIZE;
    inline constexpr uint32_t TOTAL_PAGES      = FLASH_MEMORY_SIZE / PAGE_SIZE;
    inline constexpr uint32_t TIMEOUT_MS       = 50;
}

class Flash16MB {
public:
    void begin();

    void beginWrite();
    void writePacket(const uint8_t* data, uint16_t length);
    void endWrite();
    
    bool serialCommunication(uint8_t input);
    void dumpToSerial();  // writes all pages to Serial until pageAt
    void dumpToSerial(uint32_t pageNumber);

    float getStorageInfo();
    void clearFlash();
    void flashEraseBlock(uint32_t addr = 0);

    bool _serialDebug = false;

    volatile bool flashBusy  = false;
    bool FlashSafeMode       = true;

    static Flash16MB* instance;

    SPI_TypeDef*       spiInstance;
    SPI_HandleTypeDef  hspi;
    DMA_HandleTypeDef  hdma_spi3_tx;
    int csPin;

    uint32_t pageAt     = 0;
private:
    uint32_t bufferIndex = 0;

    uint8_t buffer   [Flash16MBConfig::PAGE_SIZE];
    uint8_t dmaBuffer[Flash16MBConfig::PAGE_SIZE];

    uint32_t findPageAt();
    bool     pageUsed(uint32_t pageNumber);
    uint8_t  checkSum(const uint8_t* data, uint16_t len);

    void serialDebug(String message);

    void flashWriteEnable();
    bool flashReady();
    void flashWritePageDMA(uint32_t page, const uint8_t* data);
    void flashEraseSector(uint32_t addr);
    void flashReadPage(uint32_t pageNumber, uint8_t* buf);
};