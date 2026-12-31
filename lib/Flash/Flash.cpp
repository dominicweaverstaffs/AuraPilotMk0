#include "Flash.h"

Flash16MB* Flash16MB::instance = nullptr;

void Flash16MB::begin() {
    instance   = this;
    csPin      = FLASH_CS_PIN;
    spiInstance = SPI3;

    pinMode(csPin, OUTPUT);
    digitalWrite(csPin, HIGH);

    // ---- Enable GPIO clocks ----
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_SPI3_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // ---- SPI3 MOSI PB5 (AF6) ----
    GPIO_InitStruct.Pin = GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF6_SPI3; // SPI3 alternate function
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    // ---- SPI3 MISO PC11 ----
    GPIO_InitStruct.Pin = GPIO_PIN_11;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    // ---- SPI3 SCK PC10 ----
    GPIO_InitStruct.Pin = GPIO_PIN_10;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    // ---- SPI3 peripheral ----
    hspi.Instance = SPI3;
    hspi.Init.Mode = SPI_MODE_MASTER;
    hspi.Init.Direction = SPI_DIRECTION_2LINES;
    hspi.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi.Init.NSS = SPI_NSS_SOFT;
    hspi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4; // _8~21 MHz, _4~42 MHz 
    hspi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi.Init.CRCPolynomial = 7;

    if (HAL_SPI_Init(&hspi) != HAL_OK) {
        serialDebug("SPI3 Init Failed");
    }

    __HAL_RCC_DMA1_CLK_ENABLE();

    hdma_spi3_tx.Instance = DMA1_Stream5;  // SPI3_TX on the F405: DMA1 Stream 5, Channel 0
    hdma_spi3_tx.Init.Channel = DMA_CHANNEL_0;
    hdma_spi3_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_spi3_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_spi3_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_spi3_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_spi3_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_spi3_tx.Init.Mode = DMA_NORMAL;
    hdma_spi3_tx.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_spi3_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;

    HAL_DMA_Init(&hdma_spi3_tx);
    __HAL_LINKDMA(&hspi, hdmatx, hdma_spi3_tx);

    // Enable DMA IRQ in NVIC
    HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);

    delay(500);

    // Find where to resume writing
    pageAt = findPageAt();
    serialDebug("Flash: resuming from page " + String(pageAt));
}

// -------------------- Page finder --------------------

uint32_t Flash16MB::findPageAt() {
    // Check first 10 pages — handles short test writes
    for (uint32_t i = 0; i < 10; i++) {
        if (!pageUsed(i)) return i;
    }

    // Binary search for first empty page
    uint32_t low  = 10;
    uint32_t high = Flash16MBConfig::TOTAL_PAGES - 1;

    while (low < high) {
        uint32_t mid = low + (high - low) / 2;
        if (pageUsed(mid)) {
            low = mid + 1;
        } else {
            high = mid;
        }
    }
    return low;
}

bool Flash16MB::pageUsed(uint32_t pageNumber) {
    uint8_t pageData[Flash16MBConfig::PAGE_SIZE];
    flashReadPage(pageNumber, pageData);
    for (uint16_t i = 0; i < Flash16MBConfig::PAGE_SIZE; i++) {
        if (pageData[i] != 0xFF) return true;
    }
    return false;
}

// -------------------- Checksum --------------------

uint8_t Flash16MB::checkSum(const uint8_t* data, uint16_t len) {
    uint8_t sum = 0xAA;
    for (uint16_t i = 0; i < len; i++) {
        sum ^= data[i];
        sum  = (sum << 1) | (sum >> 7); // rotate left
        sum += i;                        // position dependent
    }
    return sum;
}

// -------------------- Write API --------------------

void Flash16MB::beginWrite() {
    bufferIndex = 0;
}

void Flash16MB::writePacket(const uint8_t* data, uint16_t length) {
    uint8_t cs = checkSum(data, length);

    for (uint16_t i = 0; i < length + 1; i++) {
        buffer[bufferIndex] = (i < length) ? data[i] : cs;
        bufferIndex++;

        if (bufferIndex >= Flash16MBConfig::PAGE_SIZE) {
            memcpy(dmaBuffer, buffer, Flash16MBConfig::PAGE_SIZE);
            flashWritePageDMA(pageAt, dmaBuffer);
            pageAt++;
            bufferIndex = 0;
        }
    }
}

void Flash16MB::endWrite() {
    // Flush remaining buffer padded with 0xFF
    if (bufferIndex > 0) {
        memset(buffer + bufferIndex, 0xFF, Flash16MBConfig::PAGE_SIZE - bufferIndex);
        memcpy(dmaBuffer, buffer, Flash16MBConfig::PAGE_SIZE);
        flashWritePageDMA(pageAt, dmaBuffer);
        pageAt++;
        bufferIndex = 0;
    }
}

// -------------------- Dump to Serial --------------------

void Flash16MB::dumpToSerial() {
    for (uint32_t p = 0; p < pageAt; p++) {
        uint8_t pageData[Flash16MBConfig::PAGE_SIZE];
        flashReadPage(p, pageData);
        // 4 byte page number as header
        //Serial.write((uint8_t*)&p, 4);
        // raw page data
        Serial.write(pageData, Flash16MBConfig::PAGE_SIZE);
        Serial.flush();
    }
}

//Specific page incase of transfer error:

void Flash16MB::dumpToSerial(uint32_t pageNumber) {

    uint8_t pageData[Flash16MBConfig::PAGE_SIZE];
    flashReadPage(pageNumber, pageData);
    
    // 4 byte page number as header
    Serial.write((uint8_t*)&pageNumber, 4);
    // raw page data
    Serial.write(pageData, Flash16MBConfig::PAGE_SIZE);
}

// -------------------- Storage info --------------------

float Flash16MB::getStorageInfo() {
    return (float)pageAt / Flash16MBConfig::TOTAL_PAGES * 100.0f;
}

// -------------------- Erase --------------------

void Flash16MB::clearFlash() {
    flashWriteEnable();

    digitalWrite(csPin, LOW);
    uint8_t cmd = CMD_CHIP_ERASE;
    HAL_SPI_Transmit(&hspi, &cmd, 1, HAL_MAX_DELAY);
    digitalWrite(csPin, HIGH);

    serialDebug("Flash: chip erase started");

    while (!flashReady()) {
        serialDebug("Flash: waiting for erase...");
        if (!_serialDebug) Serial.write(FLASH_CLEAR_CMD_RESPONSE);
        Serial.flush();
        digitalWrite(PC_14, !digitalRead(PC_14));
        delay(500);
    }
    pageAt      = 0;
    bufferIndex = 0;
    serialDebug("Flash: erase complete");
    if (!_serialDebug) Serial.write(FLASH_CLEAR_CMD_FINISHED);
    Serial.flush();
}

void Flash16MB::flashEraseBlock(uint32_t addr) {
    flashWriteEnable();
    digitalWrite(csPin, LOW);
    uint8_t cmd[4] = {
        CMD_BLOCK_ERASE,
        uint8_t(addr >> 16),
        uint8_t(addr >> 8),
        uint8_t(addr)
    };
    HAL_SPI_Transmit(&hspi, cmd, 4, HAL_MAX_DELAY);
    digitalWrite(csPin, HIGH);
    if (FlashSafeMode) while (!flashReady());
}

void Flash16MB::flashEraseSector(uint32_t addr) {
    flashWriteEnable();
    digitalWrite(csPin, LOW);
    uint8_t cmd[4] = {
        CMD_SECTOR_ERASE,
        uint8_t(addr >> 16),
        uint8_t(addr >> 8),
        uint8_t(addr)
    };
    HAL_SPI_Transmit(&hspi, cmd, 4, HAL_MAX_DELAY);
    digitalWrite(csPin, HIGH);
    if (FlashSafeMode) while (!flashReady());
}

// -------------------- Low level --------------------

void Flash16MB::flashWriteEnable() {
    digitalWrite(csPin, LOW);
    uint8_t cmd = CMD_WRITE_ENABLE;
    HAL_SPI_Transmit(&hspi, &cmd, 1, HAL_MAX_DELAY);
    digitalWrite(csPin, HIGH);
}

bool Flash16MB::flashReady() {
    digitalWrite(csPin, LOW);
    uint8_t cmd = CMD_READ_STATUS_REG1;
    HAL_SPI_Transmit(&hspi, &cmd, 1, HAL_MAX_DELAY);
    uint8_t status;
    HAL_SPI_Receive(&hspi, &status, 1, HAL_MAX_DELAY);
    digitalWrite(csPin, HIGH);
    return !(status & 0x01);
}

void Flash16MB::flashWritePageDMA(uint32_t page, const uint8_t* data) {
    while (flashBusy) delayMicroseconds(10);

    flashWriteEnable();

    uint32_t addr = page * Flash16MBConfig::PAGE_SIZE;
    uint8_t cmd[4] = {
        CMD_PAGE_PROGRAM,
        uint8_t(addr >> 16),
        uint8_t(addr >> 8),
        uint8_t(addr)
    };

    digitalWrite(csPin, LOW);
    HAL_SPI_Transmit(&hspi, cmd, 4, HAL_MAX_DELAY);
    flashBusy = true;
    HAL_SPI_Transmit_DMA(&hspi, (uint8_t*)data, Flash16MBConfig::PAGE_SIZE);
}

void Flash16MB::flashReadPage(uint32_t pageNumber, uint8_t* buf) {
    uint32_t addr = pageNumber * Flash16MBConfig::PAGE_SIZE;
    digitalWrite(csPin, LOW);
    uint8_t cmd[4] = {
        CMD_READ_DATA,
        uint8_t(addr >> 16),
        uint8_t(addr >> 8),
        uint8_t(addr)
    };
    HAL_SPI_Transmit(&hspi, cmd, 4, HAL_MAX_DELAY);
    HAL_SPI_Receive(&hspi, buf, Flash16MBConfig::PAGE_SIZE, HAL_MAX_DELAY);
    digitalWrite(csPin, HIGH);
}

// -------------------- DMA callbacks --------------------

extern "C" void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* h) {
    if (Flash16MB::instance && h == &Flash16MB::instance->hspi) {
        digitalWrite(Flash16MB::instance->csPin, HIGH);
        Flash16MB::instance->flashBusy = false;
    }
}

extern "C" void DMA1_Stream5_IRQHandler(void) {
    HAL_DMA_IRQHandler(Flash16MB::instance->hspi.hdmatx);
}

// -------------------- Serial debug --------------------

#define LED_PIN             PC_14

#define SERIAL_TIMEOUT_MS 10000
uint32_t msSinceLastCmd = 0;

void Flash16MB::serialDebug(String message) {
    if (_serialDebug) Serial.println(message.c_str());
}

bool Flash16MB::serialCommunication(uint8_t input) {
    if (input == PING_CMD) 
    {
        msSinceLastCmd = millis();
        digitalWrite(LED_PIN, LOW); 
        delay(100); // shorter
        digitalWrite(LED_PIN, HIGH);
        Serial.write(PONG_CMD);
        Serial.flush();
        msSinceLastCmd = millis();
        //Connected to PC communication
        while (msSinceLastCmd + SERIAL_TIMEOUT_MS > millis()) 
        {
            if (Serial.available()) 
            {
                uint8_t cmd = Serial.read();
                msSinceLastCmd = millis();
                if (cmd == PING_CMD)
                {
                    for (int i = 0; i < 1; i++) {
                        digitalWrite(LED_PIN, LOW); 
                        delay(100); // shorter
                        digitalWrite(LED_PIN, HIGH);
                        Serial.write(PONG_CMD);
                        Serial.flush();
                        delay(10);
                    }
                }
                else if (cmd == FLASH_STATUS_CMD) 
                {
                    Serial.write(FLASH_STATUS_RESPONSE);
                    Serial.flush();
                    uint32_t pageCount = pageAt;
                    Serial.write((uint8_t*)&pageCount, 4);
                    Serial.flush();
                } 
                else if (cmd == DUMP_FLASH_CMD) 
                {
                    Serial.write(DUMP_FLASH_RESPONSE);
                    Serial.flush();
                    dumpToSerial();
                } 
                else if (cmd == DUMP_FLASH_PAGE_CMD) 
                {
                    // Single-page re-dump: not implemented
                } 
                else if (cmd == FLASH_CLEAR_CMD)
                {
                    //Full Flash wipe.
                    Serial.write(FLASH_CLEAR_CMD_RESPONSE);
                    clearFlash();
                }
                else if (cmd == RUN_TEST_CMD)
                {
                    Serial.write(RUN_TEST_CMD_RESPONSE);
                    Serial.flush();
                    return true;
                }
            }
        }
    }

    return false; // Test run not requested
}