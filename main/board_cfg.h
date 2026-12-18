#ifndef BOARD_CFG_h
#define BOARD_CFG_h

#include <stdint.h>

#include <soc/gpio_num.h>

// With a single build for multiple boards, we can't have different reset pins per board
struct FactoryResetCfg {
	gpio_num_t pin;
	bool activeLevelHi;

	constexpr bool connected() const { return pin != GPIO_NUM_NC; }
};

constexpr FactoryResetCfg factoryResetCfg{
    .pin = GPIO_NUM_NC,
    .activeLevelHi = false,
};

struct I2cConnectCfg {
	gpio_num_t masterSdaIo;
	gpio_num_t masterSclIo;

	constexpr bool connected() const {
		return (masterSdaIo != GPIO_NUM_NC) && (masterSclIo != GPIO_NUM_NC);
	}
};

struct TMP118SensorCfg {
	I2cConnectCfg i2c;
	char TMP118SubType; // TMP118A/B/C/D
};

struct AdcHwConnect {
	gpio_num_t cs;
	gpio_num_t drdy;
	gpio_num_t reset;
};

struct AdcSpiConnect {
	gpio_num_t clock;
	gpio_num_t miso;
	gpio_num_t mosi;
};

struct AdcCfg {
	static constexpr size_t NCHAN = 4;
	AdcHwConnect hwConnect;
	AdcSpiConnect spiConnect;
	bool enable[NCHAN];
	uint16_t input[NCHAN];
	uint16_t pga[NCHAN];
	uint16_t powerMode;
	uint16_t osr;
};

struct BoardCfg {
	char name[8]; // matches the Factory `board_model` key and the DIS Hardware Revision char
	char marketingName[32];
	TMP118SensorCfg temperatureSensor;
	AdcCfg adc;
};

#endif // BOARD_CFG_h
