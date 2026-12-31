/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
#include "globals.h"
#include "system/system.h"
#include "system/led.h"
#include "system/power.h"
#include "system/watchdog.h"
#include "interface.h"
#include "sensors.h"
#include "sensor_internal.h"

#if DEBUG
LOG_MODULE_DECLARE(sensor, LOG_LEVEL_DBG);
#else
LOG_MODULE_DECLARE(sensor, LOG_LEVEL_INF);
#endif

#define SPI_OP SPI_MODE_CPOL | SPI_MODE_CPHA | SPI_WORD_SET(8)

#if DT_NODE_HAS_STATUS(DT_NODELABEL(imu_spi), okay)
#define SENSOR_IMU_SPI_EXISTS true
#define SENSOR_IMU_SPI_NODE DT_NODELABEL(imu_spi)
static struct spi_dt_spec sensor_imu_spi_dev = SPI_DT_SPEC_GET(SENSOR_IMU_SPI_NODE, SPI_OP);
#endif
#if DT_NODE_HAS_STATUS(DT_NODELABEL(imu), okay)
#define SENSOR_IMU_EXISTS true
#define SENSOR_IMU_NODE DT_NODELABEL(imu)
static struct i2c_dt_spec sensor_imu_dev = I2C_DT_SPEC_GET(SENSOR_IMU_NODE);
#else
static struct i2c_dt_spec sensor_imu_dev = {0};
#endif
#if !SENSOR_IMU_SPI_EXISTS && !SENSOR_IMU_EXISTS
#error "IMU node does not exist"
#endif
static uint8_t sensor_imu_dev_reg = 0xFF;

#if CONFIG_SENSOR_USE_MAGNETOMETER
#if DT_NODE_HAS_STATUS(DT_NODELABEL(mag_spi), okay)
#define SENSOR_MAG_SPI_EXISTS true
#define SENSOR_MAG_SPI_NODE DT_NODELABEL(mag_spi)
static struct spi_dt_spec sensor_mag_spi_dev = SPI_DT_SPEC_GET(SENSOR_MAG_SPI_NODE, SPI_OP);
#endif
#if DT_NODE_HAS_STATUS(DT_NODELABEL(mag), okay)
#define SENSOR_MAG_EXISTS true
#define SENSOR_MAG_NODE DT_NODELABEL(mag)
static struct i2c_dt_spec sensor_mag_dev = I2C_DT_SPEC_GET(SENSOR_MAG_NODE);
#else
static struct i2c_dt_spec sensor_mag_dev = {0};
#endif
#if SENSOR_IMU_SPI_EXISTS // might exist
#define SENSOR_MAG_EXT_EXISTS true
#endif
#if !SENSOR_MAG_SPI_EXISTS && !SENSOR_MAG_EXISTS && !SENSOR_MAG_EXT_EXISTS
#warning "Magnetometer node does not exist"
#endif
static uint8_t sensor_mag_dev_reg = 0xFF;
#endif

/* 10 % above the 50 ms the IMUs need: one Smol missed its IMU on most boots. */
#define SENSOR_SCAN_COLD_POWER_UP_DELAY_MS 55

static int sensor_scan_last_power_up_delay_ms = SENSOR_SCAN_COLD_POWER_UP_DELAY_MS;

void sensor_scan_log_spi(enum sensor_interface_dev dev)
{
#if SENSOR_IMU_SPI_EXISTS
	if (dev == SENSOR_INTERFACE_DEV_IMU) {
		LOG_INF("Requested SPI frequency: %.2fMHz", (double)sensor_imu_spi_dev.config.frequency / 1000000.0);
	}
#endif
#if CONFIG_SENSOR_USE_MAGNETOMETER && SENSOR_MAG_SPI_EXISTS
	if (dev == SENSOR_INTERFACE_DEV_MAG) {
		LOG_INF("Requested SPI frequency: %.2fMHz", (double)sensor_mag_spi_dev.config.frequency / 1000000.0);
	}
#endif
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
bool sensor_mag_uses_i2c_passthrough(void)
{
	return (sensor_mag_dev.addr & 0x80) && !(sensor_imu_dev_reg & 0x80);
}

const char *sensor_mag_display_name(int mag_id)
{
	if (mag_id == MAG_QMC6309 && (sensor_mag_dev.addr & 0x7f) == 0x0c) {
		return "QMC6309H";
	}
	return dev_mag_names[mag_id];
}
#endif

void sensor_scan_reset_hints(void)
{
	sensor_imu_dev.addr = 0x00;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	sensor_mag_dev.addr = 0x00;
#endif
	sensor_imu_dev_reg = 0xFF;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	sensor_mag_dev_reg = 0xFF;
#endif
}

static void sensor_scan_read(void)
{
	if (retained->imu_addr != 0) {
		sensor_imu_dev.addr = retained->imu_addr;
		sensor_imu_dev_reg = retained->imu_reg;
	}
#if CONFIG_SENSOR_USE_MAGNETOMETER
	if (retained->mag_addr != 0) {
		sensor_mag_dev.addr = retained->mag_addr;
		sensor_mag_dev_reg = retained->mag_reg;
	}
	// If magnetometer is enabled but address indicates "not found/ignored" (>= 0x7F),
	// reset to 0 so scan functions perform a full bus search instead of skipping
	if (retained->mag_enabled && (sensor_mag_dev.addr & 0x7F) >= 0x7F) {
		LOG_INF("Magnetometer enabled but no valid address, will search");
		sensor_mag_dev.addr = 0x00;
		sensor_mag_dev_reg = 0xFF;
	}
#endif
	LOG_INF("IMU address: 0x%02X, register: 0x%02X", sensor_imu_dev.addr, sensor_imu_dev_reg);
#if CONFIG_SENSOR_USE_MAGNETOMETER
	LOG_INF("Magnetometer address: 0x%02X, register: 0x%02X", sensor_mag_dev.addr, sensor_mag_dev_reg);
#endif
}

static void sensor_scan_write(void)
{
	retained->imu_addr = sensor_imu_dev.addr;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	retained->mag_addr = sensor_mag_dev.addr;
#endif
	retained->imu_reg = sensor_imu_dev_reg;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	retained->mag_reg = sensor_mag_dev_reg;
#endif
	retained_update();
}

static void sensor_scan_clear(void)
{
	retained->imu_addr = 0x00;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	retained->mag_addr = 0x00;
#endif
	retained->imu_reg = 0xFF;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	retained->mag_reg = 0xFF;
#endif
	retained_update();
}

static int sensor_scan_imu_once(void)
{
	int imu_id = -1;
#if SENSOR_IMU_SPI_EXISTS
	/* Bitbang has no controller frequency clamp; retain its DT validation cap. */
#if DT_NODE_HAS_COMPAT(DT_BUS(SENSOR_IMU_SPI_NODE), zephyr_spi_bitbang)
	sensor_imu_spi_dev.config.frequency = MIN(MHZ(10), DT_PROP(SENSOR_IMU_SPI_NODE, spi_max_frequency));
#else
	sensor_imu_spi_dev.config.frequency = MHZ(10);
#endif
	LOG_INF("Scanning SPI bus for IMU");
	imu_id = sensor_scan_imu_spi(&sensor_imu_spi_dev, &sensor_imu_dev_reg);
	if (imu_id >= 0) {
		sensor_interface_register_sensor_imu_spi(&sensor_imu_spi_dev);
	}
#endif
#if SENSOR_IMU_EXISTS
	if (imu_id < 0) {
		LOG_INF("Scanning I2C bus for IMU");
		imu_id = sensor_scan_imu(&sensor_imu_dev, &sensor_imu_dev_reg);
		if (imu_id >= 0) {
			sensor_interface_register_sensor_imu_i2c(&sensor_imu_dev);
		}
	}
#endif
#if !SENSOR_IMU_SPI_EXISTS && !SENSOR_IMU_EXISTS
	LOG_ERR("IMU node does not exist");
#endif
	return imu_id;
}

#if SENSOR_IMU_SPI_EXISTS && CONFIG_IMU_SPI_LSM6DSV_RECOVERY
static void sensor_spi_imu_recovery(void)
{
	// Send full BOOT (CTRL3 = 0x80) followed by SW_RESET (CTRL3 = 0x01) to
	// fully reload trim/registers and clear any stuck SPI state. Asserting CS
	// during each write also terminates any stuck transaction left over from
	// floating SPI pins during battery power-on.
	sensor_imu_spi_dev.config.frequency = MHZ(10);

	uint8_t boot_buf[2] = {0x12, 0x80}; // CTRL3.BOOT = 1 (reload memory)
	struct spi_buf b1 = {.buf = boot_buf, .len = sizeof(boot_buf)};
	struct spi_buf_set tx1 = {.buffers = &b1, .count = 1};
	spi_write_dt(&sensor_imu_spi_dev, &tx1);
	k_msleep(20); // BOOT recovery time: ~15 ms

	uint8_t reset_buf[2] = {0x12, 0x01}; // CTRL3.SW_RESET = 1
	struct spi_buf b2 = {.buf = reset_buf, .len = sizeof(reset_buf)};
	struct spi_buf_set tx2 = {.buffers = &b2, .count = 1};
	spi_write_dt(&sensor_imu_spi_dev, &tx2);
	k_msleep(50); // wait for IMU POR to complete after SW_RESET
}

// =============================================================================
// I2C bit-bang escape route for IMUs locked in I2C/I3C mode at POR.
//
// Failure mode: when the Mochi boots from an attached battery, the SPI CS pin
// (P0.01) is high-Z while the MCU initialises. The LSM6DSV samples CS at its
// internal POR rising edge — if it sees CS high, the IMU enters I2C/I3C mode
// and stays there until the next power cycle. After that, every SPI transaction
// returns garbage (WHO_AM_I = 0x00 / 0xFF). On the Mochi there's no firmware-
// controllable IMU power gate, so we can't power-cycle the part.
//
// LSM6DSV.IF_CFG.I2C_I3C_DISABLE (reg 0x03 bit 0) disables I2C/I3C and forces
// the device onto SPI. We can write that bit over I2C — bit-banged on the SPI
// pins, since in I2C mode the IMU re-uses MOSI as SDA and SCK as SCL.
//
// Pin map (Mochi `mochi_uf2.dts`):
//   spi3 MOSI = P0.05 → SDA in I2C mode
//   spi3 SCK  = P0.04 → SCL in I2C mode
//   spi3 CS   = P0.01 → tied HIGH = signal "I2C interface" (CS not used)
// =============================================================================

#include <hal/nrf_gpio.h>
#include <hal/nrf_spim.h>

#define BB_I2C_SDA_PIN     5     // P0.05
#define BB_I2C_SCL_PIN     4     // P0.04
#define BB_I2C_CS_PIN      1     // P0.01 — drive HIGH for I2C mode
#define BB_I2C_HALF_US     200   // ~2.5 kHz — slow but rock-solid on weak internal pull-ups
#define BB_I2C_STRETCH_US  20000 // max wait for slave to release SCL

static inline void bb_sda_release(void)
{
	nrf_gpio_cfg_input(BB_I2C_SDA_PIN, NRF_GPIO_PIN_PULLUP);
}
static inline void bb_sda_low(void)
{
	nrf_gpio_pin_clear(BB_I2C_SDA_PIN);
	nrf_gpio_cfg_output(BB_I2C_SDA_PIN);
}
static inline void bb_scl_release(void)
{
	nrf_gpio_cfg_input(BB_I2C_SCL_PIN, NRF_GPIO_PIN_PULLUP);
}
static inline void bb_scl_low(void)
{
	nrf_gpio_pin_clear(BB_I2C_SCL_PIN);
	nrf_gpio_cfg_output(BB_I2C_SCL_PIN);
}
static inline int bb_sda_read(void)
{
	return nrf_gpio_pin_read(BB_I2C_SDA_PIN);
}
static inline void bb_delay(void)
{
	k_busy_wait(BB_I2C_HALF_US);
}

static void bb_i2c_start(void)
{
	bb_sda_release();
	bb_scl_release();
	bb_delay();
	bb_sda_low();
	bb_delay();
	bb_scl_low();
	bb_delay();
}

static void bb_i2c_stop(void)
{
	bb_sda_low();
	bb_delay();
	bb_scl_release();
	bb_delay();
	bb_sda_release();
	bb_delay();
}

// Returns 0 on ACK, 1 on NACK
static int bb_i2c_write_byte(uint8_t b)
{
	for (int i = 7; i >= 0; i--) {
		if (b & (1 << i)) bb_sda_release(); else bb_sda_low();
		bb_delay();
		bb_scl_release();
		bb_delay();
		bb_scl_low();
		bb_delay();
	}
	bb_sda_release();
	bb_delay();
	bb_scl_release();
	bb_delay();
	int nack = bb_sda_read();
	bb_scl_low();
	bb_delay();
	return nack ? 1 : 0;
}

static uint8_t bb_i2c_read_byte(int send_ack)
{
	uint8_t v = 0;
	bb_sda_release();
	for (int i = 7; i >= 0; i--) {
		bb_delay();
		bb_scl_release();
		bb_delay();
		if (bb_sda_read()) v |= (1 << i);
		bb_scl_low();
	}
	if (send_ack) bb_sda_low(); else bb_sda_release();
	bb_delay();
	bb_scl_release();
	bb_delay();
	bb_scl_low();
	bb_sda_release();
	bb_delay();
	return v;
}

static int bb_i2c_read_reg(uint8_t addr, uint8_t reg, uint8_t *out)
{
	bb_i2c_start();
	if (bb_i2c_write_byte((addr << 1) | 0)) goto nack;
	if (bb_i2c_write_byte(reg)) goto nack;
	bb_i2c_start();
	if (bb_i2c_write_byte((addr << 1) | 1)) goto nack;
	*out = bb_i2c_read_byte(0);
	bb_i2c_stop();
	return 0;
nack:
	bb_i2c_stop();
	return -1;
}

static int bb_i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t data)
{
	bb_i2c_start();
	if (bb_i2c_write_byte((addr << 1) | 0)) goto nack;
	if (bb_i2c_write_byte(reg)) goto nack;
	if (bb_i2c_write_byte(data)) goto nack;
	bb_i2c_stop();
	return 0;
nack:
	bb_i2c_stop();
	return -1;
}

// Wait until SCL is high (released by all parties), or timeout.
// Returns 0 on success, -1 on timeout (slave is stuck holding SCL low).
static int bb_scl_wait_high(void)
{
	uint32_t waited = 0;
	while (nrf_gpio_pin_read(BB_I2C_SCL_PIN) == 0) {
		if (waited >= BB_I2C_STRETCH_US) return -1;
		k_busy_wait(10);
		waited += 10;
	}
	return 0;
}

// Try to talk to the IMU over I2C; if it answers, force I2C-disable so SPI
// resumes working on the next transaction. Returns 0 if the IMU was found
// and the disable command was sent, -1 if not found.
static int sensor_i2c_imu_recovery(void)
{
	LOG_INF("I2C recovery: starting");

	// Suspend Zephyr SPI driver
	sys_interface_suspend();

	// Belt-and-braces: force-disable SPIM3 at the register level and clear its
	// PSEL registers so the SPIM peripheral releases the pins entirely.
	// Without this, sys_interface_suspend may apply pinctrl-sleep but leave the
	// peripheral logically owning the pins, and our GPIO writes go nowhere.
	uint32_t saved_enable    = NRF_SPIM3->ENABLE;
	uint32_t saved_psel_mosi = NRF_SPIM3->PSEL.MOSI;
	uint32_t saved_psel_sck  = NRF_SPIM3->PSEL.SCK;
	uint32_t saved_psel_miso = NRF_SPIM3->PSEL.MISO;
	NRF_SPIM3->ENABLE    = SPIM_ENABLE_ENABLE_Disabled;
	NRF_SPIM3->PSEL.MOSI = 0xFFFFFFFFU;
	NRF_SPIM3->PSEL.SCK  = 0xFFFFFFFFU;
	NRF_SPIM3->PSEL.MISO = 0xFFFFFFFFU;
	LOG_INF("I2C recovery: SPIM3 disabled, ENABLE was 0x%08X", saved_enable);

	// Drive CS HIGH — signals "I2C interface" to the IMU (CS not used in I2C)
	nrf_gpio_pin_set(BB_I2C_CS_PIN);
	nrf_gpio_cfg_output(BB_I2C_CS_PIN);

	// Park SDA/SCL high (configured as inputs with pull-up = released)
	bb_sda_release();
	bb_scl_release();
	k_msleep(5);

	// Read the actual line state so we can confirm pins are under our control.
	int sda_idle = nrf_gpio_pin_read(BB_I2C_SDA_PIN);
	int scl_idle = nrf_gpio_pin_read(BB_I2C_SCL_PIN);
	LOG_INF("I2C recovery: idle bus state SDA=%d SCL=%d (both should be 1)", sda_idle, scl_idle);

	// I2C bus clear: 9 SCL pulses with SDA released — recovers I2C from any
	// stuck state where slave is mid-byte and holding SDA low waiting for clocks.
	for (int i = 0; i < 9; i++) {
		bb_scl_low();
		bb_delay();
		bb_scl_release();
		if (bb_scl_wait_high() < 0) {
			LOG_WRN("I2C recovery: SCL held low during bus-clear pulse %d", i);
		}
		bb_delay();
	}
	// Issue a STOP to leave the bus in a clean idle state
	bb_sda_low();
	bb_delay();
	bb_scl_release();
	bb_delay();
	bb_sda_release();
	k_msleep(2);

	// I3C broadcast probe (0x7E): if any I3C device is on the bus it ACKs.
	// This catches IMUs that have been latched into I3C-only mode.
	{
		bb_i2c_start();
		int ack = bb_i2c_write_byte((0x7E << 1) | 0);
		LOG_INF("I2C recovery: I3C broadcast probe 0x7E -> %s", ack == 0 ? "ACK" : "NACK");
		if (ack == 0) {
			// Send RSTDAA CCC (0x06) — resets dynamic-address assignment.
			// Should restore I2C compatibility on I3C-locked devices.
			LOG_INF("I2C recovery: sending I3C RSTDAA");
			bb_i2c_write_byte(0x06);
		}
		bb_i2c_stop();
		k_msleep(10);
	}

	// Full I2C bus scan — log every address that ACKs. Tells us whether
	// the IMU is somewhere unexpected, or if nothing is on the bus at all.
	LOG_INF("I2C recovery: bus scan 0x08-0x77...");
	int responders = 0;
	for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
		bb_i2c_start();
		int ack = bb_i2c_write_byte((addr << 1) | 0);
		bb_i2c_stop();
		if (ack == 0) {
			LOG_INF("I2C recovery:   ACK at 0x%02X", addr);
			responders++;
		}
	}
	LOG_INF("I2C recovery: bus scan done, %d responders", responders);

	// Probe both possible I2C addresses for LSM6DSV
	uint8_t who = 0;
	uint8_t addr_found = 0;
	for (uint8_t addr = 0x6A; addr <= 0x6B; addr++) {
		who = 0;
		int err = bb_i2c_read_reg(addr, 0x0F, &who);
		LOG_INF("I2C recovery: probe 0x%02X -> err=%d, WHO_AM_I=0x%02X", addr, err, who);
		if (err == 0 && (who == 0x70 || who == 0x71)) {
			addr_found = addr;
			break;
		}
	}

	if (addr_found) {
		LOG_INF("I2C recovery: writing IF_CFG.I2C_DISABLE on 0x%02X", addr_found);
		int err1 = bb_i2c_write_reg(addr_found, 0x03, 0x01); // IF_CFG.I2C_I3C_DISABLE
		LOG_INF("I2C recovery: IF_CFG write err=%d", err1);
		k_msleep(2);
		int err2 = bb_i2c_write_reg(addr_found, 0x12, 0x01); // CTRL3.SW_RESET
		LOG_INF("I2C recovery: SW_RESET via I2C err=%d", err2);
		k_msleep(50);
	} else {
		LOG_WRN("I2C recovery: LSM6DSV did not respond on 0x6A or 0x6B");
	}

	// Park pins, return to defaults
	bb_sda_release();
	bb_scl_release();
	nrf_gpio_cfg_default(BB_I2C_SDA_PIN);
	nrf_gpio_cfg_default(BB_I2C_SCL_PIN);
	nrf_gpio_cfg_default(BB_I2C_CS_PIN);

	// Restore SPIM3 PSELs so sys_interface_resume can re-enable cleanly
	NRF_SPIM3->PSEL.MOSI = saved_psel_mosi;
	NRF_SPIM3->PSEL.SCK  = saved_psel_sck;
	NRF_SPIM3->PSEL.MISO = saved_psel_miso;

	sys_interface_resume();

	return addr_found ? 0 : -1;
}
#endif

#if CONFIG_IMU_LOCKUP_DRAIN_RECOVERY
__attribute__((noreturn))
static void sensor_drain_mode(void)
{
	LOG_WRN("============================================================");
	LOG_WRN("  IMU is unrecoverable on this boot — entering drain mode.");
	LOG_WRN("  Battery will fully deplete (a few hours), then the device");
	LOG_WRN("  will power off. Plug in USB-C AFTER it powers off to");
	LOG_WRN("  recover (the IMU needs a true power cycle).");
	LOG_WRN("============================================================");

	// The LED engine has no solid-white pattern; show the standard "sensor
	// missing" fault so the customer sees a distinct red state while the
	// drive-strength boost below makes the LED burn extra current.
	led_fault_publish(LED_OWNER_SENSOR, LED_FAULT_SENSOR_MISSING, 0);

	// Make sure the SPI bus is left enabled so any IMU traffic continues to
	// burn power, and the ESB thread keeps spamming pair packets in the
	// background — which contributes radio current.
	sys_interface_resume();

	// === Boost #1: triple LED current ===
	// The pinctrl-default for pwm0 sets DRIVE = D0S1 (open-source, standard).
	// Standard drive caps each pin at ~5 mA. Switch to D0H1 (open-source,
	// high drive) — same logical behaviour, but each LED can now source up
	// to ~15 mA. The PWM peripheral still owns the pin via PSEL; only the
	// pad-driver strength changes. Mochi LED pin map: red=P0.20, grn=P0.09,
	// blu=P0.17 (from mochi_uf2.dts pwm0_default).
	const uint32_t led_pins[] = { 20, 9, 17 };
	for (int i = 0; i < 3; i++) {
		uint32_t pin = led_pins[i];
		uint32_t cnf = NRF_P0->PIN_CNF[pin];
		cnf = (cnf & ~GPIO_PIN_CNF_DRIVE_Msk)
			| ((uint32_t)5 << GPIO_PIN_CNF_DRIVE_Pos); // D0H1
		NRF_P0->PIN_CNF[pin] = cnf;
	}
	LOG_INF("Drain mode: LED pins boosted to high-drive (D0H1)");

	// === Boost #2: disable internal DCDC ===
	// Forces the nRF52833 onto its internal LDO regulator, which is less
	// efficient — burns the difference as heat = more current draw from
	// the battery. Worth ~5 mA at our load.
	NRF_POWER->DCDCEN = 0;
	LOG_INF("Drain mode: DCDC disabled, forced to LDO");

	// === Boost #3: force HFCLK on ===
	// Keeps the 32 MHz HFXO running continuously instead of letting the
	// kernel idle to LFCLK between activity bursts. ~+1.5 mA.
	NRF_CLOCK->TASKS_HFCLKSTART = 1;

	// Tight CPU loop. Reduced yield interval to 1 ms (was 2 ms) so the CPU
	// is active more of the time. Other threads (ESB, watchdog feeders)
	// still get scheduled because they're high priority.
	volatile float burn = 1.0f;
	while (1) {
		// CPU-intensive busy work, ~5 ms per iteration
		for (int i = 0; i < 50000; i++) {
			burn = burn * 1.0001f + 0.0001f;
			if (burn > 100.0f) burn = 1.0f;
		}
		k_msleep(1); // yield briefly to other threads
	}
}
#endif

int sensor_scan(struct sensor_binding *binding)
{
	sensor_scan_read();
	// Enable external clock for IMU if hardware is available
	float clock_actual_rate = 0;
	int clock_err = set_sensor_clock(true, 32768, &clock_actual_rate);
	if (clock_err == 0 && clock_actual_rate != 0) {
		LOG_INF("Sensor clock enabled: %.2fHz", (double)clock_actual_rate);
	}

	bool retained_imu_known = sensor_imu_dev.addr != 0 || sensor_imu_dev_reg != 0xFF;
	sensor_scan_last_power_up_delay_ms
		= retained_imu_known ? CONFIG_SENSOR_RETAINED_SCAN_POWER_UP_DELAY_MS : SENSOR_SCAN_COLD_POWER_UP_DELAY_MS;
	if (sensor_scan_last_power_up_delay_ms > 0) {
		k_msleep(sensor_scan_last_power_up_delay_ms);
	}

#if SENSOR_IMU_SPI_EXISTS && CONFIG_IMU_SPI_LSM6DSV_RECOVERY
	// Proactive recovery: customers report the LSM6DSV gets stuck on first
	// battery-only boot. Send SW_RESET before the first scan to skip the
	// guaranteed-fail path on affected units.
	sensor_spi_imu_recovery();
#endif

	int imu_id = sensor_scan_imu_once();
	/* Failed boot probes need a real power-up retry, not another 5 ms.
	 * Keep the successful fast path unchanged. Both full rescans fit well
	 * within the existing 10 s scan watchdog and run only after failure. */
	for (unsigned retry = 0; imu_id < 0 && retry < 2; retry++) {
		unsigned delay_ms = retry ? 1000U : 250U;
		LOG_WRN("No IMU found; retrying full scan in %u ms", delay_ms);
		k_msleep(delay_ms);
		sensor_imu_dev.addr = 0x00;
		sensor_imu_dev_reg = 0xFF;
		imu_id = sensor_scan_imu_once();
	}
#if SENSOR_IMU_SPI_EXISTS && CONFIG_IMU_SPI_LSM6DSV_RECOVERY
	for (unsigned attempt = 0; imu_id < 0 && attempt < 3; attempt++) {
		k_msleep(100);
		LOG_WRN("No IMU found; recovery attempt %u", attempt + 1);
		watchdog_feed(WDT_CHANNEL_SCAN);
		sensor_imu_dev.addr = 0x00;
		sensor_imu_dev_reg = 0xFF;
		if (attempt == 0) {
			// Most failing units have the IMU locked in I2C mode, so try the
			// bit-banged escape route first.
			sensor_i2c_imu_recovery();
		} else {
			sensor_spi_imu_recovery();
		}
		imu_id = sensor_scan_imu_once();
	}
#endif
#if CONFIG_IMU_LOCKUP_DRAIN_RECOVERY
	/* Only for an IMU that has never answered this boot: a later rescan of a
	 * stalled sensor keeps retrying instead. */
	static bool imu_seen;
	imu_seen |= imu_id >= 0;
	if (!imu_seen) {
		sensor_drain_mode(); // never returns
	}
#endif
	if (imu_id >= (int)ARRAY_SIZE(dev_imu_names)) {
		LOG_WRN("Found unknown device");
	} else if (imu_id < 0) {
		LOG_ERR("No IMU detected");
	} else {
		LOG_INF("Found %s", dev_imu_names[imu_id]);
	}
	if (imu_id >= 0) {
		if (imu_id >= (int)ARRAY_SIZE(sensor_imus) || sensor_imus[imu_id] == NULL
			|| sensor_imus[imu_id] == &sensor_imu_none) {
			sensor_scan_clear(); // clear invalid sensor data
			binding->imu = &sensor_imu_none;
			LOG_ERR("IMU not supported");
			set_sensor_fault(SYS_SENSOR_FAULT_OTHER);
			return -1; // an IMU was detected but not supported
		}
		binding->imu = sensor_imus[imu_id];
	} else {
		sensor_scan_clear(); // clear invalid sensor data
		binding->imu = &sensor_imu_none;
		set_sensor_fault(SYS_SENSOR_FAULT_MISSING);
		return -1; // no IMU detected! something is very wrong
	}

#if CONFIG_SENSOR_USE_MAGNETOMETER
	int mag_id = -1;
#if SENSOR_MAG_SPI_EXISTS
	const uint32_t mag_spi_hz = MIN(DT_PROP(SENSOR_MAG_SPI_NODE, spi_max_frequency), MHZ(10));
	struct spi_dt_spec *probe_bus = &sensor_mag_spi_dev;
#if IS_ENABLED(CONFIG_SENSOR_DRV_AK09940) && DT_PROP(SENSOR_MAG_SPI_NODE, spi_max_frequency) > 2000000
	/* AK09940A needs >=150 ns per half-cycle. A separate config pointer lets
	 * the controller switch from slow discovery to full speed for other chips. */
	static struct spi_dt_spec slow_probe = SPI_DT_SPEC_GET(SENSOR_MAG_SPI_NODE, SPI_OP);
	slow_probe.config.frequency = MHZ(2);
	probe_bus = &slow_probe;
#endif
	sensor_mag_spi_dev.config.frequency = mag_spi_hz;
	LOG_INF("Scanning SPI bus for magnetometer");
	mag_id = sensor_scan_mag_spi(probe_bus, &sensor_mag_dev_reg);
	if (mag_id >= 0) {
		if (mag_id == MAG_AK09940)
			sensor_mag_spi_dev.config.frequency = probe_bus->config.frequency;
		sensor_interface_register_sensor_mag_spi(&sensor_mag_spi_dev);
	}
#endif
#if SENSOR_MAG_EXISTS
	if (mag_id < 0) {
		LOG_INF("Scanning bus for magnetometer");
		mag_id = sensor_scan_mag(&sensor_mag_dev, &sensor_mag_dev_reg);
		if (mag_id >= 0) {
			sensor_interface_register_sensor_mag_i2c(&sensor_mag_dev);
		}
	}
	if (mag_id < 0 && !(sensor_imu_dev_reg & 0x80)) // I2C IMU
	{
		// IMU may support passthrough mode if the magnetometer is connected through the IMU
		int err = binding->imu->ext_setup(SENSOR_EXT_MODE_I2C_PASSTHROUGH); // reset later ends scan mode
		if (!err) {
			LOG_INF("Scanning bus for magnetometer through IMU passthrough");
			if (sensor_mag_dev.addr > 0x80) // marked as external
			{
				sensor_mag_dev.addr &= 0x7F;
				/* 0x7F+ or <8 = invalid; allow high addrs e.g. QMC6309 0x7C */
				if (sensor_mag_dev.addr >= 0x7F || sensor_mag_dev.addr < 8) {
					sensor_mag_dev.addr = 0x00; // reset to trigger full scan
					sensor_mag_dev_reg = 0xFF;
				}
			} else {
				sensor_mag_dev.addr = 0x00; // reset magnetometer data
				sensor_mag_dev_reg = 0xFF;
			}
			mag_id = sensor_scan_mag(&sensor_mag_dev, &sensor_mag_dev_reg);
			if (mag_id >= 0) {
				sensor_mag_dev.addr |= 0x80;                               // mark as external
				sensor_interface_register_sensor_mag_i2c(&sensor_mag_dev); // can register as i2c
			}
		}
	}
#endif
#if SENSOR_MAG_EXT_EXISTS
	if (mag_id < 0 && (sensor_imu_dev_reg & 0x80)) // SPI IMU
	{
		// IMU may support I2CM if the magnetometer is connected through the IMU
		int err = binding->imu->ext_setup(SENSOR_EXT_MODE_I2CM_PROXY);
		if (!err) {
			LOG_INF("Scanning bus for magnetometer through IMU I2CM");
			if (sensor_mag_dev.addr > 0x80) // marked as external
			{
				sensor_mag_dev.addr &= 0x7F;
				/* 0x7F+ or <8 = invalid; allow high addrs e.g. QMC6309 0x7C */
				if (sensor_mag_dev.addr >= 0x7F || sensor_mag_dev.addr < 8) {
					sensor_mag_dev.addr = 0x00; // reset to trigger full scan
					sensor_mag_dev_reg = 0xFF;
				}
			} else {
				sensor_mag_dev.addr = 0x00; // reset magnetometer data
				sensor_mag_dev_reg = 0xFF;
			}
			mag_id = sensor_scan_mag_ext(sensor_interface_ext_get(), &sensor_mag_dev.addr, &sensor_mag_dev_reg);
			if (mag_id >= 0 && mag_id < (int)ARRAY_SIZE(sensor_mags) && sensor_mags[mag_id] != NULL
				&& sensor_mags[mag_id] != &sensor_mag_none) {
				err = sensor_interface_register_sensor_mag_ext(
					sensor_mag_dev.addr,
					sensor_mags[mag_id]->ext_min_burst,
					sensor_mags[mag_id]->ext_burst
				);
				sensor_mag_dev.addr |= 0x80; // mark as external
				if (err) {
					mag_id = -1;
					LOG_ERR("Failed to register magnetometer external interface");
				}
			}
		}
	}
#endif
#if !SENSOR_MAG_SPI_EXISTS && !SENSOR_MAG_EXISTS && !SENSOR_MAG_EXT_EXISTS
	LOG_WRN("Magnetometer node does not exist");
#endif
	if (mag_id >= (int)ARRAY_SIZE(dev_mag_names)) {
		LOG_WRN("Found unknown device");
	} else if (mag_id < 0) {
		LOG_WRN("No magnetometer detected");
	} else {
		LOG_INF("Found %s", sensor_mag_display_name(mag_id));
	}
	if (mag_id >= 0) // if there is no magnetometer we do not care as much
	{
		if (mag_id >= (int)ARRAY_SIZE(sensor_mags) || sensor_mags[mag_id] == NULL
			|| sensor_mags[mag_id] == &sensor_mag_none) {
			binding->mag = &sensor_mag_none;
			binding->mag_available = false;
			LOG_ERR("Magnetometer not supported");
		} else {
			binding->mag = sensor_mags[mag_id];
#if IS_ENABLED(CONFIG_SENSOR_DRV_QMC6309)
			if (mag_id == MAG_QMC6309) {
				qmc_set_variant((sensor_mag_dev.addr & 0x7f) == 0x0c);
			}
#endif
			binding->mag_available = true;
		}
	} else {
		binding->mag = &sensor_mag_none;
		binding->mag_available = false; // marked as not available
	}
#endif

	sensor_scan_write();
	binding->imu_id = imu_id;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	binding->mag_id = mag_id;
#endif
	return 0;
}
