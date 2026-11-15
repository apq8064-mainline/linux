// SPDX-License-Identifier: GPL-2.0

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_clk.h>
#include <linux/of_platform.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-subdev.h>
#include <media/media-entity.h>

#define M10MO_FLASH_CONFIG_COMMAND	{ 0x00, 0x04, 0x13, 0x00, 0x00, 0x05, 0x00, 0x01, 0x7f }
#define M10MO_BOOT_ROM_RETRIES	300
#define M10MO_BOOT_RETRIES	500
#define M10MO_SETUP_RETRIES	100
#define M10MO_MONITOR_RETRIES	150
#define M10MO_MONITOR_ATTEMPTS	5
#define M10MO_CAF_INTERVAL_MS	2000

#define TLMM_MUX_CTL_ENABLE				BIT(0)
#define TLMM_MUX_CTL_ROUTE_MASK				BIT(1)
#define M10MO_CMD_SIZE					5
#define M10MO_CMD_READ					1
#define M10MO_CMD_WRITE					2
#define M10MO_CAT_FLASH					0x0f
#define M10MO_FLASH_START				0x12
#define M10MO_SYS_MODE					0x0b
#define M10MO_SYS_INT_FACTOR				0x1c
#define M10MO_MODE_MONITOR				2
#define M10MO_POLL_MIN_US				3000
#define M10MO_POLL_MAX_US				5000
#define M10MO_POWER_SETTLE_MIN_US			1000
#define M10MO_POWER_SETTLE_MAX_US			2000
#define M10MO_RAIL_SETTLE_MIN_US			2000
#define M10MO_RAIL_SETTLE_MAX_US			3000
#define M10MO_RESET_MIN_US				50000
#define M10MO_RESET_MAX_US				60000
#define M10MO_BOOT_POLL_MIN_US				10000
#define M10MO_BOOT_POLL_MAX_US				11000
#define M10MO_COMMAND_MIN_US				12000
#define M10MO_COMMAND_MAX_US				13000
#define M10MO_SETUP_POLL_MIN_US				20000
#define M10MO_SETUP_POLL_MAX_US				25000
#define M10MO_MONITOR_POLL_MIN_US			9000
#define M10MO_MONITOR_POLL_MAX_US			11000
#define M10MO_MONITOR_RETRY_MS				500

#define M10MO_CAT_PARM					0x01
#define M10MO_PARM_MON_SIZE				0x01
#define M10MO_MON_SIZE_1440_1080			0x37
#define M10MO_PARM_MON_FPS				0x02
#define M10MO_PARM_MON_FPS_VAL_01			0x01
#define M10MO_CAT_CAPPARM				0x0b
#define M10MO_CAPPARM_MAIN_IMG_SIZE			0x01
#define M10MO_MAIN_SIZE_4128_3096			0x2c
#define M10MO_CAPPARM_YUVOUT_MAIN			0x00
#define M10MO_CAPPARM_YUVOUT_MAIN_VAL_01		0x01
#define M10MO_CAT_CAPCTRL				0x0c
#define M10MO_CAPCTRL_REG_00				0x00
#define M10MO_CAPCTRL_REG_00_VAL_0F			0x0f
#define M10MO_PARM_REG_0F				0x0f
#define M10MO_PARM_REG_0F_VAL_01			0x01
#define M10MO_CAPPARM_REG_77				0x77
#define M10MO_CAPPARM_REG_77_VAL_01			0x01
#define M10MO_PARM_REG_3C				0x3c
#define M10MO_PARM_REG_3C_VAL_00			0x00
#define M10MO_CAT_MON					0x02
#define M10MO_MON_ZSL					0xcf
#define M10MO_MON_ZSL_DISABLED				0x00
#define M10MO_MON_EFFECT				0x0b
#define M10MO_MON_EFFECT_VAL_00				0x00
#define M10MO_MON_REG_01				0x01
#define M10MO_MON_REG_01_VAL_01				0x01
#define M10MO_CAT_AE					0x03
#define M10MO_AE_FLICKER				0x06
#define M10MO_FLICKER_50HZ				0x05
#define M10MO_PARM_REG_0E				0x0e
#define M10MO_PARM_REG_0E_VAL_00			0x00
#define M10MO_AE_EP_MODE_CAP				0x0b
#define M10MO_AE_EP_FIXED_30FPS				0x02
#define M10MO_AE_LOCK					0x00
#define M10MO_AE_LOCK_VAL_00				0x00
#define M10MO_CAT_WB					0x06
#define M10MO_WB_REG_00					0x00
#define M10MO_WB_REG_00_VAL_00				0x00
#define M10MO_AE_MODE					0x01
#define M10MO_AE_MODE_VAL_00				0x00
#define M10MO_AE_REG_09					0x09
#define M10MO_AE_REG_09_VAL_04				0x04
#define M10MO_WB_MODE					0x02
#define M10MO_WB_MODE_VAL_01				0x01
#define M10MO_AE_ISO					0x05
#define M10MO_AE_ISO_VAL_00				0x00
#define M10MO_CAPCTRL_REG_0B				0x0b
#define M10MO_CAPCTRL_REG_0B_VAL_00			0x00
#define M10MO_CAT_LENS					0x0a
#define M10MO_LENS_AF_MODE				0x01
#define M10MO_LENS_AF_MODE_VAL_00			0x00
#define M10MO_CAT_TEST					0x0d
#define M10MO_TEST_CSI_OUTPUT				0xb6
#define M10MO_TEST_CSI_OUTPUT_VAL_00			0x00
#define M10MO_AE_FLICKER_VAL_00				0x00
#define M10MO_AF_CONTINUOUS				0x03
#define M10MO_TEST_CSI_OUTPUT_VAL_02			0x02
#define M10MO_CAT_SYS					0x00
#define M10MO_SYS_INT_ENABLE				0x10
#define M10MO_SYS_INT_ENABLE_VAL_01			0x01
#define M10MO_LENS_AF_EXECUTE				0x02
#define M10MO_LENS_AF_EXECUTE_VAL_01			0x01
#define M10MO_MCLK_RATE					24000000
#define M10MO_DVDD_UV					1100000
#define TLMM_MUX_RW_CAMERA				0x200

#define M10MO_FWLOADER_ADDR				0x1f

#define TLMM_MUX_RW_OFF					0x3e0
#define TLMM_MUX_CTL_OFF				0x20b8

#define M10MO_BUS_CODE					MEDIA_BUS_FMT_UYVY8_2X8
#define M10MO_DEFAULT_WIDTH				1440
#define M10MO_DEFAULT_HEIGHT				1080

struct m10mo_reg_val {
	u8 cat;
	u8 reg;
	u8 val;
};

/* Wait for parameter setup to complete before enabling CSI output. */
static const struct m10mo_reg_val m10mo_setup_pre[] = {
	{ M10MO_CAT_PARM, M10MO_PARM_MON_SIZE, M10MO_MON_SIZE_1440_1080 },
	{ M10MO_CAT_PARM, M10MO_PARM_MON_FPS, M10MO_PARM_MON_FPS_VAL_01 },
	{ M10MO_CAT_CAPPARM, M10MO_CAPPARM_MAIN_IMG_SIZE, M10MO_MAIN_SIZE_4128_3096 },
	{ M10MO_CAT_CAPPARM, M10MO_CAPPARM_YUVOUT_MAIN, M10MO_CAPPARM_YUVOUT_MAIN_VAL_01 },
	{ M10MO_CAT_CAPCTRL, M10MO_CAPCTRL_REG_00, M10MO_CAPCTRL_REG_00_VAL_0F },
	{ M10MO_CAT_PARM, M10MO_PARM_REG_0F, M10MO_PARM_REG_0F_VAL_01 },
	{ M10MO_CAT_CAPPARM, M10MO_CAPPARM_REG_77, M10MO_CAPPARM_REG_77_VAL_01 },
	{ M10MO_CAT_PARM, M10MO_PARM_REG_3C, M10MO_PARM_REG_3C_VAL_00 },
	{ M10MO_CAT_MON, M10MO_MON_ZSL, M10MO_MON_ZSL_DISABLED },
	{ M10MO_CAT_MON, M10MO_MON_EFFECT, M10MO_MON_EFFECT_VAL_00 },
	{ M10MO_CAT_MON, M10MO_MON_REG_01, M10MO_MON_REG_01_VAL_01 },
	{ M10MO_CAT_AE, M10MO_AE_FLICKER, M10MO_FLICKER_50HZ },
	{ M10MO_CAT_PARM, M10MO_PARM_REG_0E, M10MO_PARM_REG_0E_VAL_00 },
	/* Downstream fixed-30-fps policy disables ZSL and selects this AE program. */
	{ M10MO_CAT_MON, M10MO_MON_ZSL, M10MO_MON_ZSL_DISABLED },
	{ M10MO_CAT_AE, M10MO_AE_EP_MODE_CAP, M10MO_AE_EP_FIXED_30FPS },
	{ M10MO_CAT_AE, M10MO_AE_LOCK, M10MO_AE_LOCK_VAL_00 },
	{ M10MO_CAT_WB, M10MO_WB_REG_00, M10MO_WB_REG_00_VAL_00 },
	{ M10MO_CAT_AE, M10MO_AE_MODE, M10MO_AE_MODE_VAL_00 },
	{ M10MO_CAT_AE, M10MO_AE_REG_09, M10MO_AE_REG_09_VAL_04 },
	{ M10MO_CAT_WB, M10MO_WB_MODE, M10MO_WB_MODE_VAL_01 },
	{ M10MO_CAT_AE, M10MO_AE_ISO, M10MO_AE_ISO_VAL_00 },
	{ M10MO_CAT_CAPCTRL, M10MO_CAPCTRL_REG_0B, M10MO_CAPCTRL_REG_0B_VAL_00 },
	{ M10MO_CAT_LENS, M10MO_LENS_AF_MODE, M10MO_LENS_AF_MODE_VAL_00 },
	{ M10MO_CAT_TEST, M10MO_TEST_CSI_OUTPUT, M10MO_TEST_CSI_OUTPUT_VAL_00 },
	{ M10MO_CAT_MON, M10MO_MON_REG_01, M10MO_MON_REG_01_VAL_01 },
	{ M10MO_CAT_AE, M10MO_AE_FLICKER, M10MO_AE_FLICKER_VAL_00 },
	{ M10MO_CAT_AE, M10MO_AE_LOCK, M10MO_AE_LOCK_VAL_00 },
	{ M10MO_CAT_WB, M10MO_WB_REG_00, M10MO_WB_REG_00_VAL_00 },
};

static const struct m10mo_reg_val m10mo_setup_tail[] = {
	{ M10MO_CAT_LENS, M10MO_LENS_AF_MODE, M10MO_AF_CONTINUOUS },
	{ M10MO_CAT_TEST, M10MO_TEST_CSI_OUTPUT, M10MO_TEST_CSI_OUTPUT_VAL_02 },
	{ M10MO_CAT_SYS, M10MO_SYS_INT_ENABLE, M10MO_SYS_INT_ENABLE_VAL_01 },
};

static const struct m10mo_reg_val m10mo_post[] = {
	{ M10MO_CAT_LENS, M10MO_LENS_AF_MODE, M10MO_AF_CONTINUOUS },
	{ M10MO_CAT_LENS, M10MO_LENS_AF_EXECUTE, M10MO_LENS_AF_EXECUTE_VAL_01 },
	{ M10MO_CAT_MON, M10MO_MON_REG_01, M10MO_MON_REG_01_VAL_01 },
	{ M10MO_CAT_AE, M10MO_AE_LOCK, M10MO_AE_LOCK_VAL_00 },
	{ M10MO_CAT_WB, M10MO_WB_REG_00, M10MO_WB_REG_00_VAL_00 },
	{ M10MO_CAT_MON, M10MO_MON_REG_01, M10MO_MON_REG_01_VAL_01 },
	{ M10MO_CAT_AE, M10MO_AE_LOCK, M10MO_AE_LOCK_VAL_00 },
	{ M10MO_CAT_WB, M10MO_WB_REG_00, M10MO_WB_REG_00_VAL_00 },
};

struct m10mo {
	struct i2c_client *i2c;
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrl_handler;
	struct regulator *vddcore;
	struct regulator *vddd;
	struct regulator *vddio;
	struct regulator *mipi_vdd;
	struct gpio_desc *ana_enable;
	struct gpio_desc *af_enable;
	struct gpio_desc *reset;
	struct gpio_desc *isp_irq;
	struct clk *mclk;
	struct clk *pll8;
	void __iomem *tlmm;
	struct pinctrl *pinctrl;
	struct device *pinctrl_owner;
	struct pinctrl_state *pins_cam_i2c;
	struct pinctrl_state *pins_idle;
	struct delayed_work caf_work;
	struct media_pad pad;
	bool powered;
	bool fw_running;
	bool streaming;
};

static struct m10mo *to_m10mo(struct v4l2_subdev *sd)
{
	return container_of(sd, struct m10mo, sd);
}

static int m10mo_write(struct m10mo *m, u8 cat, u8 reg, u8 val)
{
	u8 buf[5] = { M10MO_CMD_SIZE, M10MO_CMD_WRITE, cat, reg, val };
	struct i2c_msg msg = {

		.addr = M10MO_FWLOADER_ADDR,
		.flags = 0, .len = 5, .buf = buf,
	};

	return i2c_transfer(m->i2c->adapter, &msg, 1) == 1 ? 0 : -EIO;
}

static int m10mo_cat_read(struct m10mo *m, u8 cat, u8 reg, u8 *val)
{
	u8 wbuf[5] = { M10MO_CMD_SIZE, M10MO_CMD_READ, cat, reg, 1 };
	u8 rbuf[2];
	struct i2c_msg msgs[2] = {
		{ .addr = M10MO_FWLOADER_ADDR, .flags = 0,
		  .len = 5, .buf = wbuf },
		{ .addr = M10MO_FWLOADER_ADDR,
		  .flags = I2C_M_RD, .len = 2, .buf = rbuf },
	};

	if (i2c_transfer(m->i2c->adapter, msgs, 2) != 2)
		return -EIO;
	*val = rbuf[1];
	return 0;
}

static void m10mo_caf_work(struct work_struct *work)
{
	struct m10mo *m = container_of(to_delayed_work(work),
				       struct m10mo, caf_work);

	if (m->streaming)
		m10mo_write(m, M10MO_CAT_LENS, M10MO_LENS_AF_EXECUTE,
			    M10MO_LENS_AF_EXECUTE_VAL_01);
	if (m->streaming)
		schedule_delayed_work(&m->caf_work, msecs_to_jiffies(M10MO_CAF_INTERVAL_MS));
}

static int m10mo_power_on(struct m10mo *m)
{
	struct device *dev = &m->i2c->dev;
	int ret, i;

	ret = regulator_enable(m->vddcore);
	if (ret)
		return ret;
	usleep_range(M10MO_POWER_SETTLE_MIN_US, M10MO_POWER_SETTLE_MAX_US);

	gpiod_set_value_cansleep(m->ana_enable, 1);

	ret = regulator_set_voltage(m->vddd, M10MO_DVDD_UV, M10MO_DVDD_UV);
	if (ret)
		goto err_vddcore;
	ret = regulator_enable(m->vddd);
	if (ret)
		goto err_vddcore;

	gpiod_set_value_cansleep(m->af_enable, 1);
	usleep_range(M10MO_RAIL_SETTLE_MIN_US, M10MO_RAIL_SETTLE_MAX_US);

	ret = regulator_enable(m->vddio);
	if (ret)
		goto err_vddd;
	usleep_range(M10MO_RAIL_SETTLE_MIN_US, M10MO_RAIL_SETTLE_MAX_US);

	writel(readl(m->tlmm + TLMM_MUX_RW_OFF) | TLMM_MUX_RW_CAMERA,
	       m->tlmm + TLMM_MUX_RW_OFF);
	writel((readl(m->tlmm + TLMM_MUX_CTL_OFF) | TLMM_MUX_CTL_ENABLE) & ~TLMM_MUX_CTL_ROUTE_MASK,
	       m->tlmm + TLMM_MUX_CTL_OFF);

	ret = clk_prepare_enable(m->mclk);
	if (ret)
		goto err_vddio;

	gpiod_set_value_cansleep(m->reset, 0);
	usleep_range(M10MO_RESET_MIN_US, M10MO_RESET_MAX_US);
	gpiod_set_value_cansleep(m->reset, 1);

	if (!IS_ERR(m->mipi_vdd)) {
		ret = regulator_enable(m->mipi_vdd);
		if (ret)
			dev_warn(dev, "mipi-vdd enable failed: %d\n", ret);
	}

	m->powered = true;
	return 0;

err_vddio:
	regulator_disable(m->vddio);
err_vddd:
	gpiod_set_value_cansleep(m->af_enable, 0);
	regulator_disable(m->vddd);
err_vddcore:
	gpiod_set_value_cansleep(m->ana_enable, 0);
	regulator_disable(m->vddcore);
	return ret;
}

/* Power-cycle between streams to restart firmware in parameter mode. */
static void m10mo_power_off(struct m10mo *m)
{
	if (!m->powered)
		return;
	if (!IS_ERR(m->mipi_vdd))
		regulator_disable(m->mipi_vdd);
	gpiod_set_value_cansleep(m->reset, 0);
	clk_disable_unprepare(m->mclk);

	writel(readl(m->tlmm + TLMM_MUX_CTL_OFF) & ~TLMM_MUX_CTL_ENABLE,
	       m->tlmm + TLMM_MUX_CTL_OFF);
	writel(readl(m->tlmm + TLMM_MUX_RW_OFF) & ~TLMM_MUX_RW_CAMERA,
	       m->tlmm + TLMM_MUX_RW_OFF);

	pinctrl_select_state(m->pinctrl, m->pins_idle);
	regulator_disable(m->vddio);
	gpiod_set_value_cansleep(m->af_enable, 0);
	regulator_disable(m->vddd);
	gpiod_set_value_cansleep(m->ana_enable, 0);
	regulator_disable(m->vddcore);
	m->powered = false;
	m->fw_running = false;
}

/* Read interrupt factors to clear the latched INT output. */
static void m10mo_ack_int(struct m10mo *m)
{
	u8 wbuf[5] = { M10MO_CMD_SIZE, M10MO_CMD_READ, M10MO_CAT_SYS,
		       M10MO_SYS_INT_FACTOR, 2 };
	u8 rbuf[3];
	struct i2c_msg msgs[2] = {
		{ .addr = M10MO_FWLOADER_ADDR, .flags = 0,
		  .len = 5, .buf = wbuf },
		{ .addr = M10MO_FWLOADER_ADDR,
		  .flags = I2C_M_RD, .len = 3, .buf = rbuf },
	};

	if (i2c_transfer(m->i2c->adapter, msgs, 2) != 2)
		dev_warn(&m->i2c->dev, "INT factor read failed\n");
}

static int m10mo_boot(struct m10mo *m)
{
	struct device *dev = &m->i2c->dev;
	u8 fc[9] = M10MO_FLASH_CONFIG_COMMAND;
	u8 start[5] = { M10MO_CMD_SIZE, M10MO_CMD_WRITE, M10MO_CAT_FLASH,
			M10MO_FLASH_START, 1 };
	struct i2c_msg msg = { .addr = M10MO_FWLOADER_ADDR, .flags = 0 };
	int i, ret;

	for (i = 0; i < M10MO_BOOT_ROM_RETRIES; i++) {
		if (gpiod_get_value_cansleep(m->isp_irq))
			break;
		usleep_range(M10MO_RAIL_SETTLE_MIN_US, M10MO_RAIL_SETTLE_MAX_US);
	}
	if (i == M10MO_BOOT_ROM_RETRIES) {
		dev_warn(dev, "boot: ISP IRQ silent after reset\n");
		return -ETIMEDOUT;
	}

	ret = pinctrl_select_state(m->pinctrl, m->pins_cam_i2c);
	if (ret) {
		dev_warn(dev, "boot: camera-route pinmux failed: %d\n", ret);
		return ret;
	}
	usleep_range(M10MO_POLL_MIN_US, M10MO_POLL_MAX_US);

	msg.len = 9;
	msg.buf = fc;
	i2c_transfer(m->i2c->adapter, &msg, 1);
	usleep_range(M10MO_POWER_SETTLE_MIN_US, M10MO_POWER_SETTLE_MAX_US);
	msg.len = 5;
	msg.buf = start;
	i2c_transfer(m->i2c->adapter, &msg, 1);

	for (i = 0; i < M10MO_BOOT_RETRIES; i++) {
		if (gpiod_get_value_cansleep(m->isp_irq))
			break;
		usleep_range(M10MO_BOOT_POLL_MIN_US, M10MO_BOOT_POLL_MAX_US);
	}
	if (i == M10MO_BOOT_RETRIES) {
		dev_warn(dev, "boot: INT silent after boot command\n");
		return -ETIMEDOUT;
	}

	m10mo_ack_int(m);
	m->fw_running = true;
	return 0;
}

static int m10mo_start_monitor(struct m10mo *m)
{
	struct device *dev = &m->i2c->dev;
	ktime_t t0, t1;
	u8 go[5] = { M10MO_CMD_SIZE, M10MO_CMD_WRITE, M10MO_CAT_SYS,
		     M10MO_SYS_MODE, M10MO_MODE_MONITOR };
	int i, k, try;

	t0 = ktime_get();
	for (k = 0; k < ARRAY_SIZE(m10mo_setup_pre); k++) {
		m10mo_write(m, m10mo_setup_pre[k].cat, m10mo_setup_pre[k].reg,
			    m10mo_setup_pre[k].val);
		usleep_range(M10MO_COMMAND_MIN_US, M10MO_COMMAND_MAX_US);
	}
	t1 = ktime_get();

	/* Wait for parameter setup to complete before enabling CSI output. */
	for (i = 0; i < M10MO_SETUP_RETRIES; i++) {
		u8 v;

		if (!m10mo_cat_read(m, M10MO_CAT_PARM, M10MO_PARM_MON_SIZE, &v) &&
		    v == M10MO_MON_SIZE_1440_1080)
			break;
		usleep_range(M10MO_SETUP_POLL_MIN_US, M10MO_SETUP_POLL_MAX_US);
	}
	dev_dbg(dev, "start_monitor: setup %lld ms, applied-wait %lld ms\n",
		ktime_to_ms(ktime_sub(t1, t0)),
		ktime_to_ms(ktime_sub(ktime_get(), t1)));

	for (k = 0; k < ARRAY_SIZE(m10mo_setup_tail); k++) {
		m10mo_write(m, m10mo_setup_tail[k].cat, m10mo_setup_tail[k].reg,
			    m10mo_setup_tail[k].val);
		usleep_range(M10MO_COMMAND_MIN_US, M10MO_COMMAND_MAX_US);
	}

	for (try = 0; try < M10MO_MONITOR_ATTEMPTS; try++) {
		struct i2c_msg msg = { .addr = M10MO_FWLOADER_ADDR,
				       .flags = 0, .len = 5, .buf = go };

		i2c_transfer(m->i2c->adapter, &msg, 1);
		for (i = 0; i < M10MO_MONITOR_RETRIES; i++) {
			if (gpiod_get_value_cansleep(m->isp_irq))
				break;
			usleep_range(M10MO_MONITOR_POLL_MIN_US, M10MO_MONITOR_POLL_MAX_US);
		}
		if (i < M10MO_MONITOR_RETRIES)
			break;
		msleep(M10MO_MONITOR_RETRY_MS);
	}
	if (try == M10MO_MONITOR_ATTEMPTS) {
		dev_warn(&m->i2c->dev, "monitor transition: no INT\n");
		return -ETIMEDOUT;
	}
	m10mo_ack_int(m);

	for (k = 0; k < ARRAY_SIZE(m10mo_post); k++) {
		m10mo_write(m, m10mo_post[k].cat, m10mo_post[k].reg,
			    m10mo_post[k].val);
		usleep_range(M10MO_RAIL_SETTLE_MIN_US, M10MO_RAIL_SETTLE_MAX_US);
	}

	m->streaming = true;
	schedule_delayed_work(&m->caf_work, msecs_to_jiffies(M10MO_CAF_INTERVAL_MS));
	return 0;
}

static void m10mo_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = M10MO_DEFAULT_WIDTH;
	fmt->height = M10MO_DEFAULT_HEIGHT;
	fmt->code = M10MO_BUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_SRGB;
	fmt->ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(V4L2_COLORSPACE_SRGB);
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_MAP_XFER_FUNC_DEFAULT(V4L2_COLORSPACE_SRGB);
}

static int m10mo_init_state(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state)
{
	m10mo_fill_format(v4l2_subdev_state_get_format(state, 0));
	return 0;
}

static int m10mo_enum_mbus_code(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = M10MO_BUS_CODE;
	return 0;
}

static int m10mo_enum_frame_size(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != M10MO_BUS_CODE)
		return -EINVAL;
	fse->min_width = fse->max_width = M10MO_DEFAULT_WIDTH;
	fse->min_height = fse->max_height = M10MO_DEFAULT_HEIGHT;
	return 0;
}

static int m10mo_get_pad_format(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_format *fmt)
{
	if (fmt->pad)
		return -EINVAL;
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		m10mo_fill_format(&fmt->format);
	else
		m10mo_fill_format(&fmt->format);
	return 0;
}

static int m10mo_set_pad_format(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_format *fmt)
{

	return m10mo_get_pad_format(sd, state, fmt);
}

static const struct v4l2_subdev_pad_ops m10mo_pad_ops = {
	.enum_mbus_code = m10mo_enum_mbus_code,
	.enum_frame_size = m10mo_enum_frame_size,
	.get_fmt = m10mo_get_pad_format,
	.set_fmt = m10mo_set_pad_format,
};

static int m10mo_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct m10mo *m = to_m10mo(sd);
	int ret;

	if (enable) {
		if (m->streaming)
			return 0;
		if (!m->powered) {
			ret = m10mo_power_on(m);
			if (ret)
				return ret;
		}
		if (!m->fw_running) {
			ret = m10mo_boot(m);
			if (ret)
				return ret;
		}
		ret = m10mo_start_monitor(m);
		if (ret)
			m10mo_power_off(m);
		return ret;
	}

	m->streaming = false;
	cancel_delayed_work_sync(&m->caf_work);
	m10mo_power_off(m);
	return 0;
}

static const struct v4l2_subdev_video_ops m10mo_video_ops = {
	.s_stream = m10mo_s_stream,
};

static int m10mo_subscribe_event(struct v4l2_subdev *sd, struct v4l2_fh *fh,
				 struct v4l2_event_subscription *sub)
{
	return v4l2_ctrl_subscribe_event(fh, sub);
}

static int m10mo_unsubscribe_event(struct v4l2_subdev *sd, struct v4l2_fh *fh,
				   struct v4l2_event_subscription *sub)
{
	return v4l2_event_unsubscribe(fh, sub);
}

static const struct v4l2_subdev_core_ops m10mo_core_ops = {
	.subscribe_event = m10mo_subscribe_event,
	.unsubscribe_event = m10mo_unsubscribe_event,
};

static const struct v4l2_subdev_ops m10mo_ops = {
	.core = &m10mo_core_ops,
	.video = &m10mo_video_ops,
	.pad = &m10mo_pad_ops,
};

static const struct v4l2_subdev_internal_ops m10mo_internal_ops = {
	.init_state = m10mo_init_state,
};

static const struct v4l2_ctrl_ops m10mo_ctrl_ops = {

};

static void m10mo_pll8_release(void *data)
{
	struct m10mo *m = data;

	clk_disable_unprepare(m->pll8);
	clk_put(m->pll8);
}

static void m10mo_tlmm_release(void *data)
{
	struct m10mo *m = data;

	iounmap(m->tlmm);
}

static void m10mo_pinctrl_release(void *data)
{
	struct m10mo *m = data;

	/* The adapter platform device owns the pinctrl handle. */
	put_device(m->pinctrl_owner);
}

static int m10mo_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct platform_device *gsbi4;
	struct device_node *mmcc, *tlmm_np;
	struct clk *parent;
	struct m10mo *m;
	int ret;

	m = devm_kzalloc(dev, sizeof(*m), GFP_KERNEL);
	if (!m)
		return -ENOMEM;
	m->i2c = client;

	m->vddcore = devm_regulator_get(dev, "vddcore");
	if (IS_ERR(m->vddcore))
		return dev_err_probe(dev, PTR_ERR(m->vddcore), "vddcore\n");
	m->vddd = devm_regulator_get(dev, "vddd");
	if (IS_ERR(m->vddd))
		return dev_err_probe(dev, PTR_ERR(m->vddd), "vddd\n");
	m->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(m->vddio))
		return dev_err_probe(dev, PTR_ERR(m->vddio), "vddio\n");
	m->mipi_vdd = devm_regulator_get_optional(dev, "mipi-vdd");

	m->ana_enable = devm_gpiod_get(dev, "ana-enable", GPIOD_OUT_LOW);
	if (IS_ERR(m->ana_enable))
		return dev_err_probe(dev, PTR_ERR(m->ana_enable),
				     "ana-enable\n");
	m->af_enable = devm_gpiod_get(dev, "af-enable", GPIOD_OUT_LOW);
	if (IS_ERR(m->af_enable))
		return dev_err_probe(dev, PTR_ERR(m->af_enable), "af-enable\n");
	m->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(m->reset))
		return dev_err_probe(dev, PTR_ERR(m->reset), "reset\n");
	m->isp_irq = devm_gpiod_get(dev, "isp-irq", GPIOD_IN);
	if (IS_ERR(m->isp_irq))
		return dev_err_probe(dev, PTR_ERR(m->isp_irq), "isp-irq\n");

	m->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(m->mclk))
		return dev_err_probe(dev, PTR_ERR(m->mclk), "mclk\n");

	/* Use PLL8 for a stable input to the CSI transmitter PLL. */
	mmcc = of_find_compatible_node(NULL, NULL, "qcom,mmcc-apq8064");
	m->pll8 = of_clk_get_by_name(mmcc, "pll8_vote");
	if (IS_ERR(m->pll8))
		m->pll8 = of_clk_get_by_name(mmcc, "pll8");
	of_node_put(mmcc);
	if (IS_ERR(m->pll8))
		return dev_err_probe(dev, PTR_ERR(m->pll8), "pll8\n");
	ret = clk_prepare_enable(m->pll8);
	if (ret) {
		clk_put(m->pll8);
		return dev_err_probe(dev, ret, "pll8 enable\n");
	}
	ret = devm_add_action_or_reset(dev, m10mo_pll8_release, m);
	if (ret)
		return ret;
	parent = clk_get_parent(m->mclk);
	if (parent) {
		clk_set_parent(parent, m->pll8);
		ret = clk_set_rate(parent, M10MO_MCLK_RATE);
	} else {
		ret = clk_set_rate(m->mclk, M10MO_MCLK_RATE);
	}
	if (ret)
		return dev_err_probe(dev, ret, "mclk rate\n");

	tlmm_np = of_find_compatible_node(NULL, NULL, "qcom,apq8064-pinctrl");
	m->tlmm = of_iomap(tlmm_np, 0);
	of_node_put(tlmm_np);
	if (!m->tlmm)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, m10mo_tlmm_release, m);
	if (ret)
		return ret;

	/* The adapter platform device owns the pinctrl handle. */
	gsbi4 = of_find_device_by_node(m->i2c->adapter->dev.of_node);
	if (!gsbi4)
		return dev_err_probe(dev, -ENODEV,
				     "gsbi4 i2c platform device\n");
	m->pinctrl_owner = &gsbi4->dev;
	ret = devm_add_action_or_reset(dev, m10mo_pinctrl_release, m);
	if (ret)
		return ret;
	m->pinctrl = pinctrl_get(m->pinctrl_owner);
	if (IS_ERR(m->pinctrl))
		return dev_err_probe(dev, PTR_ERR(m->pinctrl), "pinctrl\n");
	m->pins_cam_i2c = pinctrl_lookup_state(m->pinctrl, "cam");
	if (IS_ERR(m->pins_cam_i2c))
		return dev_err_probe(dev, PTR_ERR(m->pins_cam_i2c),
				     "cam state\n");
	m->pins_idle = pinctrl_lookup_state(m->pinctrl, PINCTRL_STATE_DEFAULT);
	if (IS_ERR(m->pins_idle))
		return dev_err_probe(dev, PTR_ERR(m->pins_idle),
				     "default state\n");

	INIT_DELAYED_WORK(&m->caf_work, m10mo_caf_work);

	{
		u32 rotation = 0, orientation = 1;

		of_property_read_u32(client->dev.of_node, "rotation", &rotation);
		of_property_read_u32(client->dev.of_node, "orientation",
				     &orientation);
		v4l2_ctrl_handler_init(&m->ctrl_handler, 2);
		v4l2_ctrl_new_std(&m->ctrl_handler, &m10mo_ctrl_ops,
				  V4L2_CID_CAMERA_SENSOR_ROTATION,
				  0, 360, 90, rotation);
		v4l2_ctrl_new_std_menu(&m->ctrl_handler, &m10mo_ctrl_ops,
				       V4L2_CID_CAMERA_ORIENTATION,
				       V4L2_CAMERA_ORIENTATION_BACK, 0,
				       orientation ? V4L2_CAMERA_ORIENTATION_BACK
						   : V4L2_CAMERA_ORIENTATION_FRONT);
		if (m->ctrl_handler.error)
			return m->ctrl_handler.error;
		m->sd.ctrl_handler = &m->ctrl_handler;
	}

	v4l2_i2c_subdev_init(&m->sd, client, &m10mo_ops);
	m->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
		       V4L2_SUBDEV_FL_HAS_EVENTS;
	m->sd.internal_ops = &m10mo_internal_ops;
	snprintf(m->sd.name, sizeof(m->sd.name), "m10mo %s",
		 of_node_full_name(client->dev.of_node));

	m->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	m->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&m->sd.entity, 1, &m->pad);
	if (ret)
		return ret;

	ret = v4l2_async_register_subdev_sensor(&m->sd);
	if (ret)
		return dev_err_probe(dev, ret, "async register\n");

	return 0;
}

static void m10mo_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct m10mo *m = to_m10mo(sd);

	v4l2_async_unregister_subdev(sd);
	cancel_delayed_work_sync(&m->caf_work);
	v4l2_ctrl_handler_free(&m->ctrl_handler);
}

static const struct of_device_id m10mo_of_match[] = {
	{ .compatible = "fujitsu,m10mo" },
	{ }
};
MODULE_DEVICE_TABLE(of, m10mo_of_match);

static struct i2c_driver m10mo_i2c_driver = {
	.driver = {
		.name = "m10mo",
		.of_match_table = m10mo_of_match,
	},
	.probe = m10mo_probe,
	.remove = m10mo_remove,
};
module_i2c_driver(m10mo_i2c_driver);

MODULE_DESCRIPTION("Fujitsu M10MO ISP driver (Samsung Galaxy S4 rear camera)");
MODULE_LICENSE("GPL");
