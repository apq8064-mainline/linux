// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2010, Code Aurora Forum. All rights reserved. */

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/usb/chipidea.h>
#include <linux/clk.h>
#include <linux/reset.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/io.h>
#include <linux/reset-controller.h>
#include <linux/extcon.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/ulpi/driver.h>
#include <linux/ulpi/regs.h>

#include "ci.h"

#define HS_PHY_AHB_MODE			0x0098

#define HS_PHY_GENCONFIG		0x009c
#define HS_PHY_TXFIFO_IDLE_FORCE_DIS	BIT(4)

#define HS_PHY_GENCONFIG_2		0x00a0
#define HS_PHY_SESS_VLD_CTRL_EN		BIT(7)
#define HS_PHY_ULPI_TX_PKT_EN_CLR_FIX	BIT(19)

#define HSPHY_SESS_VLD_CTRL		BIT(25)

/* Vendor base starts at 0x200 beyond CI base */
#define HS_PHY_CTRL			0x0040
#define HS_PHY_SEC_CTRL			0x0078
#define HS_PHY_DIG_CLAMP_N		BIT(16)
#define HS_PHY_POR_ASSERT		BIT(0)

/* Synopsys 28 nm PHY charger-detection registers. */
#define ULPI_CHG_CTRL_SET		0x85
#define ULPI_CHG_CTRL_CLR		0x86
#define ULPI_CHG_STATUS			0x87
#define ULPI_CHG_VDAT_DET		BIT(0)
#define ULPI_CHG_DCD_DET			BIT(1)
#define ULPI_CHG_PRIMARY_EN		(BIT(0) | BIT(1))
#define ULPI_CHG_SECONDARY_EN		(BIT(0) | BIT(1) | BIT(3))
#define ULPI_CHG_DCD_EN			BIT(4)
#define ULPI_CHG_CTRL_MASK		GENMASK(5, 0)

struct ci_hdrc_msm {
	struct platform_device *ci;
	struct clk *core_clk;
	struct clk *iface_clk;
	struct clk *fs_clk;
	struct ci_hdrc_platform_data pdata;
	struct reset_controller_dev rcdev;
	bool secondary_phy;
	bool hsic;
	bool charger_detect;
	void __iomem *base;
	struct power_supply *usb_supply;
	spinlock_t supply_lock;
	enum power_supply_usb_type usb_type;
	unsigned int usb_current;
	unsigned int usb_draw;
	bool usb_online;
};

static void ci_hdrc_msm_set_supply(struct ci_hdrc_msm *msm,
				 bool online, enum power_supply_usb_type type)
{
	unsigned long flags;

	if (!msm->usb_supply)
		return;
	spin_lock_irqsave(&msm->supply_lock, flags);
	msm->usb_online = online;
	msm->usb_type = online ? type : POWER_SUPPLY_USB_TYPE_UNKNOWN;
	if (!online)
		msm->usb_current = 0;
	else if (type == POWER_SUPPLY_USB_TYPE_CDP || type == POWER_SUPPLY_USB_TYPE_DCP)
		msm->usb_current = 1500000;
	else
		msm->usb_current = min(msm->usb_draw,
			type == POWER_SUPPLY_USB_TYPE_SDP ? 500000U : 100000U);
	spin_unlock_irqrestore(&msm->supply_lock, flags);
	power_supply_changed(msm->usb_supply);
}

static int ci_hdrc_msm_usb_get_property(struct power_supply *psy,
				      enum power_supply_property prop,
				      union power_supply_propval *val)
{
	struct ci_hdrc_msm *msm = power_supply_get_drvdata(psy);
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&msm->supply_lock, flags);
	switch (prop) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = msm->usb_online;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = msm->usb_type;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = msm->usb_current;
		break;
	default:
		ret = -EINVAL;
	}
	spin_unlock_irqrestore(&msm->supply_lock, flags);
	return ret;
}

static enum power_supply_property ci_hdrc_msm_usb_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static const struct power_supply_desc ci_hdrc_msm_usb_desc = {
	.name = "msm-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP),
	.properties = ci_hdrc_msm_usb_properties,
	.num_properties = ARRAY_SIZE(ci_hdrc_msm_usb_properties),
	.get_property = ci_hdrc_msm_usb_get_property,
};

static int ci_hdrc_msm_init_supply(struct device *dev, struct ci_hdrc_msm *msm)
{
	struct power_supply_config cfg = { .drv_data = msm };
	struct power_supply_desc *desc;
	struct device_node *connector;
	int ret = 0;

	if (!msm->charger_detect)
		return 0;
	connector = of_get_child_by_name(dev->of_node, "connector");
	if (!connector)
		return 0;
	desc = devm_kmemdup(dev, &ci_hdrc_msm_usb_desc, sizeof(*desc), GFP_KERNEL);
	if (!desc) {
		ret = -ENOMEM;
		goto out;
	}
	desc->name = devm_kasprintf(dev, GFP_KERNEL, "%s-usb", dev_name(dev));
	if (!desc->name) {
		ret = -ENOMEM;
		goto out;
	}
	cfg.fwnode = of_fwnode_handle(connector);
	msm->usb_supply = devm_power_supply_register(dev, desc, &cfg);
	if (IS_ERR(msm->usb_supply))
		ret = PTR_ERR(msm->usb_supply);
out:
	of_node_put(connector);
	return ret;
}

/* The gadget calls this from atomic context, including USB suspend. */
static int ci_hdrc_msm_vbus_draw(struct ci_hdrc *ci, unsigned int ma)
{
	struct ci_hdrc_msm *msm = dev_get_drvdata(ci->dev->parent);
	unsigned long flags;

	if (!msm->usb_supply)
		return -EOPNOTSUPP;
	spin_lock_irqsave(&msm->supply_lock, flags);
	msm->usb_draw = min(ma, 500U) * 1000;
	/* A configured USB host also establishes an SDP-safe current budget. */
	if (msm->usb_online && msm->usb_type == POWER_SUPPLY_USB_TYPE_UNKNOWN && ma > 100)
		msm->usb_type = POWER_SUPPLY_USB_TYPE_SDP;
	if (msm->usb_online && msm->usb_type == POWER_SUPPLY_USB_TYPE_SDP)
		msm->usb_current = msm->usb_draw;
	else if (msm->usb_online && msm->usb_type == POWER_SUPPLY_USB_TYPE_UNKNOWN)
		msm->usb_current = min(msm->usb_draw, 100000U);
	spin_unlock_irqrestore(&msm->supply_lock, flags);
	power_supply_changed(msm->usb_supply);
	return 0;
}

static bool ci_hdrc_msm_vbus_present(struct ci_hdrc *ci)
{
	struct extcon_dev *edev = ci->platdata->vbus_extcon.edev;

	if (!IS_ERR_OR_NULL(edev))
		return extcon_get_state(edev, EXTCON_USB) > 0;
	return ci->vbus_active;
}

/* Called with the PHY powered and the gadget pull-up still disabled. */
static int ci_hdrc_msm_detect_charger(struct ci_hdrc *ci)
{
	struct ci_hdrc_msm *msm = dev_get_drvdata(ci->dev->parent);
	enum power_supply_usb_type type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	struct ulpi *ulpi = ci->ulpi;
	int ctrl, otg, val, ret, restore;
	unsigned int i;

	if (!msm->usb_supply || !ulpi || ci->role != CI_ROLE_GADGET ||
	    !ci_hdrc_msm_vbus_present(ci))
		return 0;

	ctrl = ulpi_read(ulpi, ULPI_FUNC_CTRL);
	if (ctrl < 0)
		return ctrl;
	otg = ulpi_read(ulpi, ULPI_OTG_CTRL);
	if (otg < 0)
		return otg;
	ret = ulpi_write(ulpi, ULPI_FUNC_CTRL,
			(ctrl & ~ULPI_FUNC_CTRL_OPMODE_MASK) | ULPI_FUNC_CTRL_OPMODE_NONDRIVING);
	if (ret)
		return ret;
	ret = ulpi_write(ulpi, ULPI_CLR(ULPI_OTG_CTRL),
			 ULPI_OTG_CTRL_DP_PULLDOWN | ULPI_OTG_CTRL_DM_PULLDOWN);
	if (ret)
		goto out;
	ret = ulpi_write(ulpi, ULPI_CHG_CTRL_CLR, ULPI_CHG_CTRL_MASK);
	if (ret)
		goto out;
	usleep_range(100, 150);
	ret = ulpi_write(ulpi, ULPI_CHG_CTRL_SET, ULPI_CHG_DCD_EN);
	if (ret)
		goto out;
	for (i = 0; i < 15; i++) {
		msleep(50);
		if (!ci_hdrc_msm_vbus_present(ci)) {
			ret = -ENODEV;
			goto out;
		}
		val = ulpi_read(ulpi, ULPI_CHG_STATUS);
		if (val < 0) {
			ret = val;
			goto out;
		}
		if (val & ULPI_CHG_DCD_DET)
			break;
	}
	ret = ulpi_write(ulpi, ULPI_CHG_CTRL_CLR, ULPI_CHG_DCD_EN);
	if (ret)
		goto out;
	ret = ulpi_write(ulpi, ULPI_CHG_CTRL_SET, ULPI_CHG_PRIMARY_EN);
	if (ret)
		goto out;
	msleep(50);
	val = ulpi_read(ulpi, ULPI_CHG_STATUS);
	if (val < 0) {
		ret = val;
		goto out;
	}
	/* Leave non-BC1.2 sources at the conservative unknown-port limit. */
	ret = ulpi_read(ulpi, ULPI_DEBUG);
	if (ret < 0)
		goto out;
	if (ret & (ULPI_DEBUG_LINESTATE0 | ULPI_DEBUG_LINESTATE1)) {
		ret = 0;
		goto out;
	}
	if (!(val & ULPI_CHG_VDAT_DET)) {
		type = POWER_SUPPLY_USB_TYPE_SDP;
		ret = 0;
		goto out;
	}
	ret = ulpi_write(ulpi, ULPI_CHG_CTRL_CLR, ULPI_CHG_PRIMARY_EN);
	if (ret)
		goto out;
	msleep(20);
	ret = ulpi_write(ulpi, ULPI_CHG_CTRL_SET, ULPI_CHG_SECONDARY_EN);
	if (ret)
		goto out;
	msleep(50);
	val = ulpi_read(ulpi, ULPI_CHG_STATUS);
	if (val < 0) {
		ret = val;
		goto out;
	}
	type = val & ULPI_CHG_VDAT_DET ? POWER_SUPPLY_USB_TYPE_DCP :
					     POWER_SUPPLY_USB_TYPE_CDP;
out:
	restore = ulpi_write(ulpi, ULPI_CHG_CTRL_CLR, ULPI_CHG_CTRL_MASK);
	if (!ret)
		ret = restore;
	/* Let the detection voltage discharge before normal USB signalling. */
	usleep_range(20000, 22000);
	restore = ulpi_write(ulpi, ULPI_OTG_CTRL, otg);
	if (!ret)
		ret = restore;
	restore = ulpi_write(ulpi, ULPI_FUNC_CTRL, ctrl);
	if (!ret)
		ret = restore;
	if (ret)
		type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	ci_hdrc_msm_set_supply(msm, ci_hdrc_msm_vbus_present(ci), type);
	dev_info(ci->dev->parent, "USB charger: %s\n",
		 type == POWER_SUPPLY_USB_TYPE_SDP ? "SDP" :
		 type == POWER_SUPPLY_USB_TYPE_CDP ? "CDP" :
		 type == POWER_SUPPLY_USB_TYPE_DCP ? "DCP" : "unknown");
	return ret;
}

static int
ci_hdrc_msm_por_reset(struct reset_controller_dev *r, unsigned long id)
{
	struct ci_hdrc_msm *ci_msm = container_of(r, struct ci_hdrc_msm, rcdev);
	void __iomem *addr = ci_msm->base;
	u32 val;

	if (id)
		addr += HS_PHY_SEC_CTRL;
	else
		addr += HS_PHY_CTRL;

	val = readl_relaxed(addr);
	val |= HS_PHY_POR_ASSERT;
	writel(val, addr);
	/*
	 * wait for minimum 10 microseconds as suggested by manual.
	 * Use a slightly larger value since the exact value didn't
	 * work 100% of the time.
	 */
	udelay(12);
	val &= ~HS_PHY_POR_ASSERT;
	writel(val, addr);

	return 0;
}

static const struct reset_control_ops ci_hdrc_msm_reset_ops = {
	.reset = ci_hdrc_msm_por_reset,
};

static int ci_hdrc_msm_notify_event(struct ci_hdrc *ci, unsigned event)
{
	struct device *dev = ci->dev->parent;
	struct ci_hdrc_msm *msm_ci = dev_get_drvdata(dev);
	int ret;

	switch (event) {
	case CI_HDRC_CONTROLLER_RESET_EVENT:
		dev_dbg(dev, "CI_HDRC_CONTROLLER_RESET_EVENT received\n");

		hw_phymode_configure(ci);
		if (msm_ci->secondary_phy) {
			u32 val = readl_relaxed(msm_ci->base + HS_PHY_SEC_CTRL);
			val |= HS_PHY_DIG_CLAMP_N;
			writel_relaxed(val, msm_ci->base + HS_PHY_SEC_CTRL);
		}

		ret = phy_init(ci->phy);
		if (ret)
			return ret;

		ret = phy_power_on(ci->phy);
		if (ret) {
			phy_exit(ci->phy);
			return ret;
		}

		ret = ci_hdrc_msm_detect_charger(ci);
		if (ret)
			dev_warn(dev, "USB charger detection failed: %d\n", ret);

		/* use AHB transactor, allow posted data writes */
		hw_write_id_reg(ci, HS_PHY_AHB_MODE, 0xffffffff, 0x8);

		/* workaround for rx buffer collision issue */
		hw_write_id_reg(ci, HS_PHY_GENCONFIG,
				HS_PHY_TXFIFO_IDLE_FORCE_DIS, 0);

		if (!msm_ci->hsic)
			hw_write_id_reg(ci, HS_PHY_GENCONFIG_2,
					HS_PHY_ULPI_TX_PKT_EN_CLR_FIX, 0);

		if (!IS_ERR(ci->platdata->vbus_extcon.edev) || ci->role_switch) {
			hw_write_id_reg(ci, HS_PHY_GENCONFIG_2,
					HS_PHY_SESS_VLD_CTRL_EN,
					HS_PHY_SESS_VLD_CTRL_EN);
			hw_write(ci, OP_USBCMD, HSPHY_SESS_VLD_CTRL,
				 HSPHY_SESS_VLD_CTRL);

		}
		break;
	case CI_HDRC_CONTROLLER_STOPPED_EVENT:
		dev_dbg(dev, "CI_HDRC_CONTROLLER_STOPPED_EVENT received\n");
		ci_hdrc_msm_set_supply(msm_ci, ci_hdrc_msm_vbus_present(ci),
				       POWER_SUPPLY_USB_TYPE_UNKNOWN);
		phy_power_off(ci->phy);
		phy_exit(ci->phy);
		break;
	case CI_HDRC_CONTROLLER_VBUS_EVENT:
		if (msm_ci->usb_supply) {
			unsigned long flags;

			spin_lock_irqsave(&msm_ci->supply_lock, flags);
			msm_ci->usb_draw = 100000;
			spin_unlock_irqrestore(&msm_ci->supply_lock, flags);
			ci_hdrc_msm_set_supply(msm_ci, ci->vbus_active,
					       POWER_SUPPLY_USB_TYPE_UNKNOWN);
		}
		break;
	default:
		dev_dbg(dev, "unknown ci_hdrc event\n");
		break;
	}

	return 0;
}

static int ci_hdrc_msm_mux_phy(struct ci_hdrc_msm *ci,
			       struct platform_device *pdev)
{
	struct regmap *regmap;
	struct device *dev = &pdev->dev;
	struct of_phandle_args args;
	u32 val;
	int ret;

	ret = of_parse_phandle_with_fixed_args(dev->of_node, "phy-select", 2, 0,
					       &args);
	if (ret)
		return 0;

	regmap = syscon_node_to_regmap(args.np);
	of_node_put(args.np);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	ret = regmap_write(regmap, args.args[0], args.args[1]);
	if (ret)
		return ret;

	ci->secondary_phy = !!args.args[1];
	if (ci->secondary_phy) {
		val = readl_relaxed(ci->base + HS_PHY_SEC_CTRL);
		val |= HS_PHY_DIG_CLAMP_N;
		writel_relaxed(val, ci->base + HS_PHY_SEC_CTRL);
	}

	return 0;
}

static int ci_hdrc_msm_probe(struct platform_device *pdev)
{
	struct ci_hdrc_msm *ci;
	struct platform_device *plat_ci;
	struct clk *clk;
	struct reset_control *reset;
	int ret;
	struct device_node *ulpi_node, *phy_node;

	dev_dbg(&pdev->dev, "ci_hdrc_msm_probe\n");

	ci = devm_kzalloc(&pdev->dev, sizeof(*ci), GFP_KERNEL);
	if (!ci)
		return -ENOMEM;
	platform_set_drvdata(pdev, ci);

	ci->pdata.name = "ci_hdrc_msm";
	ci->pdata.capoffset = DEF_CAPOFFSET;
	ci->pdata.flags	= CI_HDRC_REGS_SHARED | CI_HDRC_DISABLE_STREAMING |
			  CI_HDRC_OVERRIDE_AHB_BURST |
			  CI_HDRC_OVERRIDE_PHY_CONTROL |
			  CI_HDRC_HAS_SHORT_PKT_LIMIT;
	ci->pdata.notify_event = ci_hdrc_msm_notify_event;
	spin_lock_init(&ci->supply_lock);
	ci->usb_draw = 100000;

	reset = devm_reset_control_get(&pdev->dev, "core");
	if (IS_ERR(reset))
		return PTR_ERR(reset);

	ci->core_clk = clk = devm_clk_get(&pdev->dev, "core");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ci->iface_clk = clk = devm_clk_get(&pdev->dev, "iface");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ci->fs_clk = clk = devm_clk_get_optional(&pdev->dev, "fs");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ci->base = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(ci->base))
		return PTR_ERR(ci->base);

	ci->rcdev.owner = THIS_MODULE;
	ci->rcdev.ops = &ci_hdrc_msm_reset_ops;
	ci->rcdev.of_node = pdev->dev.of_node;
	ci->rcdev.nr_resets = 2;
	ret = devm_reset_controller_register(&pdev->dev, &ci->rcdev);
	if (ret)
		return ret;

	ret = clk_prepare_enable(ci->fs_clk);
	if (ret)
		return ret;

	reset_control_assert(reset);
	usleep_range(10000, 12000);
	reset_control_deassert(reset);

	clk_disable_unprepare(ci->fs_clk);

	ret = clk_prepare_enable(ci->core_clk);
	if (ret)
		return ret;

	ret = clk_prepare_enable(ci->iface_clk);
	if (ret)
		goto err_iface;

	ret = ci_hdrc_msm_mux_phy(ci, pdev);
	if (ret)
		goto err_mux;

	ulpi_node = of_get_child_by_name(pdev->dev.of_node, "ulpi");
	if (ulpi_node) {
		phy_node = of_get_next_available_child(ulpi_node, NULL);
		ci->hsic = of_device_is_compatible(phy_node, "qcom,usb-hsic-phy");
		ci->charger_detect = of_device_is_compatible(phy_node,
						"qcom,usb-hs-phy-apq8064");
		of_node_put(phy_node);
	}
	of_node_put(ulpi_node);

	ret = ci_hdrc_msm_init_supply(&pdev->dev, ci);
	if (ret)
		goto err_mux;
	if (ci->usb_supply)
		ci->pdata.vbus_draw = ci_hdrc_msm_vbus_draw;

	plat_ci = ci_hdrc_add_device(&pdev->dev, pdev->resource,
				     pdev->num_resources, &ci->pdata);
	if (IS_ERR(plat_ci)) {
		ret = PTR_ERR(plat_ci);
		if (ret != -EPROBE_DEFER)
			dev_err(&pdev->dev, "ci_hdrc_add_device failed!\n");
		goto err_mux;
	}

	ci->ci = plat_ci;

	pm_runtime_set_active(&pdev->dev);
	pm_runtime_no_callbacks(&pdev->dev);
	pm_runtime_enable(&pdev->dev);

	return 0;

err_mux:
	clk_disable_unprepare(ci->iface_clk);
err_iface:
	clk_disable_unprepare(ci->core_clk);
	return ret;
}

static void ci_hdrc_msm_remove(struct platform_device *pdev)
{
	struct ci_hdrc_msm *ci = platform_get_drvdata(pdev);

	pm_runtime_disable(&pdev->dev);
	ci_hdrc_remove_device(ci->ci);
	clk_disable_unprepare(ci->iface_clk);
	clk_disable_unprepare(ci->core_clk);
}

static const struct of_device_id msm_ci_dt_match[] = {
	{ .compatible = "qcom,ci-hdrc", },
	{ }
};
MODULE_DEVICE_TABLE(of, msm_ci_dt_match);

static struct platform_driver ci_hdrc_msm_driver = {
	.probe = ci_hdrc_msm_probe,
	.remove = ci_hdrc_msm_remove,
	.driver = {
		.name = "msm_hsusb",
		.of_match_table = msm_ci_dt_match,
	},
};

module_platform_driver(ci_hdrc_msm_driver);

MODULE_ALIAS("platform:msm_hsusb");
MODULE_ALIAS("platform:ci13xxx_msm");
MODULE_DESCRIPTION("ChipIdea Highspeed Dual Role Controller");
MODULE_LICENSE("GPL v2");
