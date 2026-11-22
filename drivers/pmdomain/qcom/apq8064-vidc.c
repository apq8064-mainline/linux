// SPDX-License-Identifier: GPL-2.0-only
/* APQ8064 VED footswitch: register-mailbox VIDC, predating GDSC. */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/mfd/qcom_rpm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/slab.h>

#include <dt-bindings/mfd/qcom-rpm.h>

#define MMCC_VCODEC_CC		0x00f8
#define MMCC_VCODEC_RETAIN	BIT(31)
#define MMCC_VED_GFS_CTL		0x0194
#define VED_CLAMP		BIT(5)
#define VED_ENABLE		BIT(8)
#define VED_RETENTION		BIT(9)
#define VED_DELAY		GENMASK(4, 0)
#define VED_MASK		(VED_CLAMP | VED_ENABLE | VED_RETENTION | VED_DELAY)
/* APQ8064 MMSS fabric master ports: VIDEO_DEC = 10, VIDEO_ENC = 12. */
#define VIDC_FABRIC_PORTS	(BIT(10) | BIT(12))

struct apq8064_vidc_pd {
	struct generic_pm_domain genpd;
	struct device *dev;
	struct regmap *mmcc;
	struct qcom_rpm *rpm;
	struct clk_bulk_data clocks[6];
	struct reset_control_bulk_data resets[3];
	unsigned int saved_gfs;
	unsigned int saved_retain;
	bool registered;
};

static struct apq8064_vidc_pd *to_vidc_pd(struct generic_pm_domain *genpd)
{
	return container_of(genpd, struct apq8064_vidc_pd, genpd);
}

static void vidc_pd_put_supplier(void *data)
{
	put_device(data);
}

static struct device *vidc_pd_get_supplier(struct device *dev, const char *name)
{
	struct platform_device *pdev;
	struct device_node *np;
	int ret;

	np = of_parse_phandle(dev->of_node, name, 0);
	if (!np)
		return ERR_PTR(-EINVAL);
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	ret = devm_add_action_or_reset(dev, vidc_pd_put_supplier, &pdev->dev);
	if (ret)
		return ERR_PTR(ret);
	if (!device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		return ERR_PTR(-ENOMEM);

	return &pdev->dev;
}

static int vidc_pd_fabric_halt(struct apq8064_vidc_pd *pd, bool halt)
{
	u32 request[] = { halt ? VIDC_FABRIC_PORTS : 0, VIDC_FABRIC_PORTS };

	return qcom_rpm_write(pd->rpm, QCOM_RPM_ACTIVE_STATE,
			      QCOM_RPM_MM_FABRIC_HALT, request,
			      ARRAY_SIZE(request));
}

static int vidc_pd_release(struct apq8064_vidc_pd *pd)
{
	bool halted;
	int ret = 0, err;

	err = reset_control_bulk_assert(ARRAY_SIZE(pd->resets), pd->resets);
	if (err) {
		dev_err(pd->dev, "Cannot assert codec resets: %d\n", err);
		ret = err;
	}
	udelay(1);
	err = vidc_pd_fabric_halt(pd, true);
	halted = !err;
	if (err) {
		dev_err(pd->dev, "Cannot halt MMSS codec ports: %d\n", err);
		if (!ret)
			ret = err;
	}
	/*
	 * Only collapse a rail that was off before power-on, and only after
	 * RPM acknowledges the halt. Otherwise leave it powered and reset.
	 */
	if (halted && !(pd->saved_gfs & VED_ENABLE)) {
		err = regmap_set_bits(pd->mmcc, MMCC_VED_GFS_CTL, VED_CLAMP);
		if (err) {
			halted = false;
			if (!ret)
				ret = err;
		}
	}
	err = regmap_update_bits(pd->mmcc, MMCC_VCODEC_CC,
				 MMCC_VCODEC_RETAIN, pd->saved_retain & MMCC_VCODEC_RETAIN);
	if (err && !ret)
		ret = err;
	clk_bulk_disable_unprepare(ARRAY_SIZE(pd->clocks), pd->clocks);
	if (halted) {
		err = regmap_update_bits(pd->mmcc, MMCC_VED_GFS_CTL,
					 VED_MASK, pd->saved_gfs & VED_MASK);
		if (err && !ret)
			ret = err;
	}
	clk_rate_exclusive_put(pd->clocks[5].clk);
	return ret;
}

static int vidc_pd_enable(struct apq8064_vidc_pd *pd)
{
	unsigned long rate = clk_get_rate(pd->clocks[5].clk);
	int ret;

	ret = regmap_read(pd->mmcc, MMCC_VED_GFS_CTL, &pd->saved_gfs);
	if (ret)
		return ret;
	ret = regmap_read(pd->mmcc, MMCC_VCODEC_CC, &pd->saved_retain);
	if (ret)
		return ret;
	if (!rate) {
		ret = clk_set_rate(pd->clocks[5].clk, 48000000);
		if (ret)
			return ret;
	}
	/*
	 * Changing the core rate while the codec is powered locked up the
	 * firmware startup. Keep the rate stable from before the clocks are
	 * enabled until they are gated again.
	 */
	ret = clk_rate_exclusive_get(pd->clocks[5].clk);
	if (ret)
		return ret;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(pd->clocks), pd->clocks);
	if (ret)
		goto put_rate;
	ret = vidc_pd_fabric_halt(pd, false);
	if (ret)
		goto disable_clocks;
	ret = reset_control_bulk_assert(ARRAY_SIZE(pd->resets), pd->resets);
	if (ret)
		goto power_off;
	udelay(1);
	ret = regmap_update_bits(pd->mmcc, MMCC_VED_GFS_CTL, VED_MASK,
				 VED_DELAY | VED_ENABLE | VED_CLAMP);
	if (ret)
		goto power_off;
	udelay(1);
	ret = regmap_clear_bits(pd->mmcc, MMCC_VED_GFS_CTL, VED_CLAMP);
	if (ret)
		goto power_off;
	/*
	 * genpd can power the domain before the consumer probes. Keep the
	 * codec in reset until the start callback.
	 */
	return 0;

power_off:
	vidc_pd_release(pd);
	return ret;

disable_clocks:
	clk_bulk_disable_unprepare(ARRAY_SIZE(pd->clocks), pd->clocks);
put_rate:
	clk_rate_exclusive_put(pd->clocks[5].clk);
	return ret;
}

static int vidc_pd_power_on(struct generic_pm_domain *genpd)
{
	struct apq8064_vidc_pd *pd = to_vidc_pd(genpd);
	int ret;

	ret = vidc_pd_enable(pd);
	if (ret)
		dev_err(pd->dev, "Power on failed: %d\n", ret);
	return ret;
}

static int vidc_pd_power_off(struct generic_pm_domain *genpd)
{
	struct apq8064_vidc_pd *pd = to_vidc_pd(genpd);
	int ret;

	/*
	 * The codec pins power in prepare, while RPM acknowledgments can
	 * still arrive. Keep it on through noirq; RPM writes need their IRQ.
	 */
	if (genpd->prepared_count)
		return -EBUSY;
	ret = vidc_pd_release(pd);
	if (ret)
		dev_err(pd->dev, "Power cleanup failed: %d\n", ret);
	/*
	 * Release always gates our clocks, so report the domain as off to
	 * genpd even if restoring the bootloader's rail state failed.
	 */
	return 0;
}

static int vidc_pd_start(struct device *dev)
{
	struct apq8064_vidc_pd *pd = to_vidc_pd(pd_to_genpd(dev->pm_domain));
	int ret;

	ret = reset_control_bulk_deassert(ARRAY_SIZE(pd->resets), pd->resets);
	if (!ret)
		ret = regmap_set_bits(pd->mmcc, MMCC_VCODEC_CC, MMCC_VCODEC_RETAIN);
	if (ret) {
		reset_control_bulk_assert(ARRAY_SIZE(pd->resets), pd->resets);
		dev_err(pd->dev, "Cannot release codec reset: %d\n", ret);
	}
	return ret;
}

static void vidc_pd_remove(void *data)
{
	struct apq8064_vidc_pd *pd = data;

	if (pd->registered)
		of_genpd_del_provider(pd->dev->of_node);
	pm_genpd_remove(&pd->genpd);
}

static int vidc_pd_probe(struct platform_device *pdev)
{
	static const char * const clock_names[] = {
		"smmu", "bus-b", "bus-a", "bus", "iface", "core",
	};
	static const char * const reset_names[] = { "bus", "iface", "core" };
	struct device *dev = &pdev->dev, *supplier;
	struct apq8064_vidc_pd *pd;
	unsigned int i;
	int ret;

	pd = devm_kzalloc(dev, sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;
	pd->dev = dev;
	for (i = 0; i < ARRAY_SIZE(clock_names); i++)
		pd->clocks[i].id = clock_names[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(pd->clocks), pd->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot get domain clocks\n");
	for (i = 0; i < ARRAY_SIZE(reset_names); i++)
		pd->resets[i].id = reset_names[i];
	ret = devm_reset_control_bulk_get_exclusive(dev, ARRAY_SIZE(pd->resets),
						    pd->resets);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot get domain resets\n");

	supplier = vidc_pd_get_supplier(dev, "qcom,mmcc");
	if (IS_ERR(supplier))
		return dev_err_probe(dev, PTR_ERR(supplier), "Cannot get MMCC\n");
	pd->mmcc = dev_get_regmap(supplier, NULL);
	if (!pd->mmcc)
		return -EPROBE_DEFER;
	supplier = vidc_pd_get_supplier(dev, "qcom,rpm");
	if (IS_ERR(supplier))
		return dev_err_probe(dev, PTR_ERR(supplier), "Cannot get RPM\n");
	pd->rpm = dev_get_drvdata(supplier);
	if (!pd->rpm)
		return -EPROBE_DEFER;

	pd->genpd.name = "apq8064-vidc";
	pd->genpd.power_on = vidc_pd_power_on;
	pd->genpd.power_off = vidc_pd_power_off;
	pd->genpd.dev_ops.start = vidc_pd_start;
	/*
	 * Logical off means we own no clocks; the bootloader's rail state is
	 * kept until the first power-on saves it for later restoration.
	 */
	ret = pm_genpd_init(&pd->genpd, NULL, true);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, vidc_pd_remove, pd);
	if (ret)
		return ret;
	ret = of_genpd_add_provider_simple(dev->of_node, &pd->genpd);
	if (ret)
		return ret;
	pd->registered = true;
	return 0;
}

static const struct of_device_id vidc_pd_of_match[] = {
	{ .compatible = "qcom,apq8064-vidc-pd" },
	{ }
};

static struct platform_driver vidc_pd_driver = {
	.probe = vidc_pd_probe,
	.driver = {
		.name = "apq8064-vidc-pd",
		.of_match_table = vidc_pd_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(vidc_pd_driver);

MODULE_DESCRIPTION("Qualcomm APQ8064 VIDC footswitch power domain");
MODULE_LICENSE("GPL");
