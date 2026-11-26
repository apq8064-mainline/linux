// SPDX-License-Identifier: GPL-2.0-only
/* APQ8064 GFX3D rail switch, predating GDSC. */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>
#include <linux/reset.h>

#define GFX3D_GFS_CTL	0x0188
#define GFX3D_ENABLE	BIT(8)
#define GFX3D_CLAMP	BIT(5)

struct apq8064_gfx3d_pd {
	struct generic_pm_domain genpd;
	struct device *dev;
	struct regmap *mmcc;
	struct clk_bulk_data clocks[3];
	struct reset_control *resets;
	bool registered;
};

static struct apq8064_gfx3d_pd *to_gfx3d_pd(struct generic_pm_domain *genpd)
{
	return container_of(genpd, struct apq8064_gfx3d_pd, genpd);
}

static int gfx3d_power_on(struct generic_pm_domain *genpd)
{
	struct apq8064_gfx3d_pd *pd = to_gfx3d_pd(genpd);
	unsigned int value;
	int ret;

	ret = clk_bulk_enable(ARRAY_SIZE(pd->clocks), pd->clocks);
	if (ret)
		return ret;
	ret = regmap_set_bits(pd->mmcc, GFX3D_GFS_CTL, GFX3D_ENABLE);
	if (ret)
		goto disable_clocks;
	/* Flush the rail write before allowing its settling time. */
	ret = regmap_read(pd->mmcc, GFX3D_GFS_CTL, &value);
	if (ret)
		goto disable_clocks;
	udelay(1);
	ret = reset_control_assert(pd->resets);
	if (ret)
		goto disable_clocks;
	udelay(10);
	ret = regmap_clear_bits(pd->mmcc, GFX3D_GFS_CTL, GFX3D_CLAMP);
	if (ret)
		goto disable_clocks;
	ret = reset_control_deassert(pd->resets);
	if (ret)
		goto disable_clocks;
	udelay(30);

disable_clocks:
	clk_bulk_disable(ARRAY_SIZE(pd->clocks), pd->clocks);
	return ret;
}

static int gfx3d_power_off(struct generic_pm_domain *genpd)
{
	struct apq8064_gfx3d_pd *pd = to_gfx3d_pd(genpd);
	int ret;

	ret = clk_bulk_enable(ARRAY_SIZE(pd->clocks), pd->clocks);
	if (ret)
		return ret;
	ret = reset_control_assert(pd->resets);
	if (ret)
		goto disable_clocks;
	udelay(10);
	ret = regmap_set_bits(pd->mmcc, GFX3D_GFS_CTL, GFX3D_CLAMP);
	if (ret)
		goto restore;
	ret = regmap_clear_bits(pd->mmcc, GFX3D_GFS_CTL, GFX3D_ENABLE);
	if (ret)
		goto restore;
	ret = reset_control_deassert(pd->resets);
	if (!ret)
		goto disable_clocks;
restore:
	/* A rejected power-off must leave the domain available to consumers. */
	if (gfx3d_power_on(genpd))
		dev_err(pd->dev, "Failed to recover from power-off error\n");
disable_clocks:
	clk_bulk_disable(ARRAY_SIZE(pd->clocks), pd->clocks);
	return ret;
}

static void gfx3d_unprepare_clocks(void *data)
{
	struct apq8064_gfx3d_pd *pd = data;

	clk_bulk_unprepare(ARRAY_SIZE(pd->clocks), pd->clocks);
}

static void gfx3d_put_supplier(void *data)
{
	put_device(data);
}

static void gfx3d_remove(void *data)
{
	struct apq8064_gfx3d_pd *pd = data;

	if (pd->registered)
		of_genpd_del_provider(pd->dev->of_node);
	pm_genpd_remove(&pd->genpd);
}

static int gfx3d_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct platform_device *mmcc;
	struct apq8064_gfx3d_pd *pd;
	struct device_node *np;
	unsigned int value;
	int ret;

	pd = devm_kzalloc(dev, sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;
	pd->dev = dev;
	np = of_parse_phandle(dev->of_node, "qcom,mmcc", 0);
	if (!np)
		return -EINVAL;
	mmcc = of_find_device_by_node(np);
	of_node_put(np);
	if (!mmcc)
		return -EPROBE_DEFER;
	ret = devm_add_action_or_reset(dev, gfx3d_put_supplier, &mmcc->dev);
	if (ret)
		return ret;
	if (!device_link_add(dev, &mmcc->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		return -ENOMEM;
	pd->mmcc = dev_get_regmap(&mmcc->dev, NULL);
	if (!pd->mmcc)
		return -EPROBE_DEFER;

	pd->clocks[0].id = "core";
	pd->clocks[1].id = "iface";
	pd->clocks[2].id = "mem";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(pd->clocks), pd->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot get domain clocks\n");
	/* System-sleep transitions may run in noirq; prepare clocks at probe. */
	ret = clk_bulk_prepare(ARRAY_SIZE(pd->clocks), pd->clocks);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, gfx3d_unprepare_clocks, pd);
	if (ret)
		return ret;
	pd->resets = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(pd->resets))
		return dev_err_probe(dev, PTR_ERR(pd->resets), "Cannot get resets\n");
	ret = regmap_read(pd->mmcc, GFX3D_GFS_CTL, &value);
	if (ret)
		return ret;

	pd->genpd.name = "apq8064-gfx3d";
	pd->genpd.power_on = gfx3d_power_on;
	pd->genpd.power_off = gfx3d_power_off;
	ret = pm_genpd_init(&pd->genpd, NULL,
		(value & (GFX3D_ENABLE | GFX3D_CLAMP)) != GFX3D_ENABLE);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, gfx3d_remove, pd);
	if (ret)
		return ret;
	ret = of_genpd_add_provider_simple(dev->of_node, &pd->genpd);
	if (ret)
		return ret;
	pd->registered = true;
	return 0;
}

static const struct of_device_id gfx3d_of_match[] = {
	{ .compatible = "qcom,apq8064-gfx3d-pd" },
	{ }
};

static struct platform_driver gfx3d_driver = {
	.probe = gfx3d_probe,
	.driver = {
		.name = "apq8064-gfx3d-pd",
		.of_match_table = gfx3d_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(gfx3d_driver);

MODULE_DESCRIPTION("Qualcomm APQ8064 GFX3D power domain");
MODULE_LICENSE("GPL");
