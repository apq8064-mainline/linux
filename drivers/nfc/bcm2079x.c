// SPDX-License-Identifier: GPL-2.0-only
/*
 * I2C driver for Broadcom BCM2079x NCI NFC controllers
 *
 * The I2C framing and power sequence come from the bcm2079x-i2c driver:
 * Copyright (C) 2012 Broadcom Corporation.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nfc.h>

#include <net/nfc/nci_core.h>

/* Every packet, in both directions, starts with its type */
#define BCM2079X_PKT_TYPE_NCI		0x10
#define BCM2079X_PKT_TYPE_LEN		1
#define BCM2079X_HDR_LEN		(BCM2079X_PKT_TYPE_LEN + NCI_CTRL_HDR_SIZE)

#define BCM2079X_POWER_OFF_MS		10
#define BCM2079X_BOOT_MS		300

#define BCM2079X_PROTOCOLS		(NFC_PROTO_JEWEL_MASK | \
					 NFC_PROTO_MIFARE_MASK | \
					 NFC_PROTO_FELICA_MASK | \
					 NFC_PROTO_ISO14443_MASK | \
					 NFC_PROTO_ISO14443_B_MASK | \
					 NFC_PROTO_NFC_DEP_MASK)

struct bcm2079x {
	struct i2c_client *client;
	struct nci_dev *ndev;
	struct gpio_desc *enable_gpio;
	/* A packet takes two reads, which no write may split */
	struct mutex lock;
};

static int bcm2079x_nci_open(struct nci_dev *ndev)
{
	struct bcm2079x *bcm = nci_get_drvdata(ndev);

	gpiod_set_value_cansleep(bcm->enable_gpio, 0);
	msleep(BCM2079X_POWER_OFF_MS);
	gpiod_set_value_cansleep(bcm->enable_gpio, 1);

	/*
	 * Give the controller time to boot, as Android does. Anything it sends
	 * meanwhile is read, and dropped by the NCI core.
	 */
	enable_irq(bcm->client->irq);
	msleep(BCM2079X_BOOT_MS);

	return 0;
}

static int bcm2079x_nci_close(struct nci_dev *ndev)
{
	struct bcm2079x *bcm = nci_get_drvdata(ndev);

	disable_irq(bcm->client->irq);
	gpiod_set_value_cansleep(bcm->enable_gpio, 0);

	return 0;
}

static int bcm2079x_nci_send(struct nci_dev *ndev, struct sk_buff *skb)
{
	struct bcm2079x *bcm = nci_get_drvdata(ndev);
	struct i2c_client *client = bcm->client;
	int ret;

	*(u8 *)skb_push(skb, BCM2079X_PKT_TYPE_LEN) = BCM2079X_PKT_TYPE_NCI;

	mutex_lock(&bcm->lock);
	ret = i2c_master_send(client, skb->data, skb->len);
	mutex_unlock(&bcm->lock);

	if (ret != skb->len) {
		dev_err(&client->dev, "failed to send %u bytes: %d\n",
			skb->len, ret);
		kfree_skb(skb);
		return ret < 0 ? ret : -EIO;
	}

	consume_skb(skb);

	return 0;
}

static const struct nci_ops bcm2079x_nci_ops = {
	.open = bcm2079x_nci_open,
	.close = bcm2079x_nci_close,
	.send = bcm2079x_nci_send,
};

static int bcm2079x_recv(struct i2c_client *client, void *buf, int len)
{
	int ret;

	ret = i2c_master_recv(client, buf, len);
	if (ret < 0)
		return ret;

	return ret == len ? 0 : -EIO;
}

static struct sk_buff *bcm2079x_read_packet(struct bcm2079x *bcm)
{
	struct i2c_client *client = bcm->client;
	u8 hdr[BCM2079X_HDR_LEN];
	struct sk_buff *skb;
	u8 plen;
	int ret;

	ret = bcm2079x_recv(client, hdr, sizeof(hdr));
	if (ret)
		return ERR_PTR(ret);

	if (hdr[0] != BCM2079X_PKT_TYPE_NCI) {
		dev_err_ratelimited(&client->dev, "unknown packet: %*ph\n",
				    (int)sizeof(hdr), hdr);
		return ERR_PTR(-EBADMSG);
	}

	/* The payload length is the last byte of the NCI header */
	plen = hdr[BCM2079X_HDR_LEN - 1];

	skb = nci_skb_alloc(bcm->ndev, NCI_CTRL_HDR_SIZE + plen, GFP_KERNEL);
	if (!skb)
		return ERR_PTR(-ENOMEM);

	skb_put_data(skb, hdr + BCM2079X_PKT_TYPE_LEN, NCI_CTRL_HDR_SIZE);

	if (plen) {
		ret = bcm2079x_recv(client, skb_put(skb, plen), plen);
		if (ret) {
			kfree_skb(skb);
			return ERR_PTR(ret);
		}
	}

	return skb;
}

static irqreturn_t bcm2079x_irq_thread(int irq, void *data)
{
	struct bcm2079x *bcm = data;
	struct sk_buff *skb;

	mutex_lock(&bcm->lock);
	skb = bcm2079x_read_packet(bcm);
	mutex_unlock(&bcm->lock);

	if (IS_ERR(skb)) {
		dev_err_ratelimited(&bcm->client->dev, "failed to read: %pe\n",
				    skb);
		return IRQ_HANDLED;
	}

	nci_recv_frame(bcm->ndev, skb);

	return IRQ_HANDLED;
}

static int bcm2079x_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct bcm2079x *bcm;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	bcm = devm_kzalloc(dev, sizeof(*bcm), GFP_KERNEL);
	if (!bcm)
		return -ENOMEM;

	bcm->client = client;
	i2c_set_clientdata(client, bcm);

	ret = devm_mutex_init(dev, &bcm->lock);
	if (ret)
		return ret;

	bcm->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(bcm->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(bcm->enable_gpio),
				     "failed to get the enable GPIO\n");

	bcm->ndev = nci_allocate_device(&bcm2079x_nci_ops, BCM2079X_PROTOCOLS,
					BCM2079X_PKT_TYPE_LEN, 0);
	if (!bcm->ndev)
		return -ENOMEM;

	nci_set_parent_dev(bcm->ndev, dev);
	nci_set_drvdata(bcm->ndev, bcm);

	/* The interrupt is only enabled while the controller is powered */
	ret = request_threaded_irq(client->irq, NULL, bcm2079x_irq_thread,
				   IRQF_ONESHOT | IRQF_NO_AUTOEN,
				   dev_name(dev), bcm);
	if (ret) {
		dev_err_probe(dev, ret, "failed to request the interrupt\n");
		goto err_free_device;
	}

	ret = nci_register_device(bcm->ndev);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the NCI device\n");
		goto err_free_irq;
	}

	return 0;

err_free_irq:
	free_irq(client->irq, bcm);
err_free_device:
	nci_free_device(bcm->ndev);

	return ret;
}

static void bcm2079x_remove(struct i2c_client *client)
{
	struct bcm2079x *bcm = i2c_get_clientdata(client);

	/* This closes the device, which still needs the interrupt */
	nci_unregister_device(bcm->ndev);
	free_irq(client->irq, bcm);
	nci_free_device(bcm->ndev);
}

static const struct of_device_id bcm2079x_of_match[] = {
	{ .compatible = "brcm,bcm20791" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm2079x_of_match);

static const struct i2c_device_id bcm2079x_id[] = {
	{ .name = "bcm20791" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, bcm2079x_id);

static struct i2c_driver bcm2079x_driver = {
	.driver = {
		.name = "bcm2079x",
		.of_match_table = bcm2079x_of_match,
	},
	.probe = bcm2079x_probe,
	.remove = bcm2079x_remove,
	.id_table = bcm2079x_id,
};
module_i2c_driver(bcm2079x_driver);

MODULE_AUTHOR("Alexandre MINETTE <contact@alex-min.fr>");
MODULE_DESCRIPTION("Broadcom BCM2079x NFC driver");
MODULE_LICENSE("GPL");
