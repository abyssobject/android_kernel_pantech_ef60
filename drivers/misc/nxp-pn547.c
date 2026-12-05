// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * NXP PN547 NFC controller character device (/dev/pn547) for the NXP NCI
 * HAL (hardware/nxp/nfc/pn8x). The HAL speaks NCI itself; the kernel only
 * moves bytes over I2C and drives the enable (VEN) and firmware download
 * (DWL_REQ) lines.
 *
 * Interface of the Pantech IM-A900 vendor driver (drivers/misc/pn547.c,
 * Copyright (C) 2010 Trusted Logic S.A.), rewritten for gpiod, devm and
 * wakeup sources, with poll() because the HAL waits in select().
 *
 * ioctl PN544_SET_PWR (_IOW(0xE9, 0x01, unsigned int)):
 *   0 = power off, 1 = power on, 2 = power on in firmware download mode.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/poll.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define PN547_MAX_BUF		512
#define PN547_MAGIC		0xE9
#define PN547_SET_PWR		_IOW(PN547_MAGIC, 0x01, unsigned int)

/* Stock wake lock timeout after an IRQ: 100 jiffies at HZ=100. */
#define PN547_WAKE_MS		1000

struct pn547 {
	struct i2c_client *client;
	struct miscdevice misc;
	struct gpio_desc *ven;
	struct gpio_desc *firm;
	struct gpio_desc *irq_gpio;
	wait_queue_head_t read_wq;
	struct mutex read_lock;
	struct mutex write_lock;
	spinlock_t irq_lock;
	bool irq_enabled;
	bool powered;
	u8 buf[PN547_MAX_BUF];
	u8 wbuf[PN547_MAX_BUF];
};

static void pn547_disable_irq(struct pn547 *pn)
{
	unsigned long flags;

	spin_lock_irqsave(&pn->irq_lock, flags);
	if (pn->irq_enabled) {
		disable_irq_nosync(pn->client->irq);
		pn->irq_enabled = false;
	}
	spin_unlock_irqrestore(&pn->irq_lock, flags);
}

static void pn547_enable_irq(struct pn547 *pn)
{
	unsigned long flags;

	spin_lock_irqsave(&pn->irq_lock, flags);
	if (!pn->irq_enabled) {
		pn->irq_enabled = true;
		enable_irq(pn->client->irq);
	}
	spin_unlock_irqrestore(&pn->irq_lock, flags);
}

/* The IRQ line is level high while the controller has a frame to send. */
static bool pn547_data_ready(struct pn547 *pn)
{
	return gpiod_get_value(pn->irq_gpio) > 0;
}

static irqreturn_t pn547_irq(int irq, void *data)
{
	struct pn547 *pn = data;

	pn547_disable_irq(pn);
	pm_wakeup_dev_event(&pn->client->dev, PN547_WAKE_MS, false);
	wake_up(&pn->read_wq);

	return IRQ_HANDLED;
}

static ssize_t pn547_read(struct file *filp, char __user *ubuf,
			  size_t count, loff_t *off)
{
	struct pn547 *pn = filp->private_data;
	int ret;

	count = min_t(size_t, count, PN547_MAX_BUF);

	mutex_lock(&pn->read_lock);

	if (!pn547_data_ready(pn)) {
		if (filp->f_flags & O_NONBLOCK) {
			ret = -EAGAIN;
			goto out;
		}
		pn547_enable_irq(pn);
		ret = wait_event_interruptible(pn->read_wq,
					       !pn->irq_enabled ||
					       pn547_data_ready(pn));
		pn547_disable_irq(pn);
		if (ret)
			goto out;
	}

	ret = i2c_master_recv(pn->client, pn->buf, count);
	if (ret < 0) {
		dev_err(&pn->client->dev, "i2c read failed: %d\n", ret);
		goto out;
	}
	if (ret > count) {
		ret = -EIO;
		goto out;
	}
	if (copy_to_user(ubuf, pn->buf, ret))
		ret = -EFAULT;
out:
	mutex_unlock(&pn->read_lock);
	return ret;
}

static ssize_t pn547_write(struct file *filp, const char __user *ubuf,
			   size_t count, loff_t *off)
{
	struct pn547 *pn = filp->private_data;
	int ret;

	if (count > PN547_MAX_BUF)
		count = PN547_MAX_BUF;

	mutex_lock(&pn->write_lock);
	if (copy_from_user(pn->wbuf, ubuf, count)) {
		ret = -EFAULT;
		goto out;
	}

	/*
	 * In standby the controller NACKs the first byte while it wakes up;
	 * the HAL resends (phTmlNfc "PN54X Maybe in Standby Mode - Retry").
	 */
	ret = i2c_master_send(pn->client, pn->wbuf, count);
	if (ret != count) {
		dev_dbg(&pn->client->dev, "i2c write returned %d\n", ret);
		ret = -EIO;
	}
out:
	mutex_unlock(&pn->write_lock);
	return ret;
}

static __poll_t pn547_poll(struct file *filp, poll_table *wait)
{
	struct pn547 *pn = filp->private_data;

	poll_wait(filp, &pn->read_wq, wait);

	if (pn547_data_ready(pn))
		return EPOLLIN | EPOLLRDNORM;

	pn547_enable_irq(pn);
	/* Re-check: the line may have risen before the IRQ was enabled. */
	if (pn547_data_ready(pn))
		return EPOLLIN | EPOLLRDNORM;
	return 0;
}

static void pn547_set_power(struct pn547 *pn, unsigned long mode)
{
	switch (mode) {
	case 2:
		/* Download mode: DWL_REQ high, then a VEN reset pulse. */
		gpiod_set_value_cansleep(pn->ven, 1);
		gpiod_set_value_cansleep(pn->firm, 1);
		msleep(20);
		gpiod_set_value_cansleep(pn->ven, 0);
		msleep(60);
		gpiod_set_value_cansleep(pn->ven, 1);
		msleep(20);
		pn->powered = true;
		break;
	case 1:
		gpiod_set_value_cansleep(pn->firm, 0);
		gpiod_set_value_cansleep(pn->ven, 1);
		msleep(20);
		pn->powered = true;
		break;
	default:
		gpiod_set_value_cansleep(pn->firm, 0);
		gpiod_set_value_cansleep(pn->ven, 0);
		msleep(60);
		pn->powered = false;
		break;
	}
}

static long pn547_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct pn547 *pn = filp->private_data;

	if (cmd != PN547_SET_PWR)
		return -ENOTTY;
	if (arg > 2)
		return -EINVAL;

	dev_info(&pn->client->dev, "set power %lu\n", arg);
	pn547_set_power(pn, arg);
	return 0;
}

static int pn547_open(struct inode *inode, struct file *filp)
{
	struct pn547 *pn = container_of(filp->private_data, struct pn547, misc);

	filp->private_data = pn;
	return 0;
}

static const struct file_operations pn547_fops = {
	.owner		= THIS_MODULE,
	.read		= pn547_read,
	.write		= pn547_write,
	.poll		= pn547_poll,
	.open		= pn547_open,
	.unlocked_ioctl	= pn547_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
};

static int pn547_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct pn547 *pn;
	struct clk *xo;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	pn = devm_kzalloc(dev, sizeof(*pn), GFP_KERNEL);
	if (!pn)
		return -ENOMEM;
	pn->client = client;

	pn->ven = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(pn->ven))
		return dev_err_probe(dev, PTR_ERR(pn->ven), "enable gpio\n");
	pn->firm = devm_gpiod_get(dev, "firmware", GPIOD_OUT_LOW);
	if (IS_ERR(pn->firm))
		return dev_err_probe(dev, PTR_ERR(pn->firm), "firmware gpio\n");
	pn->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(pn->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(pn->irq_gpio), "irq gpio\n");

	/*
	 * Reference clock: XO buffer A2 in pin control mode (stock cxo_a2_pin),
	 * so it only runs while the controller asserts CLK_REQ.
	 */
	xo = devm_clk_get_optional_enabled(dev, "xo");
	if (IS_ERR(xo))
		return dev_err_probe(dev, PTR_ERR(xo), "xo clock\n");

	if (client->irq <= 0)
		client->irq = gpiod_to_irq(pn->irq_gpio);
	if (client->irq <= 0)
		return dev_err_probe(dev, client->irq ?: -ENXIO, "no irq\n");

	init_waitqueue_head(&pn->read_wq);
	mutex_init(&pn->read_lock);
	mutex_init(&pn->write_lock);
	spin_lock_init(&pn->irq_lock);

	ret = devm_request_irq(dev, client->irq, pn547_irq,
			       IRQF_TRIGGER_HIGH | IRQF_NO_AUTOEN,
			       "pn547", pn);
	if (ret)
		return dev_err_probe(dev, ret, "request irq %d\n", client->irq);
	pn->irq_enabled = false;

	device_init_wakeup(dev, true);
	i2c_set_clientdata(client, pn);

	pn->misc.minor = MISC_DYNAMIC_MINOR;
	pn->misc.name = "pn547";
	pn->misc.fops = &pn547_fops;
	pn->misc.parent = dev;
	ret = misc_register(&pn->misc);
	if (ret)
		return dev_err_probe(dev, ret, "misc register\n");

	dev_info(dev, "PN547 at 0x%02x, irq %d\n", client->addr, client->irq);
	return 0;
}

static void pn547_remove(struct i2c_client *client)
{
	struct pn547 *pn = i2c_get_clientdata(client);

	misc_deregister(&pn->misc);
	pn547_set_power(pn, 0);
	device_init_wakeup(&client->dev, false);
}

/* While powered the controller wakes the AP for a tag or reader field. */
static int pn547_suspend(struct device *dev)
{
	struct pn547 *pn = dev_get_drvdata(dev);

	if (pn->powered && device_may_wakeup(dev))
		enable_irq_wake(pn->client->irq);
	return 0;
}

static int pn547_resume(struct device *dev)
{
	struct pn547 *pn = dev_get_drvdata(dev);

	if (pn->powered && device_may_wakeup(dev))
		disable_irq_wake(pn->client->irq);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pn547_pm_ops, pn547_suspend, pn547_resume);

static const struct of_device_id pn547_of_match[] = {
	{ .compatible = "nxp,pn547" },
	{ }
};
MODULE_DEVICE_TABLE(of, pn547_of_match);

static const struct i2c_device_id pn547_id[] = {
	{ "pn547" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, pn547_id);

static struct i2c_driver pn547_driver = {
	.driver = {
		.name = "pn547",
		.of_match_table = pn547_of_match,
		.pm = pm_sleep_ptr(&pn547_pm_ops),
	},
	.probe = pn547_probe,
	.remove = pn547_remove,
	.id_table = pn547_id,
};
module_i2c_driver(pn547_driver);

MODULE_DESCRIPTION("NXP PN547 NFC controller character device");
MODULE_LICENSE("GPL");
