// SPDX-License-Identifier: GPL-2.0-only
/*
 * FPC1080 swipe fingerprint sensor (Pantech IM-A900 "VEGA Secret UP").
 *
 * Port of the capture path of the stock Pantech/Fingerprint Cards driver
 * (drivers/input/misc/fpc1080.c of the IM-A900 KitKat kernel). The sensor
 * commands, the swipe capture sequence, the ADC values and the reset and
 * power sequences are the stock ones. The user space interface is the stock
 * one as well: /dev/fpc1080 with the START_CAPTURE / ABORT_CAPTURE ioctls,
 * read() returning 1024 byte frames while a swipe runs and poll() reporting
 * EPOLLIN for frames and EPOLLHUP once the swipe has ended.
 *
 * Differences from the stock driver:
 *  - waiting for the finger and for every sensor interrupt is purely
 *    interrupt driven (the stock driver woke up every 100 ms),
 *  - a wakeup source is held only while a finger is on the sensor, so an
 *    armed sensor does not keep the system awake,
 *  - a swipe is ended after 4 s (the stock loop kept capturing while a
 *    finger rested on the sensor),
 *  - frame data is wiped when a capture ends or the device is closed,
 *  - the navigation (track pad / mouse) modes are not ported.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kthread.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

/* sensor commands and registers (stock fpc1080.c) */
#define FPC1080_ACTIVATE_DEEP_SLEEP		0x2c
#define FPC1080_RD_INTERRUPT_WITH_CLEAR		0x64
#define FPC1080_WAIT_FOR_FINGER_PRESENT		0x24
#define FPC1080_READ_AND_CAPTURE_IMAGE		0xcc
#define FPC1080_CAPTURE_IMAGE			0xc0
#define FPC1080_SET_SMART_REF			0x48
#define FPC1080_FNGR_DRIVE_CONF			0x1c
#define FPC1080_SMRT_DATA			0x10
#define FPC1080_ADC_OFFSET			0xa0
#define FPC1080_ADC_GAIN			0xa4
#define FPC1080_PXL_SETUP			0xa8
#define FPC1080_REG_HW_ID			0x9c

#define FPC1080_SPI_FNGR_DRV_EXT		BIT(1)
#define FPC1080_SPI_SMRT_SENS_EN		BIT(0)

#define FPC1080_IRQ_REBOOT			0xff
#define FPC1080_IRQ_FING_UP			BIT(1)

#define FPC1080_SMRT_X_BYTE			4
#define FPC1080_SMRT_Y_BYTE			3

#define FPC1080_HARDWARE_ID			0x1a

/* ADC setup of the stock board data (fpc1080_platdata) */
#define FPC1080_ADC_GAIN_VAL			16
#define FPC1080_ADC_OFFSET_VAL			21
#define FPC1080_PXL_SETUP_VAL			44

#define FPC1080_FRAME_SIZE			(128 * 8)
#define FPC1080_MAX_FRAMES			256
#define FPC1080_BUF_SIZE			(FPC1080_FRAME_SIZE * FPC1080_MAX_FRAMES)
#define FPC1080_SWIPE_TIMEOUT_MS		4000

#define FPC1080_IOCTL_MAGIC_NO			0xfc
#define FPC1080_IOCTL_START_CAPTURE		_IO(FPC1080_IOCTL_MAGIC_NO, 0)
#define FPC1080_IOCTL_ABORT_CAPTURE		_IO(FPC1080_IOCTL_MAGIC_NO, 1)
#define FPC1080_IOCTL_TEST_SENSOR		_IO(FPC1080_IOCTL_MAGIC_NO, 3)

#define FPC1080_XFER_SIZE			16

struct fpc1080 {
	struct spi_device *spi;
	struct miscdevice misc;
	struct gpio_desc *power_gpio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *irq_gpio;
	int irq;
	struct wakeup_source *ws;

	struct mutex lock;		/* ioctl, open/release, system sleep */
	struct mutex read_lock;
	unsigned long opened;
	bool sensor_awake;		/* out of deep sleep; protected by lock */

	atomic_t irq_seen;
	wait_queue_head_t irq_wq;

	struct task_struct *thread;
	wait_queue_head_t work_wq;
	wait_queue_head_t idle_wq;
	bool busy;			/* capture requested or running */
	bool stop;

	/* frame ring buffer, filled by the worker and drained by read() */
	spinlock_t data_lock;
	u8 *frames;
	u8 *scratch;
	size_t head;
	size_t tail;
	size_t avail;
	bool done;
	int error;
	unsigned int dropped;
	wait_queue_head_t data_wq;

	u8 *xfer;
};

static int fpc1080_xfer(struct fpc1080 *fpc, const void *tx, void *rx, unsigned int len)
{
	struct spi_transfer t = {
		.tx_buf = tx,
		.rx_buf = rx,
		.len = len,
	};

	return spi_sync_transfer(fpc->spi, &t, 1);
}

/* Command (len 1) or register access (len 2); *out gets the byte after the address. */
static int fpc1080_reg(struct fpc1080 *fpc, u8 addr, u8 val, unsigned int len, u8 *out)
{
	u8 *b = fpc->xfer;
	int ret;

	memset(b, 0, FPC1080_XFER_SIZE);
	b[0] = addr;
	b[1] = val;
	ret = fpc1080_xfer(fpc, b, b + 8, len);
	if (!ret && out)
		*out = b[8 + 1];
	return ret;
}

static int fpc1080_wreg(struct fpc1080 *fpc, u8 addr, u8 val)
{
	u8 *b = fpc->xfer;

	b[0] = addr;
	b[1] = val;
	return fpc1080_xfer(fpc, b, NULL, 2);
}

static int fpc1080_read_irq(struct fpc1080 *fpc, u8 *irq)
{
	int ret = fpc1080_reg(fpc, FPC1080_RD_INTERRUPT_WITH_CLEAR, 0, 2, irq);

	atomic_set(&fpc->irq_seen, 0);
	return ret;
}

static bool fpc1080_irq_pending(struct fpc1080 *fpc)
{
	return atomic_read(&fpc->irq_seen) || gpiod_get_value(fpc->irq_gpio);
}

/* Sleeps until the sensor raises its interrupt line; no timeout, no polling. */
static int fpc1080_wait_irq(struct fpc1080 *fpc)
{
	wait_event_interruptible(fpc->irq_wq, fpc1080_irq_pending(fpc) ||
				 READ_ONCE(fpc->stop) || kthread_should_stop());
	if (READ_ONCE(fpc->stop) || kthread_should_stop())
		return -EINTR;
	return 0;
}

static int fpc1080_cmd_wait_irq(struct fpc1080 *fpc, u8 cmd, u8 *irq)
{
	int ret;

	ret = fpc1080_reg(fpc, cmd, 0, 1, NULL);
	if (ret)
		return ret;
	ret = fpc1080_wait_irq(fpc);
	if (ret)
		return ret;
	return fpc1080_read_irq(fpc, irq);
}

static irqreturn_t fpc1080_irq_handler(int irq, void *data)
{
	struct fpc1080 *fpc = data;

	atomic_set(&fpc->irq_seen, 1);
	wake_up_interruptible(&fpc->irq_wq);
	return IRQ_HANDLED;
}

static void fpc1080_power_cycle(struct fpc1080 *fpc)
{
	gpiod_set_value_cansleep(fpc->reset_gpio, 1);
	gpiod_set_value_cansleep(fpc->power_gpio, 0);
	msleep(2);
	gpiod_set_value_cansleep(fpc->power_gpio, 1);
	usleep_range(200, 300);
	gpiod_set_value_cansleep(fpc->reset_gpio, 0);
	msleep(1);
}

/* Stock reset: pulse RST, the sensor answers with interrupt status 0xff. */
static int fpc1080_hw_reset(struct fpc1080 *fpc)
{
	int tries, ret;
	u8 irq;

	for (tries = 0; tries < 2; tries++) {
		gpiod_set_value_cansleep(fpc->reset_gpio, 1);
		usleep_range(1000, 1100);
		gpiod_set_value_cansleep(fpc->reset_gpio, 0);
		usleep_range(1250, 1350);
		if (!gpiod_get_value(fpc->irq_gpio))
			usleep_range(2000, 2100);

		if (gpiod_get_value(fpc->irq_gpio)) {
			ret = fpc1080_read_irq(fpc, &irq);
			if (ret)
				return ret;
			if (irq == FPC1080_IRQ_REBOOT) {
				fpc->sensor_awake = true;
				return 0;
			}
			dev_err(&fpc->spi->dev, "unexpected status %#x after reset\n", irq);
		} else {
			dev_err(&fpc->spi->dev, "no interrupt after reset\n");
		}
		/* stock ESD recovery: cut the sensor supply and try again */
		fpc1080_power_cycle(fpc);
	}
	return -EIO;
}

static void fpc1080_deep_sleep(struct fpc1080 *fpc)
{
	if (!fpc->sensor_awake)
		return;
	if (fpc1080_reg(fpc, FPC1080_ACTIVATE_DEEP_SLEEP, 0, 1, NULL))
		dev_warn(&fpc->spi->dev, "deep sleep command failed\n");
	usleep_range(2000, 2500);
	fpc->sensor_awake = false;
}

static int fpc1080_read_frame(struct fpc1080 *fpc)
{
	struct spi_transfer t[2] = { };
	bool keep;
	u8 *dst;
	int ret;

	spin_lock_irq(&fpc->data_lock);
	keep = fpc->avail + FPC1080_FRAME_SIZE <= FPC1080_BUF_SIZE;
	dst = keep ? fpc->frames + fpc->head : fpc->scratch;
	spin_unlock_irq(&fpc->data_lock);

	fpc->xfer[0] = FPC1080_READ_AND_CAPTURE_IMAGE;
	fpc->xfer[1] = 0;
	t[0].tx_buf = fpc->xfer;
	t[0].len = 2;
	t[1].rx_buf = dst;
	t[1].len = FPC1080_FRAME_SIZE;
	ret = spi_sync_transfer(fpc->spi, t, 2);
	if (ret)
		return ret;

	spin_lock_irq(&fpc->data_lock);
	if (keep) {
		fpc->head = (fpc->head + FPC1080_FRAME_SIZE) % FPC1080_BUF_SIZE;
		fpc->avail += FPC1080_FRAME_SIZE;
	} else {
		fpc->dropped++;
	}
	spin_unlock_irq(&fpc->data_lock);
	if (keep)
		wake_up_interruptible(&fpc->data_wq);
	return 0;
}

static int fpc1080_motion(struct fpc1080 *fpc)
{
	u8 *b = fpc->xfer;
	int ret;

	memset(b, 0, FPC1080_XFER_SIZE);
	b[0] = FPC1080_SMRT_DATA;
	ret = fpc1080_xfer(fpc, b, b + 8, 8);
	if (ret)
		return ret;
	return b[8 + 2 + FPC1080_SMRT_X_BYTE] > 0 ||
	       b[8 + 2 + FPC1080_SMRT_Y_BYTE] >= 3;
}

/* Stock fpc1080_capture_task(): one swipe, from finger down to finger up. */
static int fpc1080_capture(struct fpc1080 *fpc)
{
	unsigned long end;
	int ret, keep;
	u8 irq;

	ret = fpc1080_wreg(fpc, FPC1080_ADC_GAIN, FPC1080_ADC_GAIN_VAL);
	if (!ret)
		ret = fpc1080_wreg(fpc, FPC1080_ADC_OFFSET, FPC1080_ADC_OFFSET_VAL);
	if (!ret)
		ret = fpc1080_wreg(fpc, FPC1080_PXL_SETUP, FPC1080_PXL_SETUP_VAL);
	if (!ret)
		ret = fpc1080_wreg(fpc, FPC1080_FNGR_DRIVE_CONF,
				   FPC1080_SPI_FNGR_DRV_EXT | FPC1080_SPI_SMRT_SENS_EN);
	if (!ret)
		ret = fpc1080_cmd_wait_irq(fpc, FPC1080_WAIT_FOR_FINGER_PRESENT, &irq);
	if (ret)
		return ret;

	/* A finger is on the sensor: keep the system up until the swipe is read. */
	__pm_stay_awake(fpc->ws);
	end = jiffies + msecs_to_jiffies(FPC1080_SWIPE_TIMEOUT_MS);

	ret = fpc1080_cmd_wait_irq(fpc, FPC1080_CAPTURE_IMAGE, &irq);
	keep = 1;
	while (!ret) {
		if (READ_ONCE(fpc->stop)) {
			ret = -EINTR;
			break;
		}
		if (time_after(jiffies, end)) {
			dev_dbg(&fpc->spi->dev, "swipe timeout\n");
			break;
		}
		if (keep) {
			ret = fpc1080_cmd_wait_irq(fpc, FPC1080_SET_SMART_REF, &irq);
			if (!ret)
				ret = fpc1080_read_frame(fpc);
			if (!ret)
				ret = fpc1080_wait_irq(fpc);
			if (!ret)
				ret = fpc1080_read_irq(fpc, &irq);
		} else {
			ret = fpc1080_cmd_wait_irq(fpc, FPC1080_CAPTURE_IMAGE, &irq);
		}
		if (ret || (irq & FPC1080_IRQ_FING_UP))
			break;

		ret = fpc1080_motion(fpc);
		if (ret < 0)
			break;
		keep = ret;
		ret = 0;
	}

	__pm_relax(fpc->ws);
	return ret;
}

static int fpc1080_thread(void *data)
{
	struct fpc1080 *fpc = data;
	int ret;

	while (!kthread_should_stop()) {
		wait_event_interruptible(fpc->work_wq, READ_ONCE(fpc->busy) ||
					 kthread_should_stop());
		if (kthread_should_stop())
			break;
		if (!READ_ONCE(fpc->busy))
			continue;

		ret = fpc1080_capture(fpc);

		spin_lock_irq(&fpc->data_lock);
		fpc->error = ret == -EINTR ? 0 : ret;
		fpc->done = true;
		fpc->busy = false;
		spin_unlock_irq(&fpc->data_lock);
		if (ret && ret != -EINTR)
			dev_err(&fpc->spi->dev, "capture failed: %d\n", ret);
		if (fpc->dropped)
			dev_dbg(&fpc->spi->dev, "%u frames dropped\n", fpc->dropped);
		wake_up_interruptible(&fpc->data_wq);
		wake_up(&fpc->idle_wq);
	}
	return 0;
}

/* Clears the frame buffer; the frames are raw fingerprint images. */
static void fpc1080_wipe_frames(struct fpc1080 *fpc, bool done)
{
	spin_lock_irq(&fpc->data_lock);
	fpc->head = 0;
	fpc->tail = 0;
	fpc->avail = 0;
	fpc->dropped = 0;
	fpc->error = 0;
	fpc->done = done;
	spin_unlock_irq(&fpc->data_lock);
	memzero_explicit(fpc->frames, FPC1080_BUF_SIZE);
	memzero_explicit(fpc->scratch, FPC1080_FRAME_SIZE);
	wake_up_interruptible(&fpc->data_wq);
}

/* Called with fpc->lock held. Returns once the worker is idle. */
static void fpc1080_stop_capture(struct fpc1080 *fpc)
{
	WRITE_ONCE(fpc->stop, true);
	wake_up_interruptible(&fpc->irq_wq);
	wait_event(fpc->idle_wq, !READ_ONCE(fpc->busy));
	WRITE_ONCE(fpc->stop, false);
}

/* Called with fpc->lock held: worker stopped, sensor reset and in deep sleep, frames wiped. */
static void fpc1080_park(struct fpc1080 *fpc)
{
	fpc1080_stop_capture(fpc);
	mutex_lock(&fpc->read_lock);
	fpc1080_wipe_frames(fpc, true);
	mutex_unlock(&fpc->read_lock);
	if (fpc->sensor_awake && fpc1080_hw_reset(fpc))
		dev_err(&fpc->spi->dev, "reset failed\n");
	fpc1080_deep_sleep(fpc);
}

static int fpc1080_start(struct fpc1080 *fpc)
{
	int ret;

	fpc1080_stop_capture(fpc);
	mutex_lock(&fpc->read_lock);
	fpc1080_wipe_frames(fpc, false);
	mutex_unlock(&fpc->read_lock);

	ret = fpc1080_hw_reset(fpc);
	if (ret) {
		spin_lock_irq(&fpc->data_lock);
		fpc->done = true;
		fpc->error = ret;
		spin_unlock_irq(&fpc->data_lock);
		wake_up_interruptible(&fpc->data_wq);
		return ret;
	}

	spin_lock_irq(&fpc->data_lock);
	fpc->busy = true;
	spin_unlock_irq(&fpc->data_lock);
	wake_up_interruptible(&fpc->work_wq);
	return 0;
}

static int fpc1080_test_sensor(struct fpc1080 *fpc)
{
	u8 id = 0;
	int ret;

	fpc1080_stop_capture(fpc);
	ret = fpc1080_hw_reset(fpc);
	if (!ret)
		ret = fpc1080_reg(fpc, FPC1080_REG_HW_ID, 0, 2, &id);
	if (!ret && id != FPC1080_HARDWARE_ID)
		ret = -EIO;
	fpc1080_deep_sleep(fpc);
	return ret;
}

static struct fpc1080 *fpc1080_from_file(struct file *file)
{
	return container_of(file->private_data, struct fpc1080, misc);
}

static int fpc1080_open(struct inode *inode, struct file *file)
{
	struct fpc1080 *fpc = fpc1080_from_file(file);

	if (test_and_set_bit(0, &fpc->opened))
		return -EBUSY;
	return nonseekable_open(inode, file);
}

static int fpc1080_release(struct inode *inode, struct file *file)
{
	struct fpc1080 *fpc = fpc1080_from_file(file);

	mutex_lock(&fpc->lock);
	fpc1080_park(fpc);
	mutex_unlock(&fpc->lock);
	clear_bit(0, &fpc->opened);
	return 0;
}

static ssize_t fpc1080_read(struct file *file, char __user *buf, size_t count, loff_t *ppos)
{
	struct fpc1080 *fpc = fpc1080_from_file(file);
	size_t n = 0, tail = 0;
	ssize_t ret;

	if (mutex_lock_interruptible(&fpc->read_lock))
		return -ERESTARTSYS;

	if (file->f_flags & O_NONBLOCK) {
		if (!READ_ONCE(fpc->avail) && !READ_ONCE(fpc->done)) {
			ret = -EAGAIN;
			goto out;
		}
	} else {
		ret = wait_event_interruptible(fpc->data_wq,
					       READ_ONCE(fpc->avail) || READ_ONCE(fpc->done));
		if (ret)
			goto out;
	}

	spin_lock_irq(&fpc->data_lock);
	if (fpc->avail) {
		tail = fpc->tail;
		n = min3(count, fpc->avail, FPC1080_BUF_SIZE - tail);
		ret = n;
	} else {
		ret = fpc->error;
		fpc->error = 0;
	}
	spin_unlock_irq(&fpc->data_lock);

	if (n) {
		if (copy_to_user(buf, fpc->frames + tail, n)) {
			ret = -EFAULT;
			goto out;
		}
		memzero_explicit(fpc->frames + tail, n);
		spin_lock_irq(&fpc->data_lock);
		fpc->tail = (fpc->tail + n) % FPC1080_BUF_SIZE;
		fpc->avail -= n;
		spin_unlock_irq(&fpc->data_lock);
	}
out:
	mutex_unlock(&fpc->read_lock);
	return ret;
}

static __poll_t fpc1080_poll(struct file *file, poll_table *wait)
{
	struct fpc1080 *fpc = fpc1080_from_file(file);
	__poll_t mask = 0;

	poll_wait(file, &fpc->data_wq, wait);

	spin_lock_irq(&fpc->data_lock);
	if (fpc->avail)
		mask |= EPOLLIN | EPOLLRDNORM;
	else if (fpc->done)
		mask |= EPOLLHUP | (fpc->error ? EPOLLERR : 0);
	spin_unlock_irq(&fpc->data_lock);
	return mask;
}

static long fpc1080_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct fpc1080 *fpc = fpc1080_from_file(file);
	long ret;

	if (mutex_lock_interruptible(&fpc->lock))
		return -ERESTARTSYS;

	switch (cmd) {
	case FPC1080_IOCTL_START_CAPTURE:
		ret = fpc1080_start(fpc);
		break;
	case FPC1080_IOCTL_ABORT_CAPTURE:
		fpc1080_park(fpc);
		ret = 0;
		break;
	case FPC1080_IOCTL_TEST_SENSOR:
		ret = fpc1080_test_sensor(fpc);
		break;
	default:
		ret = -ENOTTY;
		break;
	}

	mutex_unlock(&fpc->lock);
	return ret;
}

static const struct file_operations fpc1080_fops = {
	.owner = THIS_MODULE,
	.open = fpc1080_open,
	.release = fpc1080_release,
	.read = fpc1080_read,
	.poll = fpc1080_poll,
	.unlocked_ioctl = fpc1080_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int fpc1080_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct fpc1080 *fpc;
	u8 id = 0;
	int ret;

	fpc = devm_kzalloc(dev, sizeof(*fpc), GFP_KERNEL);
	if (!fpc)
		return -ENOMEM;
	fpc->frames = devm_kzalloc(dev, FPC1080_BUF_SIZE, GFP_KERNEL);
	fpc->scratch = devm_kzalloc(dev, FPC1080_FRAME_SIZE, GFP_KERNEL);
	fpc->xfer = devm_kzalloc(dev, FPC1080_XFER_SIZE, GFP_KERNEL);
	if (!fpc->frames || !fpc->scratch || !fpc->xfer)
		return -ENOMEM;

	fpc->spi = spi;
	mutex_init(&fpc->lock);
	mutex_init(&fpc->read_lock);
	spin_lock_init(&fpc->data_lock);
	init_waitqueue_head(&fpc->irq_wq);
	init_waitqueue_head(&fpc->work_wq);
	init_waitqueue_head(&fpc->idle_wq);
	init_waitqueue_head(&fpc->data_wq);
	fpc->done = true;
	spi_set_drvdata(spi, fpc);

	fpc->power_gpio = devm_gpiod_get(dev, "power", GPIOD_OUT_LOW);
	if (IS_ERR(fpc->power_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc->power_gpio), "power gpio\n");
	fpc->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fpc->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc->reset_gpio), "reset gpio\n");
	fpc->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(fpc->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc->irq_gpio), "irq gpio\n");
	fpc->irq = gpiod_to_irq(fpc->irq_gpio);
	if (fpc->irq < 0)
		return dev_err_probe(dev, fpc->irq, "irq\n");

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "spi setup\n");

	ret = devm_request_irq(dev, fpc->irq, fpc1080_irq_handler, IRQF_TRIGGER_RISING,
			       "fpc1080", fpc);
	if (ret)
		return dev_err_probe(dev, ret, "request irq\n");

	/* stock init_fpc1080_hw_setting(): supply on, then out of reset */
	gpiod_set_value_cansleep(fpc->power_gpio, 1);
	usleep_range(150, 200);
	gpiod_set_value_cansleep(fpc->reset_gpio, 0);
	usleep_range(50, 100);

	ret = fpc1080_hw_reset(fpc);
	if (!ret)
		ret = fpc1080_reg(fpc, FPC1080_REG_HW_ID, 0, 2, &id);
	if (!ret && id != FPC1080_HARDWARE_ID) {
		dev_err(dev, "hardware id %#x, expected %#x\n", id, FPC1080_HARDWARE_ID);
		ret = -ENODEV;
	}
	if (ret)
		goto err_power;
	dev_info(dev, "FPC1080 hardware id %#x\n", id);
	fpc1080_deep_sleep(fpc);

	fpc->ws = wakeup_source_register(dev, "fpc1080");
	if (!fpc->ws) {
		ret = -ENOMEM;
		goto err_power;
	}

	fpc->thread = kthread_run(fpc1080_thread, fpc, "fpc1080");
	if (IS_ERR(fpc->thread)) {
		ret = PTR_ERR(fpc->thread);
		goto err_ws;
	}

	fpc->misc.minor = MISC_DYNAMIC_MINOR;
	fpc->misc.name = "fpc1080";
	fpc->misc.fops = &fpc1080_fops;
	fpc->misc.parent = dev;
	ret = misc_register(&fpc->misc);
	if (ret)
		goto err_thread;
	return 0;

err_thread:
	kthread_stop(fpc->thread);
err_ws:
	wakeup_source_unregister(fpc->ws);
err_power:
	gpiod_set_value_cansleep(fpc->reset_gpio, 1);
	gpiod_set_value_cansleep(fpc->power_gpio, 0);
	return dev_err_probe(dev, ret, "sensor not found\n");
}

static void fpc1080_remove(struct spi_device *spi)
{
	struct fpc1080 *fpc = spi_get_drvdata(spi);

	misc_deregister(&fpc->misc);
	mutex_lock(&fpc->lock);
	fpc1080_park(fpc);
	mutex_unlock(&fpc->lock);
	kthread_stop(fpc->thread);
	wakeup_source_unregister(fpc->ws);
	gpiod_set_value_cansleep(fpc->reset_gpio, 1);
	gpiod_set_value_cansleep(fpc->power_gpio, 0);
}

/*
 * Stock fpc1080_suspend(): end any capture and put the sensor in deep sleep.
 * A reader blocked in poll() sees EPOLLHUP and starts a new capture after resume.
 */
static int fpc1080_suspend(struct device *dev)
{
	struct fpc1080 *fpc = dev_get_drvdata(dev);

	mutex_lock(&fpc->lock);
	fpc1080_park(fpc);
	mutex_unlock(&fpc->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(fpc1080_pm_ops, fpc1080_suspend, NULL);

static const struct of_device_id fpc1080_of_match[] = {
	{ .compatible = "fpc,fpc1080" },
	{ }
};
MODULE_DEVICE_TABLE(of, fpc1080_of_match);

static const struct spi_device_id fpc1080_spi_ids[] = {
	{ "fpc1080" },
	{ }
};
MODULE_DEVICE_TABLE(spi, fpc1080_spi_ids);

static struct spi_driver fpc1080_driver = {
	.driver = {
		.name = "fpc1080",
		.of_match_table = fpc1080_of_match,
		.pm = pm_sleep_ptr(&fpc1080_pm_ops),
	},
	.id_table = fpc1080_spi_ids,
	.probe = fpc1080_probe,
	.remove = fpc1080_remove,
};
module_spi_driver(fpc1080_driver);

MODULE_DESCRIPTION("FPC1080 swipe fingerprint sensor");
MODULE_LICENSE("GPL");
