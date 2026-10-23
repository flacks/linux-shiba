/* SPDX-License-Identifier: GPL-2.0-only */
/* Internal bounded transfers; public adapter callbacks remain gated. */
#ifndef I2C_EXYNOS5_ZUMA_XFER_H
#define I2C_EXYNOS5_ZUMA_XFER_H

#include <linux/cpumask.h>
#include <linux/irq.h>
#include <linux/jiffies.h>

#define ZUMA_HSI2C_FIFO_LEN 16
#define ZUMA_HSI2C_MAX_TX 32
#define ZUMA_HSI2C_MAX_RX 64

struct zuma_hsi2c_phase {
	u32 irqs;
	u32 status;
	unsigned int transferred; /* Queued TX bytes or received RX bytes. */
	int result;
	bool done;
};

struct zuma_hsi2c_xfer {
	struct exynos5_i2c *i2c;
	struct completion complete;
	const struct i2c_msg *msg;
	unsigned long deadline;
	struct zuma_hsi2c_phase phases[2];
	unsigned int index;
	unsigned int phase_count;
	u32 idle_irqs;
	int result;
	int reset_result;
	bool active;
	bool busy;
	bool poisoned;
};

#define ZUMA_XFER_FIFO_ERRORS GENMASK(5, 2)
#define ZUMA_XFER_ERRORS (ZUMA_XFER_FIFO_ERRORS | GENMASK(11, 8))

static int zuma_hsi2c_xfer_error(u32 status)
{
	if (status & ZUMA_XFER_FIFO_ERRORS)
		return -EIO;
	if (status & HSI2C_INT_TIMEOUT)
		return -ETIMEDOUT;
	if (status & HSI2C_INT_TRANS_ABORT)
		return -EAGAIN;
	return status & ZUMA_XFER_ERRORS ? -ENXIO : 0;
}

static irqreturn_t zuma_hsi2c_xfer_irq(int irq, void *data)
{
	struct zuma_hsi2c_xfer *xfer = data;
	struct exynos5_i2c *i2c = xfer->i2c;
	struct zuma_hsi2c_phase *phase;
	const struct i2c_msg *msg;
	u32 status, fifo, count, allowed;

	if ((unsigned int)irq != i2c->irq)
		return IRQ_NONE;
	spin_lock(&i2c->lock);
	status = readl(i2c->regs + HSI2C_INT_STATUS);
	writel(status, i2c->regs + HSI2C_INT_STATUS);
	if (!xfer->active || xfer->result != -EINPROGRESS) {
		xfer->idle_irqs++;
		xfer->poisoned = true;
		zuma_hsi2c_mask(i2c);
		goto unlock;
	}
	msg = xfer->msg;
	phase = &xfer->phases[xfer->index];
	phase->irqs++;
	phase->status |= status;
	if (!time_before(jiffies, xfer->deadline)) {
		xfer->result = -ETIMEDOUT;
		goto finish;
	}
	allowed = HSI2C_INT_TRANS_DONE | ZUMA_XFER_ERRORS | HSI2C_INT_TX_ALMOSTEMPTY;
	if (msg->flags & I2C_M_RD)
		allowed |= HSI2C_INT_RX_ALMOSTFULL | HSI2C_INT_TRAILING;
	if (status & ZUMA_XFER_ERRORS) {
		xfer->result = zuma_hsi2c_xfer_error(status);
		goto finish;
	}
	if (!status || status & ~allowed ||
	    (!(status & ~HSI2C_INT_TX_ALMOSTEMPTY) &&
	     ((msg->flags & I2C_M_RD) || msg->len <= ZUMA_HSI2C_FIFO_LEN))) {
		xfer->result = -EIO;
		goto finish;
	}
	if (status & HSI2C_INT_TRANS_DONE)
		phase->done = true;
	if (msg->flags & I2C_M_RD) {
		fifo = readl(i2c->regs + HSI2C_FIFO_STATUS);
		for (;;) {
			count = HSI2C_RX_FIFO_LVL(fifo);
			if (count > ZUMA_HSI2C_FIFO_LEN || count + phase->transferred > msg->len ||
			    (!!count == !!(fifo & HSI2C_RX_FIFO_EMPTY))) {
				xfer->result = -EIO;
				goto finish;
			}
			if (!count)
				break;
			if (!time_before(jiffies, xfer->deadline)) {
				xfer->result = -ETIMEDOUT;
				goto finish;
			}
			msg->buf[phase->transferred++] = readl(i2c->regs + HSI2C_RX_DATA) & 0xff;
			fifo = readl(i2c->regs + HSI2C_FIFO_STATUS);
		}
		if (!phase->done || phase->transferred != msg->len)
			goto unlock;
	} else {
		if (phase->done && phase->transferred != msg->len) {
			xfer->result = -EIO;
			goto finish;
		}
		for (;;) {
			status = readl(i2c->regs + HSI2C_INT_STATUS);
			phase->status |= status;
			if (status & ZUMA_XFER_ERRORS) {
				writel(status, i2c->regs + HSI2C_INT_STATUS);
				xfer->result = zuma_hsi2c_xfer_error(status);
				goto finish;
			}
			if (status & ~allowed) {
				writel(status, i2c->regs + HSI2C_INT_STATUS);
				xfer->result = -EIO;
				goto finish;
			}
			if (status & HSI2C_INT_TRANS_DONE) {
				writel(status, i2c->regs + HSI2C_INT_STATUS);
				phase->done = true;
				if (phase->transferred != msg->len) {
					xfer->result = -EIO;
					goto finish;
				}
			}
			fifo = readl(i2c->regs + HSI2C_FIFO_STATUS);
			count = HSI2C_TX_FIFO_LVL(fifo);
			if (count > ZUMA_HSI2C_FIFO_LEN || count > phase->transferred ||
			    (!!count == !!(fifo & HSI2C_TX_FIFO_EMPTY)) ||
			    ((fifo & HSI2C_TX_FIFO_FULL) && count < ZUMA_HSI2C_FIFO_LEN) ||
			    HSI2C_RX_FIFO_LVL(fifo) || !(fifo & HSI2C_RX_FIFO_EMPTY)) {
				xfer->result = -EIO;
				goto finish;
			}
			if (phase->transferred == msg->len || count == ZUMA_HSI2C_FIFO_LEN)
				break;
			if (!time_before(jiffies, xfer->deadline)) {
				xfer->result = -ETIMEDOUT;
				goto finish;
			}
			writel(msg->buf[phase->transferred++], i2c->regs + HSI2C_TX_DATA);
		}
		if (msg->len > ZUMA_HSI2C_FIFO_LEN && phase->transferred == msg->len) {
			allowed = readl(i2c->regs + HSI2C_INT_ENABLE) & ~HSI2C_INT_TX_ALMOSTEMPTY;
			writel(allowed, i2c->regs + HSI2C_INT_ENABLE);
			if (readl(i2c->regs + HSI2C_INT_ENABLE) != allowed) {
				xfer->result = -EIO;
				goto finish;
			}
		}
		if (!phase->done)
			goto unlock;
		if (phase->transferred != msg->len || !(fifo & HSI2C_TX_FIFO_EMPTY) ||
		    HSI2C_TX_FIFO_LVL(fifo) || HSI2C_RX_FIFO_LVL(fifo) ||
		    !(fifo & HSI2C_RX_FIFO_EMPTY)) {
			xfer->result = -EIO;
			goto finish;
		}
	}
	xfer->result = 0;
finish:
	zuma_hsi2c_mask(i2c);
	complete(&xfer->complete);
unlock:
	spin_unlock(&i2c->lock);
	return IRQ_HANDLED;
}

static void zuma_hsi2c_xfer_stop(struct zuma_hsi2c_xfer *xfer)
{
	struct exynos5_i2c *i2c = xfer->i2c;
	unsigned long flags;

	spin_lock_irqsave(&i2c->lock, flags);
	zuma_hsi2c_mask(i2c);
	exynos5_i2c_clr_pend_irq(i2c);
	spin_unlock_irqrestore(&i2c->lock, flags);
	synchronize_irq(i2c->irq);
	spin_lock_irqsave(&i2c->lock, flags);
	xfer->active = false;
	xfer->msg = NULL;
	spin_unlock_irqrestore(&i2c->lock, flags);
}

static int zuma_hsi2c_wait_state(struct zuma_hsi2c_xfer *xfer, bool stop)
{
	u32 state;

	while (time_before(jiffies, xfer->deadline)) {
		state = readl(xfer->i2c->regs + HSI2C_TRANS_STATUS);
		if ((state & HSI2C_MASTER_ST_MASK) == 1 &&
		    (!stop || !(state & HSI2C_MASTER_BUSY)))
			return 0;
		usleep_range(50, 100);
	}
	return -ETIMEDOUT;
}

static int zuma_hsi2c_xfer_phase(struct zuma_hsi2c_xfer *xfer,
				 const struct i2c_msg *msg, unsigned int index, bool stop)
{
	struct exynos5_i2c *i2c = xfer->i2c;
	struct zuma_hsi2c_phase *phase = &xfer->phases[index];
	unsigned long flags, now, left;
	bool read = msg->flags & I2C_M_RD;
	u32 address, automatic, interrupts, fifo;
	int ret;

	reinit_completion(&xfer->complete);
	xfer->deadline = jiffies + msecs_to_jiffies(100);
	spin_lock_irqsave(&i2c->lock, flags);
	if (xfer->poisoned) {
		spin_unlock_irqrestore(&i2c->lock, flags);
		return -EIO;
	}
	xfer->index = index;
	xfer->msg = msg;
	xfer->result = -EINPROGRESS;
	xfer->active = true;
	xfer->phase_count++;
	address = readl(i2c->regs + HSI2C_ADDR);
	address &= ~(GENMASK(19, 0) | GENMASK(31, 24));
	address |= HSI2C_MASTER_ID(7) | HSI2C_SLV_ADDR_MAS(msg->addr);
	writel(address, i2c->regs + HSI2C_ADDR);
	writel(HSI2C_RXFIFO_EN | HSI2C_TXFIFO_EN |
	       HSI2C_RXFIFO_TRIGGER_LEVEL(1) | HSI2C_TXFIFO_TRIGGER_LEVEL(1),
	       i2c->regs + HSI2C_FIFO_CTL);
	writel(HSI2C_MASTER | (read ? HSI2C_RXCHON : HSI2C_TXCHON),
	       i2c->regs + HSI2C_CTL);
	if (!read) {
		while (phase->transferred < msg->len && phase->transferred < ZUMA_HSI2C_FIFO_LEN) {
			fifo = readl(i2c->regs + HSI2C_FIFO_STATUS);
			if (HSI2C_TX_FIFO_LVL(fifo) != phase->transferred ||
			    fifo & HSI2C_TX_FIFO_FULL || HSI2C_RX_FIFO_LVL(fifo) ||
			    !(fifo & HSI2C_RX_FIFO_EMPTY) ||
			    (!!phase->transferred == !!(fifo & HSI2C_TX_FIFO_EMPTY))) {
				ret = -EIO;
				goto abort;
			}
			if (!time_before(jiffies, xfer->deadline)) {
				ret = -ETIMEDOUT;
				goto abort;
			}
			writel(msg->buf[phase->transferred++], i2c->regs + HSI2C_TX_DATA);
		}
		fifo = readl(i2c->regs + HSI2C_FIFO_STATUS);
		if (HSI2C_TX_FIFO_LVL(fifo) != phase->transferred || fifo & HSI2C_TX_FIFO_EMPTY ||
		    ((fifo & HSI2C_TX_FIFO_FULL) && phase->transferred < ZUMA_HSI2C_FIFO_LEN) ||
		    HSI2C_RX_FIFO_LVL(fifo) || !(fifo & HSI2C_RX_FIFO_EMPTY)) {
			ret = -EIO;
			goto abort;
		}
	}
	exynos5_i2c_clr_pend_irq(i2c);
	interrupts = HSI2C_INT_TRANS_DONE | ZUMA_XFER_ERRORS;
	if (read)
		interrupts |= HSI2C_INT_RX_ALMOSTFULL | HSI2C_INT_TRAILING;
	else if (phase->transferred < msg->len)
		interrupts |= HSI2C_INT_TX_ALMOSTEMPTY;
	automatic = readl(i2c->regs + HSI2C_AUTO_CONF);
	automatic &= ~(GENMASK(15, 0) | HSI2C_READ_WRITE |
		       HSI2C_STOP_AFTER_TRANS | HSI2C_MASTER_RUN);
	automatic |= msg->len;
	if (read)
		automatic |= HSI2C_READ_WRITE;
	if (stop)
		automatic |= HSI2C_STOP_AFTER_TRANS;
	writel(automatic, i2c->regs + HSI2C_AUTO_CONF);
	writel(interrupts, i2c->regs + HSI2C_INT_ENABLE);
	if (readl(i2c->regs + HSI2C_INT_ENABLE) != interrupts) {
		ret = -EIO;
		goto abort;
	}
	if (!time_before(jiffies, xfer->deadline)) {
		ret = -ETIMEDOUT;
		goto abort;
	}
	writel(automatic | HSI2C_MASTER_RUN, i2c->regs + HSI2C_AUTO_CONF);
	readl(i2c->regs + HSI2C_AUTO_CONF);
	spin_unlock_irqrestore(&i2c->lock, flags);
	now = jiffies;
	left = time_before(now, xfer->deadline) ? xfer->deadline - now : 0;
	left = left ? wait_for_completion_timeout(&xfer->complete, left) : 0;
	zuma_hsi2c_xfer_stop(xfer);
	ret = left ? xfer->result : -ETIMEDOUT;
	if (!ret)
		ret = zuma_hsi2c_wait_state(xfer, stop);
	phase->result = ret;
	return ret;
abort:
	spin_unlock_irqrestore(&i2c->lock, flags);
	zuma_hsi2c_xfer_stop(xfer);
	phase->result = ret;
	return ret;
}

static bool zuma_hsi2c_mode_valid(struct exynos5_i2c *i2c)
{
	u32 mode = HSI2C_AUTO_MODE | HSI2C_HS_MODE | HSI2C_10BIT_ADDR_MODE;

	return (readl(i2c->regs + HSI2C_CONF) & mode) == HSI2C_AUTO_MODE &&
	       !(readl(i2c->regs + HSI2C_TIMEOUT) & HSI2C_TIMEOUT_EN);
}

static int zuma_hsi2c_transfer(struct zuma_hsi2c_xfer *xfer,
			       const struct i2c_msg *msgs, int num)
{
	struct exynos5_i2c *i2c;
	struct cpumask affinity;
	unsigned long flags;
	u32 fifo;
	int i, ret, reset;

	if (!xfer || !xfer->i2c || !msgs || num <= 0)
		return -EINVAL;
	if (num > 2)
		return -EOPNOTSUPP;
	for (i = 0; i < num; i++) {
		if (!msgs[i].buf || !msgs[i].len)
			return -EINVAL;
		if (msgs[i].addr < 0x08 || msgs[i].addr > 0x77 ||
		    msgs[i].flags & ~I2C_M_RD ||
		    msgs[i].len > (msgs[i].flags & I2C_M_RD ?
				   ZUMA_HSI2C_MAX_RX : ZUMA_HSI2C_MAX_TX))
			return -EOPNOTSUPP;
	}
	if (num == 2 && (msgs[0].addr != msgs[1].addr ||
			 msgs[0].flags || msgs[1].flags != I2C_M_RD))
		return -EOPNOTSUPP;
	/* Sleepable callers only; never used by the atomic adapter callback. */
	might_sleep();
	i2c = xfer->i2c;
	spin_lock_irqsave(&i2c->lock, flags);
	if (xfer->busy || xfer->poisoned) {
		ret = xfer->busy ? -EBUSY : -EIO;
		spin_unlock_irqrestore(&i2c->lock, flags);
		return ret;
	}
	xfer->busy = true;
	xfer->phase_count = 0;
	for (i = 0; i < 2; i++)
		xfer->phases[i] = (struct zuma_hsi2c_phase) { };
	fifo = readl(i2c->regs + HSI2C_FIFO_STATUS);
	ret = -EIO;
	if (readl(i2c->regs + HSI2C_INT_ENABLE) ||
	    readl(i2c->regs + HSI2C_INT_STATUS) ||
	    readl(i2c->regs + HSI2C_CTL) != HSI2C_MASTER ||
	    !zuma_hsi2c_mode_valid(i2c) ||
	    readl(i2c->regs + HSI2C_AUTO_CONF) & HSI2C_MASTER_RUN ||
	    readl(i2c->regs + HSI2C_TRANS_STATUS) & (HSI2C_MASTER_BUSY | HSI2C_SLAVE_BUSY) ||
	    (fifo & 0x01ff01ff) != 0x01000100 ||
	    (readl(i2c->regs + HSI2C_TIMING_FS1) & 0xff0000) != 0xf00000 ||
	    (readl(i2c->regs + HSI2C_TIMING_FS2) & 0xff) != 0xe0 ||
	    (readl(i2c->regs + HSI2C_TIMING_FS3) & 0xff0000) != 0x3e0000) {
		spin_unlock_irqrestore(&i2c->lock, flags);
		goto restore;
	}
	spin_unlock_irqrestore(&i2c->lock, flags);
	cpumask_copy(&affinity, cpu_online_mask);
	cpumask_clear_cpu(8, &affinity);
	ret = -EINVAL;
	if (cpumask_empty(&affinity))
		goto restore;
	ret = irq_set_affinity(i2c->irq, &affinity);
	if (ret)
		goto restore;
	for (i = 0; i < num; i++) {
		ret = zuma_hsi2c_xfer_phase(xfer, &msgs[i], i, i == num - 1);
		if (ret)
			break;
	}
restore:
	zuma_hsi2c_xfer_stop(xfer);
	reset = exynos5_i2c_reset(i2c);
	zuma_hsi2c_mask(i2c);
	exynos5_i2c_clr_pend_irq(i2c);
	fifo = readl(i2c->regs + HSI2C_FIFO_STATUS);
	if (!reset && (readl(i2c->regs + HSI2C_CTL) != HSI2C_MASTER ||
		       !zuma_hsi2c_mode_valid(i2c) ||
		       readl(i2c->regs + HSI2C_INT_ENABLE) ||
		       readl(i2c->regs + HSI2C_INT_STATUS) ||
		       readl(i2c->regs + HSI2C_AUTO_CONF) & HSI2C_MASTER_RUN ||
		       readl(i2c->regs + HSI2C_TRANS_STATUS) &
		       (HSI2C_MASTER_BUSY | HSI2C_SLAVE_BUSY) ||
		       (fifo & 0x01ff01ff) != 0x01000100))
		reset = -EIO;
	spin_lock_irqsave(&i2c->lock, flags);
	xfer->reset_result = reset;
	if (reset)
		xfer->poisoned = true;
	if (!ret)
		ret = reset ? reset : xfer->poisoned ? -EIO : 0;
	xfer->busy = false;
	spin_unlock_irqrestore(&i2c->lock, flags);
	return ret;
}
#endif
