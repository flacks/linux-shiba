/* SPDX-License-Identifier: GPL-2.0-only */
/* Debug-only, fixed TCPC identity transaction on qualified USI11. */
#ifndef I2C_EXYNOS5_SHIBA_ID_H
#define I2C_EXYNOS5_SHIBA_ID_H

#if IS_ENABLED(CONFIG_SHIBA_HSI2C11_ID_READ)
#include <linux/atomic.h>
#include <linux/cpumask.h>
#include <linux/irq.h>
#include <linux/jiffies.h>

/* Survives a failed platform probe; no probe retry may repeat the write. */
static atomic_t shiba_hsi2c_id_attempted = ATOMIC_INIT(0);

struct shiba_hsi2c_id {
	struct exynos5_i2c *i2c;
	struct completion complete;
	unsigned long deadline;
	u32 phase_irqs[2];
	u32 phase_status[2];
	u32 idle_irqs;
	int result;
	u16 value;
	u8 reg;
	u8 length;
	u8 received;
	bool active;
	bool read;
	bool transfer_done;
	bool tx_submitted;
};

#define SHIBA_ID_FIFO_ERRORS	GENMASK(5, 2)
#define SHIBA_ID_TRANS_ERRORS	GENMASK(11, 8)
#define SHIBA_ID_ERRORS		(SHIBA_ID_FIFO_ERRORS | SHIBA_ID_TRANS_ERRORS)

static irqreturn_t shiba_hsi2c_id_irq(int irq, void *data)
{
	struct shiba_hsi2c_id *id = data;
	struct exynos5_i2c *i2c = id->i2c;
	u32 status, fifo, count, allowed;

	if ((unsigned int)irq != i2c->irq)
		return IRQ_NONE;
	spin_lock(&i2c->lock);
	status = readl(i2c->regs + HSI2C_INT_STATUS);
	writel(status, i2c->regs + HSI2C_INT_STATUS);
	if (!id->active || id->result != -EINPROGRESS) {
		id->idle_irqs++;
		zuma_hsi2c_mask(i2c);
		goto unlock;
	}
	id->phase_irqs[id->read]++;
	id->phase_status[id->read] |= status;
	if (!time_before(jiffies, id->deadline)) {
		id->result = -ETIMEDOUT;
		goto finish;
	}
	/* Raw FIFO-empty status can accompany an enabled completion source. */
	allowed = HSI2C_INT_TRANS_DONE | SHIBA_ID_ERRORS |
		  HSI2C_INT_TX_ALMOSTEMPTY;
	if (id->read)
		allowed |= HSI2C_INT_RX_ALMOSTFULL | HSI2C_INT_TRAILING;
	/* Errors must win over simultaneous DONE or available RX data. */
	if (status & SHIBA_ID_ERRORS) {
		if (status & SHIBA_ID_FIFO_ERRORS)
			id->result = -EIO;
		else if (status & HSI2C_INT_TIMEOUT)
			id->result = -ETIMEDOUT;
		else if (status & HSI2C_INT_TRANS_ABORT)
			id->result = -EAGAIN;
		else
			id->result = -ENXIO;
		goto finish;
	}
	if (!(status & ~HSI2C_INT_TX_ALMOSTEMPTY) || (status & ~allowed)) {
		id->result = -EIO;
		goto finish;
	}
	if (status & HSI2C_INT_TRANS_DONE)
		id->transfer_done = true;
	fifo = readl(i2c->regs + HSI2C_FIFO_STATUS);
	if (id->read) {
		for (;;) {
			count = HSI2C_RX_FIFO_LVL(fifo);
			if (count + id->received > id->length ||
			    (!!count == !!(fifo & HSI2C_RX_FIFO_EMPTY))) {
				id->result = -EIO;
				goto finish;
			}
			if (!count)
				break;
			/* Each pop advances received, bounded by one or two bytes. */
			if (!time_before(jiffies, id->deadline)) {
				id->result = -ETIMEDOUT;
				goto finish;
			}
			id->value |= (readl(i2c->regs + HSI2C_RX_DATA) & 0xff)
				     << (id->received * 8);
			id->received++;
			fifo = readl(i2c->regs + HSI2C_FIFO_STATUS);
		}
		if (!id->transfer_done || id->received != id->length)
			goto unlock;
	} else {
		if (!id->transfer_done)
			goto unlock;
		if (!id->tx_submitted || !(fifo & HSI2C_TX_FIFO_EMPTY) ||
		    HSI2C_TX_FIFO_LVL(fifo) || HSI2C_RX_FIFO_LVL(fifo) ||
		    !(fifo & HSI2C_RX_FIFO_EMPTY)) {
			id->result = -EIO;
			goto finish;
		}
	}
	id->result = 0;
finish:
	zuma_hsi2c_mask(i2c);
	complete(&id->complete);
unlock:
	spin_unlock(&i2c->lock);
	return IRQ_HANDLED;
}

static void shiba_hsi2c_id_stop(struct shiba_hsi2c_id *id)
{
	struct exynos5_i2c *i2c = id->i2c;
	unsigned long flags;

	spin_lock_irqsave(&i2c->lock, flags);
	zuma_hsi2c_mask(i2c);
	exynos5_i2c_clr_pend_irq(i2c);
	spin_unlock_irqrestore(&i2c->lock, flags);
	synchronize_irq(i2c->irq);
	/* No handler can still access the phase being retired. */
	spin_lock_irqsave(&i2c->lock, flags);
	id->active = false;
	spin_unlock_irqrestore(&i2c->lock, flags);
}

static int shiba_hsi2c_id_phase(struct shiba_hsi2c_id *id, bool read)
{
	struct exynos5_i2c *i2c = id->i2c;
	unsigned long flags, left, now;
	u32 address, automatic, interrupts;
	int ret;

	reinit_completion(&id->complete);
	id->deadline = jiffies + msecs_to_jiffies(100);
	spin_lock_irqsave(&i2c->lock, flags);
	if (id->idle_irqs) {
		spin_unlock_irqrestore(&i2c->lock, flags);
		return -EIO;
	}
	id->read = read;
	id->transfer_done = false;
	id->received = 0;
	id->value = 0;
	id->result = -EINPROGRESS;
	id->active = true;
	address = readl(i2c->regs + HSI2C_ADDR);
	address &= ~(GENMASK(19, 0) | GENMASK(31, 24));
	address |= HSI2C_MASTER_ID(7) | HSI2C_SLV_ADDR_MAS(0x25);
	writel(address, i2c->regs + HSI2C_ADDR);
	writel(HSI2C_RXFIFO_EN | HSI2C_TXFIFO_EN |
	       HSI2C_RXFIFO_TRIGGER_LEVEL(1) | HSI2C_TXFIFO_TRIGGER_LEVEL(1),
	       i2c->regs + HSI2C_FIFO_CTL);
	writel(HSI2C_MASTER | (read ? HSI2C_RXCHON : HSI2C_TXCHON),
	       i2c->regs + HSI2C_CTL);
	if (!read) {
		/* Only the identity register pointer, never a peripheral value. */
		writel(id->reg, i2c->regs + HSI2C_TX_DATA);
		id->tx_submitted = true;
	}
	exynos5_i2c_clr_pend_irq(i2c);
	interrupts = HSI2C_INT_TRANS_DONE | SHIBA_ID_ERRORS;
	if (read)
		interrupts |= HSI2C_INT_RX_ALMOSTFULL | HSI2C_INT_TRAILING;
	automatic = readl(i2c->regs + HSI2C_AUTO_CONF);
	automatic &= ~(GENMASK(15, 0) | HSI2C_READ_WRITE |
		       HSI2C_STOP_AFTER_TRANS | HSI2C_MASTER_RUN);
	automatic |= read ? id->length : 1;
	if (read)
		automatic |= HSI2C_READ_WRITE | HSI2C_STOP_AFTER_TRANS;
	writel(automatic, i2c->regs + HSI2C_AUTO_CONF);
	writel(interrupts, i2c->regs + HSI2C_INT_ENABLE);
	if (readl(i2c->regs + HSI2C_INT_ENABLE) != interrupts) {
		spin_unlock_irqrestore(&i2c->lock, flags);
		shiba_hsi2c_id_stop(id);
		return -EIO;
	}
	if (!time_before(jiffies, id->deadline)) {
		spin_unlock_irqrestore(&i2c->lock, flags);
		shiba_hsi2c_id_stop(id);
		return -ETIMEDOUT;
	}
	writel(automatic | HSI2C_MASTER_RUN, i2c->regs + HSI2C_AUTO_CONF);
	readl(i2c->regs + HSI2C_AUTO_CONF);
	spin_unlock_irqrestore(&i2c->lock, flags);
	now = jiffies;
	left = time_before(now, id->deadline) ? id->deadline - now : 0;
	left = left ? wait_for_completion_timeout(&id->complete, left) : 0;
	shiba_hsi2c_id_stop(id);
	ret = left ? id->result : -ETIMEDOUT;
	dev_info(i2c->dev, "%s phase=%s result=%d irqs=%u status=%08x done=%u data=%u\n",
		 id->length == 2 ? "rev-read" : "id-read", read ? "rx" : "tx",
		 ret, id->phase_irqs[read], id->phase_status[read],
		 id->transfer_done, id->received);
	return ret;
}

static int shiba_hsi2c_id_wait_state(struct shiba_hsi2c_id *id, bool stop)
{
	u32 state;

	/* Zuma clock stretching uses INIT=1, including before repeated START. */
	/* State/STOP settling consumes this phase's remaining budget. */
	while (time_before(jiffies, id->deadline)) {
		state = readl(id->i2c->regs + HSI2C_TRANS_STATUS);
		if ((state & HSI2C_MASTER_ST_MASK) == 1 &&
		    (!stop || !(state & HSI2C_MASTER_BUSY)))
			return 0;
		usleep_range(50, 100);
	}
	return -ETIMEDOUT;
}

static bool shiba_hsi2c_id_mode_valid(struct exynos5_i2c *i2c)
{
	u32 mode = HSI2C_AUTO_MODE | HSI2C_HS_MODE | HSI2C_10BIT_ADDR_MODE;

	return (readl(i2c->regs + HSI2C_CONF) & mode) == HSI2C_AUTO_MODE &&
	       !(readl(i2c->regs + HSI2C_TIMEOUT) & HSI2C_TIMEOUT_EN);
}

static int shiba_hsi2c_read_identity(struct shiba_hsi2c_id *id)
{
	struct exynos5_i2c *i2c = id->i2c;
	struct cpumask affinity;
	unsigned long flags;
	u32 fifo;
	int ret, reset;

	if (atomic_cmpxchg(&shiba_hsi2c_id_attempted, 0, 1))
		return -EALREADY;
	id->reg = IS_ENABLED(CONFIG_SHIBA_HSI2C11_REV_READ) ? 0x04 : 0x02;
	id->length = IS_ENABLED(CONFIG_SHIBA_HSI2C11_REV_READ) ? 2 : 1;
	ret = -EIO;
	spin_lock_irqsave(&i2c->lock, flags);
	fifo = readl(i2c->regs + HSI2C_FIFO_STATUS);
	if (readl(i2c->regs + HSI2C_INT_ENABLE) ||
	    readl(i2c->regs + HSI2C_INT_STATUS) ||
	    readl(i2c->regs + HSI2C_CTL) != HSI2C_MASTER ||
	    !shiba_hsi2c_id_mode_valid(i2c) ||
	    (readl(i2c->regs + HSI2C_AUTO_CONF) & HSI2C_MASTER_RUN) ||
	    (readl(i2c->regs + HSI2C_TRANS_STATUS) &
	     (HSI2C_MASTER_BUSY | HSI2C_SLAVE_BUSY)) ||
	    (fifo & 0x01ff01ff) != 0x01000100 || id->idle_irqs ||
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
	ret = shiba_hsi2c_id_phase(id, false);
	if (!ret)
		ret = shiba_hsi2c_id_wait_state(id, false);
	if (!ret)
		ret = shiba_hsi2c_id_phase(id, true);
	if (!ret)
		ret = shiba_hsi2c_id_wait_state(id, true);
	if (!ret && id->length == 1 && id->value != 0x59 && id->value != 0x79)
		ret = -ENODEV;
restore:
	shiba_hsi2c_id_stop(id);
	reset = exynos5_i2c_reset(i2c);
	zuma_hsi2c_mask(i2c);
	exynos5_i2c_clr_pend_irq(i2c);
	fifo = readl(i2c->regs + HSI2C_FIFO_STATUS);
	if (!reset && (readl(i2c->regs + HSI2C_CTL) != HSI2C_MASTER ||
		       !shiba_hsi2c_id_mode_valid(i2c) ||
		       readl(i2c->regs + HSI2C_INT_ENABLE) ||
		       readl(i2c->regs + HSI2C_INT_STATUS) ||
		       (readl(i2c->regs + HSI2C_AUTO_CONF) & HSI2C_MASTER_RUN) ||
		       (readl(i2c->regs + HSI2C_TRANS_STATUS) &
			(HSI2C_MASTER_BUSY | HSI2C_SLAVE_BUSY)) ||
		       (fifo & 0x01ff01ff) != 0x01000100))
		reset = -EIO;
	if (!ret && id->idle_irqs)
		ret = -EIO;
	if (!ret)
		ret = reset;
	if (id->length == 2)
		dev_info(i2c->dev,
			 "rev-read addr=25 reg=04 value=%04x bytes=%u valid=%u result=%d reset=%d write_irqs=%u read_irqs=%u idle_irqs=%u\n",
			 id->value, id->received, id->received == id->length,
			 ret, reset, id->phase_irqs[0], id->phase_irqs[1], id->idle_irqs);
	else
		dev_info(i2c->dev,
			 "id-read addr=25 reg=02 value=%02x valid=%u result=%d reset=%d write_irqs=%u read_irqs=%u idle_irqs=%u\n",
			 id->value, id->received == id->length, ret, reset,
			 id->phase_irqs[0], id->phase_irqs[1], id->idle_irqs);
	return ret;
}
#endif
#endif
