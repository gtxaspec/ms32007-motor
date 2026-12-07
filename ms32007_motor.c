// SPDX-License-Identifier: GPL-2.0
/*
 * MS32006/MS32007 pan/tilt stepper + IR-cut driver (I2C). Exposes the
 * /dev/motor ioctl ABI of the SDK motor modules so thingino-motors needs no
 * changes, and /dev/ms32007_ir_cut for the ircut script.
 *
 * Register map: the Ingenic SDK sample_motor_i2c driver, the vendor
 * motor_driver.ko of a Dekco DC5L, and the HT7520A/SC7500 datasheets, which
 * share the register table. See README.md.
 *
 * Talks to the adapter directly instead of binding as an I2C client, so the
 * same source builds on the vendor 3.10 kernel and on 7.x.
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/slab.h>

static int i2c_bus = 2;
module_param(i2c_bus, int, 0444);
MODULE_PARM_DESC(i2c_bus, "SoC I2C adapter number");

static int i2c_addr = 0x10;
module_param(i2c_addr, int, 0444);
MODULE_PARM_DESC(i2c_addr, "7-bit chip address (0x10, or 0x18 with ADDR0 high)");

static int internal_clk = 1;
module_param(internal_clk, int, 0444);
MODULE_PARM_DESC(internal_clk, "1 = internal oscillator (MS32007), 0 = FCLK pin (MS32006)");

static int fclk = 24000000;
module_param(fclk, int, 0444);
MODULE_PARM_DESC(fclk, "Chip clock in Hz, used to turn a speed into a step period");

static int hmaxstep = 4000;
module_param(hmaxstep, int, 0644);
MODULE_PARM_DESC(hmaxstep, "Pan travel in steps");

static int vmaxstep = 2000;
module_param(vmaxstep, int, 0644);
MODULE_PARM_DESC(vmaxstep, "Tilt travel in steps");

/* names match the SPI motor driver, which thingino's S59motor feeds them to */
static int invert_x;
module_param(invert_x, int, 0644);
MODULE_PARM_DESC(invert_x, "1 = invert pan direction");

static int invert_y;
module_param(invert_y, int, 0644);
MODULE_PARM_DESC(invert_y, "1 = invert tilt direction");

static int pan_channel;
module_param(pan_channel, int, 0444);
MODULE_PARM_DESC(pan_channel, "Chip channel that drives pan: 0 = A (OUT1/2), 1 = B (OUT3/4)");

/* One thingino step is one chip pulse: a half step by default, as one phase
 * of the SDK GPIO driver, whose step counts camera profiles carry.
 */
static int half_step = 1;
module_param(half_step, int, 0444);
MODULE_PARM_DESC(half_step, "1 = 1-2 phase (one step is a half step, the vendor default), 0 = full step");

static int five_wire;
module_param(five_wire, int, 0444);
MODULE_PARM_DESC(five_wire, "1 = four-phase five-wire motors, 0 = two-phase four-wire");

static int poll_ms = 50;
module_param(poll_ms, int, 0644);
MODULE_PARM_DESC(poll_ms, "Status poll period used to detect the end of a move");

/* Accepted for motors-daemon compatibility; moves are never pre-clamped
 * because the daemon homes by driving into the end stops.
 */
static int nolimits;
module_param(nolimits, int, 0644);
static int debug;
module_param(debug, int, 0644);

static int ircut_day = 1;
module_param(ircut_day, int, 0644);
MODULE_PARM_DESC(ircut_day, "DC_CT value that puts the IR-cut filter in (1 forward, 2 reverse)");

static int ircut_pulse_ms = 200;
module_param(ircut_pulse_ms, int, 0644);

/* ioctl ABI shared with the SDK motor modules */
#define MOTOR_STOP		0x1
#define MOTOR_RESET		0x2
#define MOTOR_MOVE		0x3
#define MOTOR_GET_STATUS	0x4
#define MOTOR_SPEED		0x5
#define MOTOR_GOBACK		0x6
#define MOTOR_CRUISE		0x7
#define MOTOR_SPEED_AXIS	0x8

#define MOTOR_MAX_SPEED		2000
#define MOTOR_DEF_SPEED		900
#define MOTOR_MIN_SPEED		1

struct motor_message {
	int x;
	int y;
	int status;		/* 0 stopped, 1 running */
	int speed;
	unsigned int x_max_steps;
	unsigned int y_max_steps;
};

struct motors_steps {
	int x;
	int y;
};

struct motor_reset_data {
	unsigned int x_max_steps;
	unsigned int y_max_steps;
	unsigned int x_cur_step;
	unsigned int y_cur_step;
};

struct motor_axis_speed {
	int x_speed;
	int y_speed;
};

/* chip registers */
#define REG_CTRL		0x00
#define CTRL_RUN		0x01	/* 0: all registers reset, HiZ */
#define CTRL_PAUSE_B		0x02
#define CTRL_PAUSE_A		0x04
#define CTRL_FIVE_WIRE		0x80
#define REG_CYCLE_LO(c)		((c) ? 0x05 : 0x01)
#define REG_CYCLE_HI(c)		((c) ? 0x06 : 0x02)
#define CYCLE_HALF		0x80	/* MODE = 10: 1-2 phase */
#define CYCLE_MIN		32	/* vendor floor; below 8 = no motion */
#define CYCLE_MAX		16383
#define REG_PULSE_LO(c)		((c) ? 0x07 : 0x03)
#define REG_PULSE_HI(c)		((c) ? 0x08 : 0x04)
#define PULSE_EN		0x80	/* 0: HiZ, pending steps dropped */
#define PULSE_CCW		0x40
#define PULSE_MAX		4095
#define REG_START		0x09
#define START(c)		((c) ? 0x40 : 0x80)
#define DC_CT_MASK		0x0c
#define DC_CT_SHIFT		2
#define REG_STATUS(c)		((c) ? 0x0d : 0x0b)
#define STATUS_WORK		0x10
#define STATUS_STEPS_HI		0x0f
#define REG_CLKSEL		0x0f	/* 1: internal oscillator (MS32007) */

#define MIN_MOVE		1

enum { AX_PAN, AX_TILT, NAXES };

struct axis {
	int ch;			/* chip channel, 0 = A, 1 = B */
	int pos;		/* thingino frame, 0..max */
	int maxpos;
	bool busy;
	int sign;		/* +1 / -1 of the running move */
	int left;		/* steps to issue after the current command */
	int done;		/* steps of earlier commands of this move */
	int cmd;		/* pulses in the current command */
	int speed;
	int idle;		/* polls with WORK clear */
};

struct ms32007 {
	struct i2c_adapter *adap;
	struct mutex lock;		/* axes + chip writes */
	struct mutex i2c_lock;
	struct delayed_work poll;
	wait_queue_head_t idle_wq;
	struct axis ax[NAXES];
	int speed;
	bool opened;
	struct miscdevice motor_misc;
	struct miscdevice ir_misc;
	int ir_state;
	struct mutex ir_lock;
};

static struct ms32007 *g;

static int ms_write(u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg m = {
		.addr = i2c_addr, .flags = 0, .len = 2, .buf = buf,
	};
	int ret;

	mutex_lock(&g->i2c_lock);
	ret = i2c_transfer(g->adap, &m, 1);
	mutex_unlock(&g->i2c_lock);
	return ret == 1 ? 0 : (ret < 0 ? ret : -EIO);
}

static int ms_read(u8 reg, u8 *val)
{
	struct i2c_msg m[2] = {
		{ .addr = i2c_addr, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = i2c_addr, .flags = I2C_M_RD, .len = 1, .buf = val },
	};
	int ret;

	mutex_lock(&g->i2c_lock);
	ret = i2c_transfer(g->adap, m, 2);
	mutex_unlock(&g->i2c_lock);
	return ret == 2 ? 0 : (ret < 0 ? ret : -EIO);
}

static int ms_update(u8 reg, u8 mask, u8 val)
{
	u8 v;
	int ret = ms_read(reg, &v);

	if (ret)
		return ret;
	return ms_write(reg, (v & ~mask) | (val & mask));
}

/* Status of a channel: WORK and the pulses its current command has run. */
static int ch_status(int ch, bool *work, int *ran)
{
	u8 hi, lo;
	int ret = ms_read(REG_STATUS(ch), &hi);

	if (!ret)
		ret = ms_read(REG_STATUS(ch) + 1, &lo);
	if (ret)
		return ret;
	*work = hi & STATUS_WORK;
	*ran = (hi & STATUS_STEPS_HI) << 8 | lo;
	return 0;
}

/* speed is steps per second, as in the SDK GPIO driver; the chip runs at
 * fclk / (CYCLE * 128) pulses per second
 */
static u16 speed_cycle(int speed)
{
	unsigned long cyc = fclk / 128 / max(speed, 1);

	return clamp_t(unsigned long, cyc, CYCLE_MIN, CYCLE_MAX);
}

static int axis_dir_ccw(int idx, int sign)
{
	int invert = idx == AX_PAN ? invert_x : invert_y;

	return (sign < 0) ^ !!invert;
}

/* Load one command of up to PULSE_MAX pulses and start it. lock held. */
static int axis_issue(int idx)
{
	struct axis *a = &g->ax[idx];
	int n = min(a->left, PULSE_MAX);
	u16 cyc = speed_cycle(a->speed ? a->speed : g->speed);
	u8 hi = PULSE_EN | (axis_dir_ccw(idx, a->sign) ? PULSE_CCW : 0) |
		((n >> 8) & 0x0f);
	int ret;

	ret = ms_write(REG_CYCLE_LO(a->ch), cyc & 0xff);
	if (!ret)
		ret = ms_write(REG_CYCLE_HI(a->ch),
			       (half_step ? CYCLE_HALF : 0) |
			       ((cyc >> 8) & 0x3f));
	if (!ret)
		ret = ms_write(REG_PULSE_LO(a->ch), n & 0xff);
	if (!ret)
		ret = ms_write(REG_PULSE_HI(a->ch), hi);
	if (!ret)
		ret = ms_update(REG_START, START(a->ch), START(a->ch));
	if (ret)
		return ret;
	a->cmd = n;
	a->left -= n;
	a->idle = 0;
	return 0;
}

/* Drop the channel's pending steps: pause, clear EN, release the pause. */
static int ch_halt(int ch)
{
	u8 pause = ch ? CTRL_PAUSE_B : CTRL_PAUSE_A;
	int ret = ms_update(REG_CTRL, pause, pause);

	if (!ret)
		ret = ms_write(REG_PULSE_HI(ch), 0);
	if (!ret)
		ret = ms_update(REG_CTRL, pause, 0);
	return ret;
}

static int clamp_pos(struct axis *a, int v)
{
	if (v < 0)
		return 0;
	if (v > a->maxpos)
		return a->maxpos;
	return v;
}

static bool any_busy(void)
{
	return g->ax[AX_PAN].busy || g->ax[AX_TILT].busy;
}

static void sync_limits(void)
{
	g->ax[AX_PAN].maxpos = hmaxstep;
	g->ax[AX_TILT].maxpos = vmaxstep;
}

/* lock held. @natural: the command ran out, trust the commanded count. */
static void axis_finish(struct axis *a, bool natural)
{
	int moved = a->done + a->cmd;

	if (!natural) {
		bool work;
		int ran;

		/* read before the halt: a pause makes the count read 0 */
		if (!ch_status(a->ch, &work, &ran))
			moved = a->done + min(ran, a->cmd);
		else
			moved = a->done;
		ch_halt(a->ch);
	}
	a->pos = clamp_pos(a, a->pos + a->sign * moved);
	a->busy = false;
	a->left = a->done = a->cmd = 0;
}

static void poll_fn(struct work_struct *w)
{
	int i;

	mutex_lock(&g->lock);
	for (i = 0; i < NAXES; i++) {
		struct axis *a = &g->ax[i];
		bool work;
		int ran;

		if (!a->busy)
			continue;
		if (ch_status(a->ch, &work, &ran)) {
			axis_finish(a, false);
			continue;
		}
		if (work) {
			a->idle = 0;
			continue;
		}
		/* WORK can lag the START write by a poll; wait for two */
		if (++a->idle < 2)
			continue;
		if (a->left > 0) {
			a->done += a->cmd;
			if (axis_issue(i))
				axis_finish(a, false);
			continue;
		}
		axis_finish(a, true);
	}
	if (any_busy())
		schedule_delayed_work(&g->poll, msecs_to_jiffies(poll_ms));
	else
		wake_up_all(&g->idle_wq);
	mutex_unlock(&g->lock);
}

/* lock held */
static int axis_move(int idx, int delta)
{
	struct axis *a = &g->ax[idx];
	int n = abs(delta), ret;

	if (n < MIN_MOVE)
		return 0;
	if (n > a->maxpos)
		n = a->maxpos;
	if (a->busy)
		axis_finish(a, false);

	a->sign = delta > 0 ? 1 : -1;
	a->left = n;
	a->done = 0;
	ret = axis_issue(idx);
	if (ret) {
		ch_halt(a->ch);
		a->left = 0;
		return ret;
	}
	a->busy = true;
	return 0;
}

static long do_move(int dx, int dy)
{
	long ret = 0;

	mutex_lock(&g->lock);
	sync_limits();
	if (dx)
		ret = axis_move(AX_PAN, dx);
	if (!ret && dy)
		ret = axis_move(AX_TILT, dy);
	if (any_busy())
		mod_delayed_work(system_wq, &g->poll,
				 msecs_to_jiffies(poll_ms));
	mutex_unlock(&g->lock);
	return ret;
}

static void do_stop(void)
{
	int i;

	mutex_lock(&g->lock);
	for (i = 0; i < NAXES; i++)
		if (g->ax[i].busy)
			axis_finish(&g->ax[i], false);
	wake_up_all(&g->idle_wq);
	mutex_unlock(&g->lock);
}

static long wait_idle(unsigned int timeout_ms)
{
	long r = wait_event_interruptible_timeout(g->idle_wq, !any_busy(),
						  msecs_to_jiffies(timeout_ms));

	if (r == 0)
		return -ETIMEDOUT;
	return r < 0 ? r : 0;
}

static long do_goback(void)
{
	return do_move(g->ax[AX_PAN].maxpos / 2 - g->ax[AX_PAN].pos,
		       g->ax[AX_TILT].maxpos / 2 - g->ax[AX_TILT].pos);
}

static long do_reset(struct motor_reset_data *r)
{
	long ret;

	if (r->x_max_steps && r->y_max_steps &&
	    r->x_cur_step <= r->x_max_steps &&
	    r->y_cur_step <= r->y_max_steps) {
		mutex_lock(&g->lock);
		hmaxstep = r->x_max_steps;
		vmaxstep = r->y_max_steps;
		sync_limits();
		g->ax[AX_PAN].pos = r->x_cur_step;
		g->ax[AX_TILT].pos = r->y_cur_step;
		mutex_unlock(&g->lock);
	} else {
		/* drive both axes into the low end stop, then call it zero */
		mutex_lock(&g->lock);
		sync_limits();
		mutex_unlock(&g->lock);
		ret = do_move(-g->ax[AX_PAN].maxpos, -g->ax[AX_TILT].maxpos);
		if (!ret)
			ret = wait_idle(120000);
		if (ret)
			return ret;
		mutex_lock(&g->lock);
		g->ax[AX_PAN].pos = 0;
		g->ax[AX_TILT].pos = 0;
		mutex_unlock(&g->lock);
	}
	ret = do_goback();
	if (!ret)
		ret = wait_idle(120000);
	if (ret)
		return ret;
	r->x_max_steps = g->ax[AX_PAN].maxpos;
	r->y_max_steps = g->ax[AX_TILT].maxpos;
	r->x_cur_step = g->ax[AX_PAN].pos;
	r->y_cur_step = g->ax[AX_TILT].pos;
	return 0;
}

static int clamp_speed(int s)
{
	return clamp(s, MOTOR_MIN_SPEED, MOTOR_MAX_SPEED);
}

static long motor_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	void __user *u = (void __user *)arg;
	long ret = 0;

	switch (cmd) {
	case MOTOR_STOP:
		do_stop();
		break;
	case MOTOR_RESET: {
		struct motor_reset_data r;

		if (!arg)
			return -EPERM;
		if (copy_from_user(&r, u, sizeof(r)))
			return -EFAULT;
		ret = do_reset(&r);
		if (!ret && copy_to_user(u, &r, sizeof(r)))
			return -EFAULT;
		break;
	}
	case MOTOR_MOVE: {
		struct motors_steps s;

		if (copy_from_user(&s, u, sizeof(s)))
			return -EFAULT;
		ret = do_move(s.x, s.y);
		break;
	}
	case MOTOR_GET_STATUS: {
		struct motor_message m;

		mutex_lock(&g->lock);
		sync_limits();
		m.x = g->ax[AX_PAN].pos;
		m.y = g->ax[AX_TILT].pos;
		m.status = any_busy();
		m.speed = g->speed;
		m.x_max_steps = g->ax[AX_PAN].maxpos;
		m.y_max_steps = g->ax[AX_TILT].maxpos;
		mutex_unlock(&g->lock);
		if (copy_to_user(u, &m, sizeof(m)))
			return -EFAULT;
		break;
	}
	case MOTOR_SPEED: {
		int s;

		if (get_user(s, (int __user *)u))
			return -EFAULT;
		mutex_lock(&g->lock);
		g->speed = clamp_speed(s);
		g->ax[AX_PAN].speed = g->ax[AX_TILT].speed = 0;
		mutex_unlock(&g->lock);
		break;
	}
	case MOTOR_SPEED_AXIS: {
		struct motor_axis_speed s;

		if (copy_from_user(&s, u, sizeof(s)))
			return -EFAULT;
		mutex_lock(&g->lock);
		g->ax[AX_PAN].speed = clamp_speed(s.x_speed);
		g->ax[AX_TILT].speed = clamp_speed(s.y_speed);
		mutex_unlock(&g->lock);
		break;
	}
	case MOTOR_GOBACK:
		ret = do_goback();
		break;
	default:
		return -EINVAL;
	}
	return ret;
}

static int motor_open(struct inode *i, struct file *f)
{
	int ret = 0;

	mutex_lock(&g->lock);
	if (g->opened)
		ret = -EBUSY;
	else
		g->opened = true;
	mutex_unlock(&g->lock);
	return ret;
}

static int motor_release(struct inode *i, struct file *f)
{
	do_stop();
	mutex_lock(&g->lock);
	g->opened = false;
	mutex_unlock(&g->lock);
	return 0;
}

static const struct file_operations motor_fops = {
	.owner = THIS_MODULE,
	.open = motor_open,
	.release = motor_release,
	.unlocked_ioctl = motor_ioctl,
};

/* IR-cut on the DC channel (OUT5A/OUT5B): pulse one way, then HiZ. */
static int ircut_set(int day)
{
	int dir = day ? ircut_day : 3 - ircut_day;
	int ret;

	if (ircut_day != 1 && ircut_day != 2)
		return -EINVAL;
	mutex_lock(&g->ir_lock);
	ret = ms_update(REG_START, DC_CT_MASK, dir << DC_CT_SHIFT);
	if (!ret) {
		msleep(ircut_pulse_ms);
		ret = ms_update(REG_START, DC_CT_MASK, 0);
	}
	if (!ret)
		g->ir_state = day;
	mutex_unlock(&g->ir_lock);
	return ret;
}

/* "1" = day (filter in), "0" = night (filter out), as the ircut script */
static ssize_t ir_write(struct file *f, const char __user *ubuf, size_t len,
			loff_t *off)
{
	char c;
	int ret;

	if (!len)
		return 0;
	if (get_user(c, ubuf))
		return -EFAULT;
	if (c != '0' && c != '1')
		return -EINVAL;
	ret = ircut_set(c == '1');
	return ret ? ret : len;
}

static ssize_t ir_read(struct file *f, char __user *ubuf, size_t len,
		       loff_t *off)
{
	char c[2] = { g->ir_state < 0 ? '?' : '0' + g->ir_state, '\n' };

	if (*off >= 2)
		return 0;
	if (len < 2)
		return -EINVAL;
	if (copy_to_user(ubuf, c, 2))
		return -EFAULT;
	*off = 2;
	return 2;
}

static const struct file_operations ir_fops = {
	.owner = THIS_MODULE,
	.write = ir_write,
	.read = ir_read,
};

static int chip_init(void)
{
	u8 ctrl = CTRL_RUN | (five_wire ? CTRL_FIVE_WIRE : 0);
	int ret;

	/* RUN=0 resets every register; it must be 1 before anything else */
	ret = ms_write(REG_CTRL, 0);
	if (!ret)
		ret = ms_write(REG_CTRL, ctrl);
	if (!ret && internal_clk)
		ret = ms_write(REG_CLKSEL, 1);
	return ret;
}

static int __init ms32007_init(void)
{
	int ret;

	g = kzalloc(sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	mutex_init(&g->lock);
	mutex_init(&g->i2c_lock);
	mutex_init(&g->ir_lock);
	init_waitqueue_head(&g->idle_wq);
	INIT_DELAYED_WORK(&g->poll, poll_fn);
	g->speed = MOTOR_DEF_SPEED;
	g->ir_state = -1;
	g->ax[AX_PAN].ch = pan_channel ? 1 : 0;
	g->ax[AX_TILT].ch = pan_channel ? 0 : 1;
	g->ax[AX_PAN].pos = hmaxstep / 2;
	g->ax[AX_TILT].pos = vmaxstep / 2;
	sync_limits();

	g->adap = i2c_get_adapter(i2c_bus);
	if (!g->adap) {
		pr_err("ms32007: no I2C adapter %d\n", i2c_bus);
		ret = -ENODEV;
		goto err_free;
	}
	ret = chip_init();
	if (ret) {
		pr_err("ms32007: no answer at %d-%04x (%d)\n", i2c_bus,
		       i2c_addr, ret);
		ret = -ENODEV;
		goto err_adap;
	}

	g->motor_misc.minor = MISC_DYNAMIC_MINOR;
	g->motor_misc.name = "motor";
	g->motor_misc.fops = &motor_fops;
	ret = misc_register(&g->motor_misc);
	if (ret)
		goto err_adap;
	g->ir_misc.minor = MISC_DYNAMIC_MINOR;
	g->ir_misc.name = "ms32007_ir_cut";
	g->ir_misc.fops = &ir_fops;
	ret = misc_register(&g->ir_misc);
	if (ret)
		goto err_motor;
	pr_info("ms32007: %d-%04x, pan %d tilt %d steps\n", i2c_bus, i2c_addr,
		hmaxstep, vmaxstep);
	return 0;

err_motor:
	misc_deregister(&g->motor_misc);
err_adap:
	ms_write(REG_CTRL, 0);
	i2c_put_adapter(g->adap);
err_free:
	kfree(g);
	return ret;
}

static void __exit ms32007_exit(void)
{
	misc_deregister(&g->ir_misc);
	misc_deregister(&g->motor_misc);
	do_stop();
	cancel_delayed_work_sync(&g->poll);
	ms_write(REG_CTRL, 0);
	i2c_put_adapter(g->adap);
	kfree(g);
}

module_init(ms32007_init);
module_exit(ms32007_exit);
MODULE_DESCRIPTION("MS32006/MS32007 pan/tilt stepper and IR-cut driver");
MODULE_LICENSE("GPL");
