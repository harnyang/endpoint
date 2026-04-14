#include <linux/ata.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/completion.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/kfifo.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/libata.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/rpmsg.h>
#include <linux/rpmsg/rockchip_rpmsg.h>
#include <linux/sched.h>
#include <linux/sched/rt.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/task_work.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include "iic_data_common.h"

#define MS5351A_LRCLK 0
#define MS5351A_SCLK  1
#define MS5351A_MCLK  2

#define MS5351B_SCLK  0
#define MS5351B_LRCLK 1
#define MS5351B_MCLK  2

#define SI5351A_ADDR 0x60
#define MCP47_ADDR   0x62
#define SI5351B_ADDR 0x60

#define SI5351A_FIFO_SIZE 128
#define MCP47_FIFO_SIZE   128
#define RPMSG_RX_FIFO_SIZE 256

#define VC_VALUE_DISTANCE 2
#define VCXO_WAIT_TIMEOUT 100

#define RPMSG_ACTIVITY_BLINK_MS 20
#define SI5351A_RPMSG_INIT_MSG "si5351a-linux-ready"

enum {
	SAMPLERATE_48K = 0,
	SAMPLERATE_44_1K,
	SAMPLERATE_96K,
	SAMPLERATE_88_2K,
	SAMPLERATE_MAX,
};

typedef struct iic_fifo {
	struct kfifo fifo;
	spinlock_t lock;
	wait_queue_head_t read_waitq;
	wait_queue_head_t write_waitq;
	atomic_t reader_count;
	atomic_t writer_count;
	size_t max_size;
	atomic_t shutdown;
	char namep[48];
} iic_fifo_t;

struct Si5351B_VCXO_data {
	struct task_struct *ADC_value_get_task;
	unsigned char adc_running;
	uint16_t vc_value;
	uint16_t vc_value_pre;
	struct mutex lock;
	wait_queue_head_t wait_queue;
};

static struct task_struct *si5351a_rpmsg_worker_task;
static iic_fifo_t *MCP_fifo;
static iic_fifo_t *rpmsg_rx_fifo;

struct si5351a_rpmsg_info {
	int rx_count;
	u32 master_ept_id;
	u32 remote_ept_id;
	bool handshake_sent;
};

static struct i2c_client *si5351a_client;
static struct gpio_desc *rpmsg_activity_gpio;
static struct completion si5351a_client_probe;

static struct rpmsg_device *si5351a_rpmsg_dev;
static DEFINE_MUTEX(si5351a_rpmsg_lock);

static struct work_struct rpmsg_activity_on_work;
static struct delayed_work rpmsg_activity_off_work;

static uint16_t VC_INIT = 122;
static uint32_t PLLB_integer;
static uint32_t PLLB_numerator;
static uint32_t PLLB_denominator;
static uint32_t PLLB_integer_to_numerator;
static uint8_t cur_samplerate;

static struct Si5351B_VCXO_data VCXO_data = {
	.ADC_value_get_task = NULL,
	.adc_running = 0,
	.vc_value = 0,
	.vc_value_pre = 122,
	.lock = __MUTEX_INITIALIZER(VCXO_data.lock),
	.wait_queue = __WAIT_QUEUE_HEAD_INITIALIZER(VCXO_data.wait_queue),
};

static uint32_t SAMPLERATE_PLLB_integer_27M[SAMPLERATE_MAX] = {3332, 3448, 3216, 3555};
static uint32_t SAMPLERATE_PLLB_integer_25M[SAMPLERATE_MAX] = {3640, 3765, 3514, 3881};
static uint32_t SAMPLERATE_PLLB_numerator_25M[SAMPLERATE_MAX] = {360960, 403648, 531840, 9152};
static uint32_t SAMPLERATE_PLLB_denominator_25M[SAMPLERATE_MAX] = {1000000, 1000000, 1000000, 1000000};
static uint32_t SAMPLERATE_NUMERATOR_CTRL_VAL_25M[SAMPLERATE_MAX] = {8305, 8555, 8053, 8786};

static int si5351a_write_reg_byte(u8 reg, u8 value);
static void SI5351B_to_SI5351A_func(uint8_t reg, uint8_t value);

static inline int IIC_write_byte(u8 __maybe_unused dev_addr, u8 reg, u8 value)
{
	return si5351a_write_reg_byte(reg, value);
}

static iic_fifo_t *iic_fifo_init(char *namep, size_t max_size)
{
	int ret;
	iic_fifo_t *fifo;

	if (!namep || !max_size)
		return ERR_PTR(-EINVAL);

	fifo = kzalloc(sizeof(*fifo), GFP_KERNEL);
	if (!fifo)
		return ERR_PTR(-ENOMEM);

	snprintf(fifo->namep, sizeof(fifo->namep), "%s", namep);
	atomic_set(&fifo->shutdown, 0);
	spin_lock_init(&fifo->lock);
	init_waitqueue_head(&fifo->read_waitq);
	init_waitqueue_head(&fifo->write_waitq);
	atomic_set(&fifo->reader_count, 0);
	atomic_set(&fifo->writer_count, 0);
	fifo->max_size = max_size;

	ret = kfifo_alloc(&fifo->fifo, max_size * sizeof(iic_data_t), GFP_KERNEL);
	if (ret) {
		kfree(fifo);
		return ERR_PTR(ret);
	}

	pr_info("iic_fifo_init: %s, %zu\n", fifo->namep, fifo->max_size);
	return fifo;
}

#define FIFO_DESTROY_WAITED_MAX_TIMES 5000
#define FIFO_DESTROY_WAITED_STEP 100
static void iic_fifo_destroy(iic_fifo_t *fifo)
{
	int waited = 0;
	char name[sizeof(fifo->namep)];

	if (!fifo)
		return;

	snprintf(name, sizeof(name), "%s", fifo->namep);
	atomic_set(&fifo->shutdown, 1);
	wake_up_all(&fifo->read_waitq);
	wake_up_all(&fifo->write_waitq);

	while ((atomic_read(&fifo->reader_count) > 0 || atomic_read(&fifo->writer_count) > 0) &&
	       waited < FIFO_DESTROY_WAITED_MAX_TIMES) {
		pr_info("iic_fifo_destroy: %s, wait for reader/writer to exit\n", name);
		waited += FIFO_DESTROY_WAITED_STEP;
		msleep(FIFO_DESTROY_WAITED_STEP);
	}

	if (atomic_read(&fifo->reader_count) > 0 || atomic_read(&fifo->writer_count) > 0)
		pr_err("iic_fifo_destroy: %s timeout (%d ms), reader=%d writer=%d\n",
		       name, waited,
		       atomic_read(&fifo->reader_count),
		       atomic_read(&fifo->writer_count));
	else
		pr_info("iic_fifo_destroy: %s drained in %d ms\n", name, waited);

	kfifo_free(&fifo->fifo);
	kfree(fifo);
	pr_info("iic_fifo_destroy: %s ended\n", name);
}

static int iic_fifo_put(iic_fifo_t *fifo, void *data, bool block)
{
	unsigned long flags;
	unsigned int written = 0;
	iic_data_t *iic_data = data;

	if (!iic_data || !fifo)
		return -EINVAL;

	atomic_inc(&fifo->writer_count);
	if (block) {
		while (1) {
			spin_lock_irqsave(&fifo->lock, flags);
			if (kfifo_avail(&fifo->fifo) >= sizeof(iic_data_t) ||
			    atomic_read(&fifo->shutdown) || kthread_should_stop()) {
				if (atomic_read(&fifo->shutdown) || kthread_should_stop()) {
					atomic_dec(&fifo->writer_count);
					spin_unlock_irqrestore(&fifo->lock, flags);
					return -ESHUTDOWN;
				}
				written = kfifo_in(&fifo->fifo, iic_data, sizeof(iic_data_t));
				spin_unlock_irqrestore(&fifo->lock, flags);
				break;
			}
			spin_unlock_irqrestore(&fifo->lock, flags);

			if (wait_event_interruptible(fifo->write_waitq,
			    (kfifo_avail(&fifo->fifo) >= sizeof(iic_data_t)) ||
			    atomic_read(&fifo->shutdown) || kthread_should_stop())) {
				atomic_dec(&fifo->writer_count);
				return -EINTR;
			}
			if (atomic_read(&fifo->shutdown) || kthread_should_stop()) {
				atomic_dec(&fifo->writer_count);
				return -ESHUTDOWN;
			}
		}
	} else {
		spin_lock_irqsave(&fifo->lock, flags);
		written = kfifo_in(&fifo->fifo, iic_data, sizeof(iic_data_t));
		spin_unlock_irqrestore(&fifo->lock, flags);
	}

	atomic_dec(&fifo->writer_count);
	if (written == sizeof(iic_data_t)) {
		wake_up_interruptible(&fifo->read_waitq);
		return 0;
	}

	return -ENOSPC;
}

static int iic_fifo_get(iic_fifo_t *fifo, iic_data_t *iic_data, bool block)
{
	unsigned long flags;
	unsigned int read = 0;

	if (!iic_data || !fifo)
		return -EINVAL;

	atomic_inc(&fifo->reader_count);
	if (block) {
		while (1) {
			spin_lock_irqsave(&fifo->lock, flags);
			if (!kfifo_is_empty(&fifo->fifo) || atomic_read(&fifo->shutdown) || kthread_should_stop()) {
				if (atomic_read(&fifo->shutdown) || kthread_should_stop()) {
					atomic_dec(&fifo->reader_count);
					spin_unlock_irqrestore(&fifo->lock, flags);
					return -ESHUTDOWN;
				}
				read = kfifo_out(&fifo->fifo, iic_data, sizeof(iic_data_t));
				spin_unlock_irqrestore(&fifo->lock, flags);
				break;
			}
			spin_unlock_irqrestore(&fifo->lock, flags);

			if (wait_event_interruptible(fifo->read_waitq,
			    !kfifo_is_empty(&fifo->fifo) || atomic_read(&fifo->shutdown) ||
			    kthread_should_stop())) {
				atomic_dec(&fifo->reader_count);
				return -EINTR;
			}
			if (atomic_read(&fifo->shutdown) || kthread_should_stop()) {
				atomic_dec(&fifo->reader_count);
				return -ESHUTDOWN;
			}
		}
	} else {
		spin_lock_irqsave(&fifo->lock, flags);
		read = kfifo_out(&fifo->fifo, iic_data, sizeof(iic_data_t));
		spin_unlock_irqrestore(&fifo->lock, flags);
	}

	atomic_dec(&fifo->reader_count);
	if (read == sizeof(iic_data_t)) {
		wake_up_interruptible(&fifo->write_waitq);
		return 0;
	}

	return -ENODATA;
}

static void si5351a_activity_gpio_off_workfn(struct work_struct *work)
{
	if (rpmsg_activity_gpio)
		gpiod_set_value_cansleep(rpmsg_activity_gpio, 0);
}

static void si5351a_activity_gpio_on_workfn(struct work_struct *work)
{
	if (!rpmsg_activity_gpio)
		return;

	gpiod_set_value_cansleep(rpmsg_activity_gpio, 1);
	mod_delayed_work(system_wq, &rpmsg_activity_off_work,
			 msecs_to_jiffies(RPMSG_ACTIVITY_BLINK_MS));
}

static void si5351a_activity_gpio_blink(void)
{
	if (!rpmsg_activity_gpio)
		return;

	schedule_work(&rpmsg_activity_on_work);
}

static int si5351a_decode_rpmsg_packet(const void *payload, int payload_len,
				       iic_data_t *out)
{
	const u8 *buf = payload;
	u16 data_len;
	const size_t header_len = 12;
	u32 tick;

	if (!payload || !out)
		return -EINVAL;
	if (payload_len < header_len)
		return -EINVAL;

	/*
	 * RT-Thread sends this packet using its naturally aligned layout:
	 *   u8 dev_addr;    offset 0
	 *   u8 reg_addr;    offset 1
	 *   u16 data_len;   offset 2
	 *   u8 overflow;    offset 4
	 *   u8 reserved;    offset 5
	 *   padding[2];     offset 6-7
	 *   u32 tick;       offset 8
	 *   u8 data[];      offset 12
	 */
	data_len = (u16)buf[2] | ((u16)buf[3] << 8);
	if (data_len > IIC_DATA_MAX_LEN)
		return -EMSGSIZE;
	if (payload_len < header_len + data_len)
		return -EINVAL;

	tick = (u32)buf[8] |
	       ((u32)buf[9] << 8) |
	       ((u32)buf[10] << 16) |
	       ((u32)buf[11] << 24);

	memset(out, 0, sizeof(*out));
	out->dev_addr = buf[0];
	out->reg_addr = buf[1];
	out->op = I2C_KERNEL_WRITE;
	out->data_len = data_len;
	out->status = buf[4];
	out->timestamp = tick;
	if (data_len)
		memcpy(out->data, buf + header_len, data_len);

	return 0;
}

static int si5351a_rpmsg_try_handshake_locked(void)
{
	int ret;
	const char msg[] = SI5351A_RPMSG_INIT_MSG;
	struct si5351a_rpmsg_info *info;

	if (!si5351a_rpmsg_dev || !si5351a_rpmsg_dev->ept || !si5351a_client ||
	    !rpmsg_rx_fifo || !si5351a_rpmsg_worker_task)
		return 0;

	info = dev_get_drvdata(&si5351a_rpmsg_dev->dev);
	if (!info || info->handshake_sent)
		return 0;

	ret = rpmsg_send(si5351a_rpmsg_dev->ept, (void *)msg, strlen(msg));
	if (ret) {
		dev_err(&si5351a_rpmsg_dev->dev, "rpmsg init send failed: %d\n", ret);
		return ret;
	}

	info->handshake_sent = true;
	dev_info(&si5351a_rpmsg_dev->dev,
		 "sent init message to RT-Thread (master_ept_id: 0x%x remote_ept_id: 0x%x)\n",
		 info->master_ept_id, info->remote_ept_id);
	return 0;
}

static void si5351a_rpmsg_try_handshake(void)
{
	mutex_lock(&si5351a_rpmsg_lock);
	si5351a_rpmsg_try_handshake_locked();
	mutex_unlock(&si5351a_rpmsg_lock);
}

static int si5351a_handle_received_iic_data(struct rpmsg_device *rp,
					    const iic_data_t *receive_iic_data)
{
	int ret;
	u16 i;

	if (!receive_iic_data)
		return -EINVAL;

	if (receive_iic_data->dev_addr == MCP47_ADDR) {
		ret = iic_fifo_put(MCP_fifo, (void *)receive_iic_data, false);
		if (ret)
			dev_err(&rp->dev,
				"mcp fifo put failed ret=%d addr=0x%02x reg=0x%02x len=%u\n",
				ret, receive_iic_data->dev_addr,
				receive_iic_data->reg_addr, receive_iic_data->data_len);
		return ret;
	}

	if (receive_iic_data->dev_addr == SI5351B_ADDR) {
		dev_info(&rp->dev,
			 "rx packet addr=0x%02x reg=0x%02x len=%u status=%u timestamp=%llu\n",
			 receive_iic_data->dev_addr,
			 receive_iic_data->reg_addr,
			 receive_iic_data->data_len,
			 receive_iic_data->status,
			 receive_iic_data->timestamp);

		for (i = 0; i < receive_iic_data->data_len; i++)
			dev_info(&rp->dev, "rx packet data[%u]=0x%02x\n", i,
				 receive_iic_data->data[i]);
			SI5351B_to_SI5351A_func(receive_iic_data->reg_addr + i,
						receive_iic_data->data[i]);
		return 0;
	}

	dev_warn(&rp->dev, "unknown dev_addr=0x%02x len=%u reg=0x%02x\n",
		 receive_iic_data->dev_addr, receive_iic_data->data_len,
		 receive_iic_data->reg_addr);
	return -ENODEV;
}

static int si5351a_rpmsg_worker(void *arg)
{
	struct rpmsg_device *rp = arg;
	iic_data_t data;
	int ret;
	cpumask_t mask;

	cpumask_clear(&mask);
	cpumask_set_cpu(2, &mask);
	set_cpus_allowed_ptr(current, &mask);
	dev_info(&rp->dev, "rpmsg worker thread started\n");

	while (!kthread_should_stop()) {
		ret = iic_fifo_get(rpmsg_rx_fifo, &data, true);
		if (ret == -ESHUTDOWN || ret == -EINTR)
			break;
		if (ret)
			continue;

		si5351a_handle_received_iic_data(rp, &data);
	}

	dev_info(&rp->dev, "rpmsg worker thread stopped\n");
	return 0;
}

static void get_cur_samplerate(void)
{
	uint8_t i;

	for (i = 0; i < SAMPLERATE_MAX; i++) {
		if (PLLB_integer == SAMPLERATE_PLLB_integer_27M[i]) {
			cur_samplerate = i;
			pr_info("cur_samplerate = %d\n", cur_samplerate);
			PLLB_integer_to_numerator =
				SAMPLERATE_PLLB_integer_25M[cur_samplerate] *
				SAMPLERATE_PLLB_denominator_25M[cur_samplerate] +
				SAMPLERATE_PLLB_numerator_25M[cur_samplerate];
			break;
		}
	}

	if (i == SAMPLERATE_MAX) {
		pr_info("=================================================\n");
		pr_info("cur_samplerate = unknown\n");
		pr_info("PLLB_integer = %u\n", PLLB_integer);
		pr_info("PLLB_numerator = %u\n", PLLB_numerator);
		pr_info("PLLB_denominator = %u\n", PLLB_denominator);
		pr_info("=================================================\n");
	}
}

static void SET_PLLB_27M_to_25M(void)
{
	uint8_t tmp;

	tmp = (SAMPLERATE_PLLB_denominator_25M[cur_samplerate] & 0x0000FF00) >> 8;
	IIC_write_byte(SI5351A_ADDR, 34, tmp);

	tmp = (SAMPLERATE_PLLB_denominator_25M[cur_samplerate] & 0x000000FF);
	IIC_write_byte(SI5351A_ADDR, 35, tmp);

	tmp = (SAMPLERATE_PLLB_integer_25M[cur_samplerate] & 0x00030000) >> 16;
	IIC_write_byte(SI5351A_ADDR, 36, tmp);

	tmp = (SAMPLERATE_PLLB_integer_25M[cur_samplerate] & 0x0000FF00) >> 8;
	IIC_write_byte(SI5351A_ADDR, 37, tmp);

	tmp = (SAMPLERATE_PLLB_integer_25M[cur_samplerate] & 0x000000FF);
	IIC_write_byte(SI5351A_ADDR, 38, tmp);

	tmp = ((SAMPLERATE_PLLB_denominator_25M[cur_samplerate] & 0x000F0000) >> 12) |
	      ((SAMPLERATE_PLLB_numerator_25M[cur_samplerate] & 0x000F0000) >> 16);
	IIC_write_byte(SI5351A_ADDR, 39, tmp);

	tmp = (SAMPLERATE_PLLB_numerator_25M[cur_samplerate] & 0x0000FF00) >> 8;
	IIC_write_byte(SI5351A_ADDR, 40, tmp);

	tmp = (SAMPLERATE_PLLB_numerator_25M[cur_samplerate] & 0x000000FF);
	IIC_write_byte(SI5351A_ADDR, 41, tmp);
}

static void SET_PLLB_PARA(uint32_t val)
{
	uint8_t tmp;
	uint32_t PLLB_numerator_tmp;
	uint32_t PLLB_integer_tmp;
	uint32_t PLLB_integer_to_numerator_tmp;

	if (val >= VC_INIT) {
		val = (val - VC_INIT) * SAMPLERATE_NUMERATOR_CTRL_VAL_25M[cur_samplerate];
		PLLB_integer_to_numerator_tmp = PLLB_integer_to_numerator + val;
	} else {
		val = (VC_INIT - val) * SAMPLERATE_NUMERATOR_CTRL_VAL_25M[cur_samplerate];
		PLLB_integer_to_numerator_tmp = PLLB_integer_to_numerator - val;
	}

	PLLB_numerator_tmp = PLLB_integer_to_numerator_tmp %
		SAMPLERATE_PLLB_denominator_25M[cur_samplerate];
	PLLB_integer_tmp = PLLB_integer_to_numerator_tmp /
		SAMPLERATE_PLLB_denominator_25M[cur_samplerate];

	tmp = (SAMPLERATE_PLLB_denominator_25M[cur_samplerate] & 0x0000FF00) >> 8;
	IIC_write_byte(SI5351A_ADDR, 34, tmp);

	tmp = (SAMPLERATE_PLLB_denominator_25M[cur_samplerate] & 0x000000FF);
	IIC_write_byte(SI5351A_ADDR, 35, tmp);

	tmp = (PLLB_integer_tmp & 0x00030000) >> 16;
	IIC_write_byte(SI5351A_ADDR, 36, tmp);

	tmp = (PLLB_integer_tmp & 0x0000FF00) >> 8;
	IIC_write_byte(SI5351A_ADDR, 37, tmp);

	tmp = (PLLB_integer_tmp & 0x000000FF);
	IIC_write_byte(SI5351A_ADDR, 38, tmp);

	tmp = ((SAMPLERATE_PLLB_denominator_25M[cur_samplerate] & 0x000F0000) >> 12) |
	      ((PLLB_numerator_tmp & 0x000F0000) >> 16);
	IIC_write_byte(SI5351A_ADDR, 39, tmp);

	tmp = (PLLB_numerator_tmp & 0x0000FF00) >> 8;
	IIC_write_byte(SI5351A_ADDR, 40, tmp);

	tmp = (PLLB_numerator_tmp & 0x000000FF);
	IIC_write_byte(SI5351A_ADDR, 41, tmp);

	pr_info("[adc_get_task: SET_PLLB_PARA ] PLLB_numerator_tmp = 0x%x#%u\n",
		PLLB_numerator_tmp, PLLB_numerator_tmp);
	pr_info("[adc_get_task: SET_PLLB_PARA ] PLLB_integer_tmp = 0x%x#%u\n",
		PLLB_integer_tmp, PLLB_integer_tmp);
}

static int get_adc_value(void)
{
	int ret;
	iic_data_t iic_data = {};

	ret = iic_fifo_get(MCP_fifo, &iic_data, true);
	if (ret == -ESHUTDOWN || ret == -EINTR || ret == -EINVAL) {
		pr_err("[adc_get_task: get_adc_value ] iic_fifo_get error\n");
		return ret;
	}

	pr_info("[adc_get_task: get_adc_value ] iic_data.data_len = %d\n", iic_data.data_len);
	pr_info("[adc_get_task: get_adc_value ] iic_data.dev_addr = 0x%x\n", iic_data.dev_addr);
	pr_info("[adc_get_task: get_adc_value ] iic_data.reg_addr = 0x%x\n", iic_data.reg_addr);
	pr_info("[adc_get_task: get_adc_value ] iic_data.op = %d\n", iic_data.op);
	pr_info("[adc_get_task: get_adc_value ] iic_data.status = %d\n", iic_data.status);
	pr_info("[adc_get_task: get_adc_value ] iic_data.timestamp = %llu\n", iic_data.timestamp);
	return 0;
}

static int SI5351A_VCXO_control_func(void *data)
{
	struct Si5351B_VCXO_data *vcxo = data;
	int tmp;
	int ret;
	cpumask_t mask;

	pr_info("[VCXO_THREAD] entry pid=%d comm=%s cpu=%d policy=%d prio=%d\n",
		current->pid, current->comm, smp_processor_id(),
		current->policy, current->rt_priority);

	cpumask_clear(&mask);
	cpumask_set_cpu(2, &mask);
	set_cpus_allowed_ptr(current, &mask);

	pr_info("[adc_get_task: SI5351A_VCXO_control_func ] Thread Start Running!\n");

	while (!kthread_should_stop()) {
		ret = get_adc_value();
		if (ret == -ESHUTDOWN || ret == -EINTR || ret == -EINVAL) {
			pr_err("[adc_get_task: SI5351A_VCXO_control_func ] get_adc_value error\n");
			return ret;
		}

		mutex_lock(&vcxo->lock);
		tmp = (vcxo->vc_value > vcxo->vc_value_pre) ?
			(vcxo->vc_value - vcxo->vc_value_pre) :
			(vcxo->vc_value_pre - vcxo->vc_value);
		if (tmp >= VC_VALUE_DISTANCE) {
			SET_PLLB_PARA(vcxo->vc_value);
			vcxo->vc_value_pre = vcxo->vc_value;
		}
		mutex_unlock(&vcxo->lock);

		if (wait_event_interruptible_timeout(vcxo->wait_queue,
		    kthread_should_stop(),
		    msecs_to_jiffies(VCXO_WAIT_TIMEOUT)) > 0)
			break;
	}

	pr_info("[adc_get_task: SI5351A_VCXO_control_func ] Thread Stop Running!\n");
	return 0;
}

static int Si5351A_VCXO_start_adc_thread(void)
{
	int ret = 0;

	mutex_lock(&VCXO_data.lock);
	if (VCXO_data.adc_running) {
		ret = -EBUSY;
		goto out;
	}

	VCXO_data.ADC_value_get_task = kthread_create(SI5351A_VCXO_control_func,
						      &VCXO_data,
						      "adc_get_task");
	if (IS_ERR(VCXO_data.ADC_value_get_task)) {
		ret = PTR_ERR(VCXO_data.ADC_value_get_task);
		VCXO_data.ADC_value_get_task = NULL;
		pr_info("[adc_get_task: Si5351A_VCXO_start_adc_thread ] Create failed ret=%d\n", ret);
		goto out;
	}

	VCXO_data.adc_running = 1;
	wake_up_process(VCXO_data.ADC_value_get_task);
	pr_info("[adc_get_task: Si5351A_VCXO_start_adc_thread ] Create success!\n");
out:
	mutex_unlock(&VCXO_data.lock);
	return ret;
}

static void SI5351B_to_SI5351A_func(uint8_t reg, uint8_t value)
{
	uint8_t tmp;

	if (reg == 3) {
		tmp = ((((value & BIT(MS5351B_SCLK)) >> MS5351B_SCLK) << MS5351A_SCLK) |
		       (((value & BIT(MS5351B_LRCLK)) >> MS5351B_LRCLK) << MS5351A_LRCLK) |
		       (((value & BIT(MS5351B_MCLK)) >> MS5351B_MCLK) << MS5351A_MCLK)) & 0x07;
		IIC_write_byte(SI5351A_ADDR, reg, tmp);
	} else if (reg >= 16 && reg <= 23) {
		switch (reg) {
		case 16:
			pr_info("[ SI5351A Control ] CLK0 Register %d Value %d\n", reg, value);
			IIC_write_byte(SI5351A_ADDR, 16 + MS5351A_SCLK, value);
			break;
		case 17:
			IIC_write_byte(SI5351A_ADDR, 16 + MS5351A_LRCLK, value);
			break;
		case 18:
			IIC_write_byte(SI5351A_ADDR, 16 + MS5351A_MCLK, value);
			break;
		case 19:
			pr_info("[ SI5351A Control ] CLK4 Register %d Value %d Counter FB\n", reg, value);
			break;
		default:
			break;
		}
	} else if (reg == 177) {
		IIC_write_byte(SI5351A_ADDR, reg, value);
		Si5351A_VCXO_start_adc_thread();
	} else if (reg >= 34 && reg <= 41) {
		if (reg == 34) {
			PLLB_denominator &= 0xFFFF00FF;
			PLLB_denominator |= value << 8;
		} else if (reg == 35) {
			PLLB_denominator &= 0xFFFFFF00;
			PLLB_denominator |= value;
		} else if (reg == 36) {
			PLLB_integer &= 0x0000FFFF;
			PLLB_integer |= (value & 0x03) << 16;
		} else if (reg == 37) {
			PLLB_integer &= 0xFFFF00FF;
			PLLB_integer |= value << 8;
		} else if (reg == 38) {
			PLLB_integer &= 0xFFFFFF00;
			PLLB_integer |= value;
		} else if (reg == 39) {
			PLLB_numerator &= 0x0000FFFF;
			PLLB_numerator |= (value & 0x0f) << 16;
			PLLB_denominator &= 0x0000FFFF;
			PLLB_denominator |= ((value & 0xf0) >> 4) << 16;
		} else if (reg == 40) {
			PLLB_numerator &= 0xFFFF00FF;
			PLLB_numerator |= value << 8;
		} else if (reg == 41) {
			PLLB_numerator &= 0xFFFFFF00;
			PLLB_numerator |= value;
			get_cur_samplerate();
			SET_PLLB_27M_to_25M();
		}
	} else if ((reg >= 149 && reg <= 161) || reg == 183 || reg == 187) {
		IIC_write_byte(SI5351A_ADDR, reg, value);
	} else if (reg >= 42 && reg <= 49) {
		IIC_write_byte(SI5351A_ADDR, 42 + 8 * MS5351A_SCLK, value);
	} else if (reg >= 50 && reg <= 57) {
		IIC_write_byte(SI5351A_ADDR, 42 + 8 * MS5351A_LRCLK, value);
	} else if (reg >= 58 && reg <= 65) {
		IIC_write_byte(SI5351A_ADDR, 42 + 8 * MS5351A_MCLK, value);
	} else if (reg >= 66 && reg <= 73) {
		pr_info("[ SI5351A Control ] CLK4 Register %d Value %d Counter FB\n", reg, value);
	} else if (reg >= 165 && reg <= 170) {
		switch (reg) {
		case 165:
			IIC_write_byte(SI5351A_ADDR, 165 + MS5351A_SCLK, value);
			break;
		case 166:
			IIC_write_byte(SI5351A_ADDR, 165 + MS5351A_LRCLK, value);
			break;
		case 167:
			IIC_write_byte(SI5351A_ADDR, 165 + MS5351A_MCLK, value);
			break;
		case 168:
			pr_info("[ SI5351A Control ] CLK4 Register %d Value %d Counter FB\n", reg, value);
			break;
		default:
			break;
		}
	} else {
		pr_info("[SI5351A bridge] unhandled reg=0x%02x value=0x%02x\n", reg, value);
	}
}

static int __maybe_unused si5351a_read_reg_byte(u8 reg)
{
	u8 data;
	struct i2c_msg msgs[] = {
		{
			.addr = si5351a_client->addr,
			.flags = 0,
			.len = 1,
			.buf = &reg,
		},
		{
			.addr = si5351a_client->addr,
			.flags = I2C_M_RD,
			.len = 1,
			.buf = &data,
		},
	};

	i2c_transfer(si5351a_client->adapter, msgs, ARRAY_SIZE(msgs));
	return data;
}

static int si5351a_write_reg_byte(u8 reg, u8 value)
{
	struct i2c_msg msgs[] = {
		{
			.addr = si5351a_client->addr,
			.flags = 0,
			.len = 2,
			.buf = (u8 []){ reg, value },
		},
	};

	return i2c_transfer(si5351a_client->adapter, msgs, ARRAY_SIZE(msgs));
}

static void __maybe_unused si5351a_write_reg(u8 reg, u8 *data, u16 len)
{
	struct i2c_msg msgs[] = {
		{
			.addr = si5351a_client->addr,
			.flags = 0,
			.len = len + 1,
			.buf = NULL,
		},
	};
	u8 *buff;

	buff = kmalloc(len + 1, GFP_KERNEL);
	if (!buff)
		return;

	buff[0] = reg;
	memcpy(&buff[1], data, len);
	msgs[0].buf = buff;
	i2c_transfer(si5351a_client->adapter, msgs, 1);
	kfree(buff);
}

static int si5351a_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	int ret;

	pr_info("si5351a_probe: Start init si5351a\n");
	si5351a_client = client;


	rpmsg_activity_gpio = gpiod_get_optional(&client->dev, "rpmsg-activity", GPIOD_OUT_LOW);
	if (IS_ERR(rpmsg_activity_gpio)) {
		ret = PTR_ERR(rpmsg_activity_gpio);
		pr_err("Failed to get rpmsg-activity GPIO\n");
		rpmsg_activity_gpio = NULL;
		return ret;
	}

	if (rpmsg_activity_gpio)
		gpiod_direction_output(rpmsg_activity_gpio, 0);

	complete_all(&si5351a_client_probe);
	si5351a_rpmsg_try_handshake();
	return 0;
}

static int si5351a_remove(struct i2c_client *client)
{
	cancel_work_sync(&rpmsg_activity_on_work);
	cancel_delayed_work_sync(&rpmsg_activity_off_work);
	if (rpmsg_activity_gpio) {
		gpiod_set_value_cansleep(rpmsg_activity_gpio, 0);
		gpiod_put(rpmsg_activity_gpio);
		rpmsg_activity_gpio = NULL;
	}
	si5351a_client = NULL;
	return 0;
}

static const struct of_device_id si5351a_of_match[] = {
	{ .compatible = "my-si5351a" },
	{ },
};
MODULE_DEVICE_TABLE(of, si5351a_of_match);

static struct i2c_driver si5351a_driver = {
	.driver = {
		.name = "my-si5351a",
		.owner = THIS_MODULE,
		.of_match_table = si5351a_of_match,
	},
	.probe = si5351a_probe,
	.remove = si5351a_remove,
};

static int si5351a_rpmsg_cb(struct rpmsg_device *rp, void *payload,
			    int payload_len, void *priv, u32 src)
{
	int ret;
	iic_data_t data;
	struct si5351a_rpmsg_info *info = dev_get_drvdata(&rp->dev);

	ret = si5351a_decode_rpmsg_packet(payload, payload_len, &data);
	if (ret) {
		dev_err(&rp->dev, "invalid RPMsg packet len=%d ret=%d\n", payload_len, ret);
		return ret;
	}

	if (info) {
		info->rx_count++;
		info->remote_ept_id = src;
	}
	dev_info(&rp->dev, "rx_count=%d remote_ept_id=0x%x\n",
		 info ? info->rx_count : -1, src);

	si5351a_activity_gpio_blink();

	ret = iic_fifo_put(rpmsg_rx_fifo, &data, false);
	if (ret) {
		dev_err(&rp->dev, "rpmsg rx fifo full ret=%d addr=0x%02x reg=0x%02x len=%u src=0x%x\n",
			ret, data.dev_addr, data.reg_addr, data.data_len, src);
		return ret;
	}

	return 0;
}

static int si5351a_rpmsg_probe(struct rpmsg_device *rp)
{
	int ret;
	struct si5351a_rpmsg_info *info;

	dev_info(&rp->dev, "new channel: 0x%x -> 0x%x\n", rp->src, rp->dst);
	info = devm_kzalloc(&rp->dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	info->master_ept_id = rp->src;
	info->remote_ept_id = rp->dst;
	dev_set_drvdata(&rp->dev, info);

	si5351a_rpmsg_worker_task = kthread_create(si5351a_rpmsg_worker, rp,
					       "si5351a_rpmsg_w");
	if (IS_ERR(si5351a_rpmsg_worker_task)) {
		ret = PTR_ERR(si5351a_rpmsg_worker_task);
		si5351a_rpmsg_worker_task = NULL;
		return ret;
	}
	wake_up_process(si5351a_rpmsg_worker_task);

	mutex_lock(&si5351a_rpmsg_lock);
	si5351a_rpmsg_dev = rp;
	si5351a_rpmsg_try_handshake_locked();
	mutex_unlock(&si5351a_rpmsg_lock);
	return 0;
}

static void si5351a_rpmsg_remove(struct rpmsg_device *rp)
{
	if (si5351a_rpmsg_worker_task) {
		kthread_stop(si5351a_rpmsg_worker_task);
		si5351a_rpmsg_worker_task = NULL;
	}
	mutex_lock(&si5351a_rpmsg_lock);
	if (si5351a_rpmsg_dev == rp)
		si5351a_rpmsg_dev = NULL;
	mutex_unlock(&si5351a_rpmsg_lock);
	dev_set_drvdata(&rp->dev, NULL);
	dev_info(&rp->dev, "si5351a rpmsg bridge removed\n");
}

static const struct rpmsg_device_id si5351a_rpmsg_id_table[] = {
	{ .name = "si5351a-ap3-ch0" },
	{ .name = "si5351a-mcu0-test" },
	{ },
};
MODULE_DEVICE_TABLE(rpmsg, si5351a_rpmsg_id_table);

static struct rpmsg_driver si5351a_rpmsg_driver = {
	.drv.name = "si5351a_rpmsg_bridge",
	.drv.owner = THIS_MODULE,
	.id_table = si5351a_rpmsg_id_table,
	.probe = si5351a_rpmsg_probe,
	.callback = si5351a_rpmsg_cb,
	.remove = si5351a_rpmsg_remove,
};

static int __init Si5351_IIC_Rx_init(void)
{
	int ret;
	unsigned long timeout;

	pr_info("Si5351_IIC_Rx_init: Start init rpmsg bridge\n");
	init_completion(&si5351a_client_probe);
	INIT_WORK(&rpmsg_activity_on_work, si5351a_activity_gpio_on_workfn);
	INIT_DELAYED_WORK(&rpmsg_activity_off_work, si5351a_activity_gpio_off_workfn);

	rpmsg_rx_fifo = iic_fifo_init("rpmsg_rx_fifo", RPMSG_RX_FIFO_SIZE);
	if (IS_ERR(rpmsg_rx_fifo)) {
		ret = PTR_ERR(rpmsg_rx_fifo);
		rpmsg_rx_fifo = NULL;
		goto err_destroy_rpmsg_fifo;
	}

	MCP_fifo = iic_fifo_init("MCP_fifo", MCP47_FIFO_SIZE);
	if (IS_ERR(MCP_fifo)) {
		ret = PTR_ERR(MCP_fifo);
		MCP_fifo = NULL;
		goto err_destroy_mcp_fifo;
	}

	ret = register_rpmsg_driver(&si5351a_rpmsg_driver);
	if (ret) {
		pr_err("Si5351_IIC_Rx_init: Failed to register rpmsg driver: %d\n", ret);
		goto err_destroy_mcp_fifo;
	}

	ret = i2c_add_driver(&si5351a_driver);
	if (ret < 0) {
		pr_err("Si5351_IIC_Rx_init: Failed to add si5351a driver: %d\n", ret);
		goto err_unregister_rpmsg;
	}

	timeout = wait_for_completion_timeout(&si5351a_client_probe, msecs_to_jiffies(50000));
	if (!timeout) {
		pr_err("Si5351_IIC_Rx_init: Timeout waiting for probe\n");
		ret = -ETIMEDOUT;
		goto err_del_i2c_driver;
	}

	pr_info("Si5351_IIC_Rx_init: RPMsg bridge initialized\n");
	return 0;

err_del_i2c_driver:
	i2c_del_driver(&si5351a_driver);
err_unregister_rpmsg:
	unregister_rpmsg_driver(&si5351a_rpmsg_driver);
err_destroy_mcp_fifo:
	iic_fifo_destroy(MCP_fifo);
	MCP_fifo = NULL;
err_destroy_rpmsg_fifo:
	iic_fifo_destroy(rpmsg_rx_fifo);
	rpmsg_rx_fifo = NULL;
	cancel_work_sync(&rpmsg_activity_on_work);
	cancel_delayed_work_sync(&rpmsg_activity_off_work);
	return ret;
}

static void __exit Si5351_IIC_Rx_exit(void)
{
	unregister_rpmsg_driver(&si5351a_rpmsg_driver);
	if (si5351a_rpmsg_worker_task) {
		kthread_stop(si5351a_rpmsg_worker_task);
		si5351a_rpmsg_worker_task = NULL;
	}
	if (VCXO_data.ADC_value_get_task) {
		VCXO_data.adc_running = 0;
		wake_up_all(&VCXO_data.wait_queue);
		kthread_stop(VCXO_data.ADC_value_get_task);
		VCXO_data.ADC_value_get_task = NULL;
	}

	iic_fifo_destroy(MCP_fifo);
	MCP_fifo = NULL;
	iic_fifo_destroy(rpmsg_rx_fifo);
	rpmsg_rx_fifo = NULL;
	cancel_work_sync(&rpmsg_activity_on_work);
	cancel_delayed_work_sync(&rpmsg_activity_off_work);
	i2c_del_driver(&si5351a_driver);
	complete_all(&si5351a_client_probe);
	pr_info("Si5351B RPMsg bridge module unload.\n");
}

module_init(Si5351_IIC_Rx_init);
module_exit(Si5351_IIC_Rx_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Harn");
MODULE_DESCRIPTION("Si5351A RPMsg bridge module");
MODULE_VERSION("2.0.0");
