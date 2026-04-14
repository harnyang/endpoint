#ifndef _IIC_DATA_COMMON_H_
#define _IIC_DATA_COMMON_H_

#include <linux/types.h>

#define IIC_DATA_MAX_LEN 256

typedef enum {
	I2C_KERNEL_READ = 0,
	I2C_KERNEL_WRITE = 1,
	I2C_KERNEL_WRITE_THEN_READ = 2,
} i2c_kernel_op_t;

typedef struct iic_com_port {
	u16 dev_addr;
	u16 reg_addr;
	u8 op;
	u16 data_len;
	u8 data[IIC_DATA_MAX_LEN];
	u8 status;
	u64 timestamp;
} iic_data_t;

struct rk_i2c_rpmsg_packet {
	u8 dev_addr;
	u8 reg_addr;
	u16 data_len;
	u8 overflow;
	u8 reserved;
	u32 tick;
	u8 data[IIC_DATA_MAX_LEN];
} __packed;

#endif
