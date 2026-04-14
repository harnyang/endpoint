#include <linux/ata.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/libata.h>
#include <linux/module.h>
#include <linux/sched.h>
#include <linux/sched/rt.h>
#include <linux/task_work.h>
#include <linux/types.h>

#include <linux/hrtimer.h>
#include <linux/interrupt.h>



/* iic slave 从机硬件资源相关代码 */
#include <linux/gpio.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_gpio.h>
//#include <asm/mach/map.h>
#include <asm/uaccess.h>
#include <asm/io.h>

#include "iic_data_ipc.h"
typedef struct iic_slave_dev{
    dev_t dev_id;
    int major;
    int minor;
    struct cdev cdev;
    struct class *class;
    struct device *device;
    struct device_node * iic_slave_node;
    int led_gpio;
    int SCL_gpio;
    int SDA_gpio;
} iic_slave_dev_t;
static iic_slave_dev_t iic_slave_dev;

static struct completion *wait_for_ipc;
static void IIC_process(void);

// pc1 scl pc2 sda

//base address 0XFF060000
//iomux
#define GPIO1_IOC_BASE (0xFF060000)
#define GPIO1_BASES (0xFF620000)
#define GPIO1_IOC_GPIO1C_IOMUX_SEL_L (0X0010 + GPIO1_IOC_BASE)
static void __iomem* GPIO1_IOC_GPIO1C_IOMUX_SEL_L_PI;
// #define GPIO1_IOC_GPIO1C_IOMUX_SEL_H (0X0014 + 0xFF060000)
// #define GPIO1_IOC_GPIO1C_IOMUX_SEL_H (0X0014 + GPIO1_IOC_BASE)
// static void __iomem* GPIO1_IOC_GPIO1C_IOMUX_SEL_H_PI;

//方向设置
#define GPIO_SWPORT_DDR_L (0x08 + GPIO1_BASES)   //RESET 0X00000000
static void __iomem* GPIO_SWPORT_DDR_L_PI;

#define GPIO_SWPORT_DDR_H (0x0C + GPIO1_BASES)
static void __iomem* GPIO_SWPORT_DDR_H_PI;


//GPIO 的OD输出.
#define GPIO1_IOC_GPIO1C_OD (0X0108 + GPIO1_IOC_BASE)//RESET 0X00000000
static void __iomem* GPIO1_IOC_GPIO1C_OD_PI;
//配置引脚状态
#define GPIO_EXT_PORT (0x70 + GPIO1_BASES) 
static void __iomem* GPIO_EXT_PORT_PI;
//数据寄存器用于输出数据。
#define GPIO_SWPORT_DR_L (0x00 + GPIO1_BASES)
static void __iomem* GPIO_SWPORT_DR_L_PI;
#define GPIO_SWPORT_DR_H (0x04 + GPIO1_BASES)
static void __iomem* GPIO_SWPORT_DR_H_PI;

// //上下拉
// #define GPIO1_IOC_GPIO1C_P (0x0088 + 0xFF060000)   //RESET 0X0000AAAA
// //GPIO1C PAD INOUE ENABLE CONTROL
// #define GPIO1_IOC_GPIO1C_IE 0x00c8 //resset 0x00005555
// //gpioc PAD open drain functionality enable;
// //GPIOC PAD WEAK PULL KEEPER ENABLE
// #define GPIO1_IOC_GPIOC_SUS 0X0148 //RESET 0X00000000
// //GPIO SLEW RATE CONTROL FOR THE DRIVER SECTON WHILE DRIVING PAD.
// #define GPIO1_IOC_GPIOC_SL 0X0188 //RESET 0X0000FFFF
// //GPIOC DRIVER STRENGTH CONTRROL 
// #define GPIO1_IOC_GPIO1C_DS0 0X0220  //RESET 0X0000070F
// //GPIOC PAD SLE

// //GPIO_SWPORT_DR_L
// #define GPIO_SWPORT_DR_L (0x00 + 0xFF620000) //RESET 0X00000000

// #define GPIO_SWPORT_DR_H (0x04 + 0xFF620000) //RESET 0X00000000
// //GPIO_SWPORT_DDR_L

//     //GPIO_SWPORT_DDR_H
// #define GPIO_SWPORT_DDR_H (0x0C + 0xFF620000)   //RESET 0X00000000

#define I2C_SDA_PIN 18 //c2
#define I2C_SCL_PIN 17  //c1
static void i2c_gpio_unmap(void);
static inline int GET_I2C_SDA (void)
{
    //SDA_LOW
    volatile uint32_t reg_val = 0;
    reg_val = readl(GPIO_EXT_PORT_PI);
    return (reg_val & (1 << I2C_SDA_PIN)) ? 1 : 0;
}
static inline int GET_I2C_SCL (void)
{
    //SCL_LOW
    volatile uint32_t reg_val = 0;
    reg_val = readl(GPIO_EXT_PORT_PI);
    return (reg_val & (1 << I2C_SCL_PIN)) ? 1 : 0;
}

static inline void SET_I2C_SDA_HIGH (void)
{
    //SDA_HIGH
    volatile uint32_t reg_val = 0;
    reg_val = readl(GPIO_SWPORT_DR_H_PI);
    reg_val |= (1 << 18);
    reg_val |= (1 << 2);
    writel(reg_val, GPIO_SWPORT_DR_H_PI);
}
static inline void SET_I2C_SDA_LOW (void)
{
    //SDA_LOW
    volatile uint32_t reg_val = 0;
    reg_val = readl(GPIO_SWPORT_DR_H_PI);
    reg_val |= (1 << 18);
    reg_val &= (~(1 << 2));
    writel(reg_val, GPIO_SWPORT_DR_H_PI);
}

static inline void SET_I2C_SCL_HIGH (void)
{
    volatile uint32_t reg_val = 0;
    reg_val = readl(GPIO_SWPORT_DR_H_PI);
    reg_val |= (1 << 17);
    reg_val |= (1 << 1);
    writel(reg_val, GPIO_SWPORT_DR_H_PI);
}

static int i2c_gpio_remap_init(void)
{
    int ret = 0;
    //首先是引脚复用设置
    //17，18位写1，6-4位写0，10-8位写0
    GPIO1_IOC_GPIO1C_IOMUX_SEL_L_PI = ioremap(GPIO1_IOC_GPIO1C_IOMUX_SEL_L, 0x4);
    if (!GPIO1_IOC_GPIO1C_IOMUX_SEL_L_PI) {
        ret = -ENOMEM;
        goto fail;
    }
    //read
    volatile uint32_t value = readl(GPIO1_IOC_GPIO1C_IOMUX_SEL_L_PI);
    /* 设置共能为 GPIO 功能 */
    value |= (1 << 17) | (1 << 18);
    value &= (~(0x7 << 4));
    value &= (~(0x7 << 8));
    //write 
    writel(value, GPIO1_IOC_GPIO1C_IOMUX_SEL_L_PI);

    //配置引脚方向
    //17位，18位写1；SCL(1)输入，SDA(2)输出
    GPIO_SWPORT_DDR_H_PI = ioremap(GPIO_SWPORT_DDR_H, 0x4);
    if (!GPIO_SWPORT_DDR_H_PI) {
        ret = -ENOMEM;
        goto fail;
    }
    value = readl(GPIO_SWPORT_DDR_H_PI);
    value |= (1 << 17) | (1 << 18);
    value &= (~(1 << 1));
    value |= (1 << 2);
    writel(value, GPIO_SWPORT_DDR_H_PI);

    //配置OD输出 17位 18位写1 使能写, 1,2位写1输出OD OD模式使能
    GPIO1_IOC_GPIO1C_OD_PI = ioremap(GPIO1_IOC_GPIO1C_OD, 0x4);
    if (!GPIO1_IOC_GPIO1C_OD_PI) {
        ret = -ENOMEM;
        goto fail;
    }
    value = readl(GPIO1_IOC_GPIO1C_OD_PI);
    value |= (1 << 17) | (1 << 18);
    value |= (1 << 1) | (1 << 2);
    writel(value, GPIO1_IOC_GPIO1C_OD_PI);

    

    //配置数据输出17位,18位写1，使能写，1，2位写1输出高电平，写0输出低电平。
    GPIO_SWPORT_DR_L_PI = ioremap(GPIO_SWPORT_DR_L, 0x4);
    if (!GPIO_SWPORT_DR_L_PI) {
        ret = -ENOMEM;
        goto fail;
    }

    GPIO_SWPORT_DR_H_PI = ioremap(GPIO_SWPORT_DR_H, 0x4);
    if (!GPIO_SWPORT_DR_H_PI) {
        ret = -ENOMEM;
        goto fail;
    }
    //初始化为高电平
    SET_I2C_SCL_HIGH();
    SET_I2C_SDA_HIGH();
    //配置外部状态
    //寄存器映射
    GPIO_EXT_PORT_PI = ioremap(GPIO_EXT_PORT, 0x4);
    if (!GPIO_EXT_PORT_PI) {
        ret = -ENOMEM;
        goto fail;
    }

    return 0;
fail:
    i2c_gpio_unmap();
    return ret;
}
static void i2c_gpio_unmap(void)
{
    if (GPIO1_IOC_GPIO1C_IOMUX_SEL_L_PI) {
        iounmap(GPIO1_IOC_GPIO1C_IOMUX_SEL_L_PI);
        GPIO1_IOC_GPIO1C_IOMUX_SEL_L_PI = NULL;
    }
    if (GPIO_SWPORT_DDR_H_PI) {
        iounmap(GPIO_SWPORT_DDR_H_PI);
        GPIO_SWPORT_DDR_H_PI = NULL;
    }
    if (GPIO1_IOC_GPIO1C_OD_PI) {
        iounmap(GPIO1_IOC_GPIO1C_OD_PI);
        GPIO1_IOC_GPIO1C_OD_PI = NULL;
    }
    if (GPIO_EXT_PORT_PI) {
        iounmap(GPIO_EXT_PORT_PI);
        GPIO_EXT_PORT_PI = NULL;
    }
    if (GPIO_SWPORT_DR_H_PI) {
        iounmap(GPIO_SWPORT_DR_H_PI);
        GPIO_SWPORT_DR_H_PI = NULL;
    }
    if (GPIO_SWPORT_DR_L_PI) {
        iounmap(GPIO_SWPORT_DR_L_PI);
        GPIO_SWPORT_DR_L_PI = NULL;
    }
}



#define SET_IIC_SDA_IN  do {\
    int ret = 0;\
    ret = gpio_direction_input(iic_slave_dev.SDA_gpio);\
    if (ret < 0){\
        printk("gpio_direction_input error!\n");\
    }\
} while (0)
#define SET_IIC_SDA_OUT  do {\
    int ret = 0;\
    ret = gpio_direction_output(iic_slave_dev.SDA_gpio, 1);\
    if (ret < 0){\
        printk("gpio_direction_output error!\n");\
    }\
} while (0)
#define SET_IIC_SCL_IN  do {\
    int ret = 0;\
    ret = gpio_direction_input(iic_slave_dev.SCL_gpio);\
    if (ret < 0){\
        printk("gpio_direction_input error!\n");\
    }\
} while (0)
#define SET_IIC_SCL_OUT  do {\
    int ret = 0;\
    ret = gpio_direction_output(iic_slave_dev.SCL_gpio, 1);\
    if (ret < 0){\
        printk("gpio_direction_output error!\n");\
    }\
} while (0)

#define SET_IIC_SDA_HIGH  do {\
    gpio_set_value(iic_slave_dev.SDA_gpio, 1);\
} while (0)
#define SET_IIC_SDA_LOW  do {\
    gpio_set_value(iic_slave_dev.SDA_gpio, 0);\
} while (0)
#define READ_IIC_SDA  gpio_get_value(iic_slave_dev.SDA_gpio)
#define READ_IIC_SCL  gpio_get_value(iic_slave_dev.SCL_gpio)

struct sched_param {
    int sched_priority;
};
struct task_struct *IICRX_task;

static int IIC_Rx_rtthread_func(void *arg) {
    struct sched_param param = {
        .sched_priority = 50 // FIFO优先级（1-99，99最高）
    };
    //禁用内核抢占
    unsigned int count = 0;
    // preempt_disable();
    //设置为实时调度
    sched_setscheduler(current, SCHED_FIFO, &param);
    // sched_set_fifo(current);
    //设置CPU 亲和性（绑定到 CPU 0）
    
    cpumask_t mask;
    cpumask_clear(&mask);
    cpumask_set_cpu(3, &mask);
    set_cpus_allowed_ptr(current, &mask);
    // static u64 StartTime = 0,EndTime = 0 ,DeltaTime = 0;

    // 禁用该CPU的irqbalance
    // irq_set_affinity(slave_data->scl_irq, &mask);
    printk("RT thread Init is ok!\n");

    // preempt_disable();
    // preempt_enable();
    //进入实时循环。
    unsigned int loop_count = 0;
    u64 last_print = 0;
    while (!kthread_should_stop()) {
        // u64 StartTime = ktime_get_boottime_ns();
        // IIC_process();
        // ktime_get_boottime();
        //这里直接读取GPIO的实际的值。
        // udelay(10);
        // if ((count ++)%(1024*1024) == 0)
        // {
        //     // printk("RT thread: %d\n", current->pid);
        // }
        // u64 EndTime = ktime_get_boottime_ns();
        // DeltaTime = EndTime - StartTime;
        // if (DeltaTime > 1000) {  // 超过1μs警告
            // printk(KERN_WARNING "IIC process time delay: %lld ns\n", DeltaTime);
        // }
        // 简单的忙等待延迟
        // ndelay(100);  // 100ns间隔 ≈ 10MHz采样率
        // fsleep(10);
        // msleep(50);
        // printk("RT thread: %d\n", current->pid);
        // u64 start = ktime_get_boottime_ns();
        
        IIC_process();
        cpu_relax();
        // u64 end = ktime_get_boottime_ns();
        // u64 delta = end - start;
        
        // 使用printk_ratelimited避免刷屏
        // if (delta > 1000) {
        //     printk_ratelimited(KERN_WARNING "IIC process delay: %lld ns\n", delta);
        // }
        
        // 每1000次循环让出CPU
        // if (++loop_count % 1000 == 0) {
        //     cond_resched();  // 安全让出CPU
        // }
        
        // 如果IIC_process很快，可以加一个极短的延时
        // 但不要用udelay/msleep，它们会阻塞
        // 可以用cpu_relax()让流水线休息
        // cpu_relax();
    }
    // preempt_enable();
    return 0;
}
#define IIC_SDA_PIN (iic_slave_dev.SDA_gpio)
#define IIC_SCL_PIN (iic_slave_dev.SCL_gpio)
#define HIGH 1
#define LOW 0
#define SI5351B_IIC_ADDR 0x70
#define MCP47CX_IIC_ADDR 0x60
typedef enum
{
    IIC_START = 0,
    IIC_STOP,
    IIC_ADDR,
    IIC_IDLE,
    IIC_ACK,
    IIC_NACK,
    IIC_SENDING,
    IIC_RECEIVING
} IIC_State;

// typedef enum
// {
//     I2C_KERNEL_READ = 0,
//     I2C_KERNEL_WRITE = 1,
//     I2C_KERNLE_WRITE_THEN_READ = 2
// } i2c_kernel_op_t;
// typedef struct iic_com_port
// {
//     u16 dev_addr; //I2C的设备地址
//     u16 reg_addr; // I2C操作的寄存器地址
//     i2c_kernel_op_t op;//操作类型
//     u8 data_len;    // 数据长度
//     u8 data[256];   // 存放每次获取的iicdata
//     u16 seq_num;    // 序列号
//     u8 status;      // 状态码
//     u64 timestamp;  // 时间戳
// }iic_data_t;
static iic_data_t iic_data;
DECLARE_WAIT_QUEUE_HEAD(iic_front_wait_queue);
unsigned char ReceiveAddr = 0;
unsigned char bit_count = 0;
unsigned char received_data = 0;//临时接收到的数据。
unsigned char Receive_data_count = 0;//临时存放收到的数据的计数，第一个数据总是地址。
unsigned char Opt_Addr = 0;

static IIC_State iic_state = IIC_IDLE;
static unsigned int SDABeforeState = 1, SCLBeforeState = 1;
static unsigned int SDACurrentState = 1, SCLCurrentState = 1,temp_SDACurrentState , temp_SCLCurrentState ;
static unsigned int iic_lastdata = 0;

unsigned long long i2c_scl_irq_coutner = 0;

irqreturn_t scl_gpio_handler(int irq, void * args)
{
    i2c_scl_irq_coutner++;
    return IRQ_RETVAL(IRQ_HANDLED);
}

static inline void IIC_SendAck(unsigned char ack)
{
    while (GET_I2C_SCL() == 1) {
        // cpu_relax();  // 轻量级等待，避免编译器优化
        if (kthread_should_stop())
        {
            return;
        }
    }
    // SET_IIC_SDA_OUT;
    // while (gpio_get_value(IIC_SCL_PIN) == 0);
    if (ack)
        SET_I2C_SDA_HIGH();
    else
        SET_I2C_SDA_LOW();
    //这里许哟啊kthread_should_stop()检查。等待，要不然有可能会卡死。
    
    // while (gpio_get_value(IIC_SCL_PIN) == 0) {
    //     // cpu_relax();  // }
    // while (gpio_get_value(IIC_SCL_PIN) == 1) {
    //     // cpu_relax();  // }
    //恢复SDA为输入状态。
    while (GET_I2C_SCL() == 0) {
        if (kthread_should_stop())
        {
            return;
        }
        // cpu_relax();
    }
    while (GET_I2C_SCL() == 1) {
        // cpu_relax();
        if (kthread_should_stop())
        {
            return;
        }
    }
    // SET_IIC_SDA_HIGH;
    SCLBeforeState = LOW;
    SCLCurrentState = LOW;
    SET_I2C_SDA_HIGH();
    // SET_IIC_SDA_IN;//恢复到输入的状态。
    
//     temp_SDACurrentState = gpio_get_value(IIC_SDA_PIN);
//     temp_SCLCurrentState = gpio_get_value(IIC_SCL_PIN);
//     printk(KERN_WARNING "Data %02x ", temp_SDACurrentState << 1 | temp_SCLCurrentState);
}
static unsigned long long SCL_counter = 0;
static inline void SCL_pin_edge_counter(void)
{
    if ((SCLBeforeState == LOW) && (SCLCurrentState == HIGH) || (SCLBeforeState == HIGH) && (SCLCurrentState == LOW))
    {
        SCL_counter++;
    }
}
static void IIC_process(void)
{
    
    //获取最新的电平状态。
    SDABeforeState = SDACurrentState;
    SCLBeforeState = SCLCurrentState;
    SDACurrentState = GET_I2C_SDA();
    SCLCurrentState = GET_I2C_SCL();

    SCL_pin_edge_counter();
    // if (iic_lastdata != (SDACurrentState << 1 | SCLCurrentState))
    // {
    //     // printk(KERN_WARNING "Data %02x ", SDACurrentState << 1 | SCLCurrentState);
    //     iic_lastdata = (SDABeforeState << 1) | SCLBeforeState;
    // }
    
    //SDA 高电平条变成低电平。即检测到SDA的下降沿 
    // 当前是START状态。
    /*
    if(iic_state == IIC_IDLE){
        sleep//睡眠，等待中断来唤醒。
        唤醒之后
        先gpio_get_value
        之后进行判断iic_state的状态是否有改变？
    }
     */
    // if (iic_state == IIC_IDLE)
    // {

    // }
    if (SDABeforeState == HIGH && SDACurrentState == LOW)
    {
        //并且两次的SCL电平都是高电平
        if (SCLCurrentState == HIGH && SCLBeforeState == HIGH)
        {
            iic_state = IIC_ADDR;
            //r如果是正确的起始那么就清除位计数和接收地址。
            bit_count = 0;
            ReceiveAddr = 0;
            Receive_data_count = 0;//如果开始电平那么就会收到新的数据。
        }
        // SCL 高电平变低电平。即检测到SCL的下降沿
    }
    //当前是 STOP 状态iic_state == IIC_STOP;
    /* 接收完成一帧数据 进入此状态 ，其实可以在这里触发中断如果有中断那么就切换到读取电平执行。可以在idle状态下进行休眠。*/
    if (SDABeforeState == LOW &&  SDACurrentState == HIGH)
    {
        if (SCLCurrentState == HIGH && SCLBeforeState == HIGH)
        {
            iic_state = IIC_IDLE;
            /* 将接收的数据写入缓冲区之中，并且发送出去 */
            //iic_data;
            // printk(KERN_INFO "receive DataLen:%d Address:%02x Reg:%02x\n",iic_data.data_len, iic_data.dev_addr, iic_data.reg_addr);
            // for (size_t i = 0; ((i < iic_data.data_len) && (i < sizeof(iic_data.data))); i++)
            // {
            //     printk(KERN_INFO "receive Data[%d]:%x\n",i,iic_data.data[i]);
            // }
            if (iic_data.data_len != 0)
            {
                /* log print for detect edge counter */
                printk(KERN_INFO "SCL_counter = %llu\n", SCL_counter);
                SCL_counter = 0;

                /* log print for detect edge counter */
                printk(KERN_INFO "SCL_counter = %llu\n", i2c_scl_irq_coutner);
                i2c_scl_irq_coutner = 0;

                int ret = iic_kernel_send_request(&iic_data);
                if (ret < 0) {
                    printk(KERN_ERR "Failed to send IIC data: %d\n", ret);
                }
            }
            
        }
    }
    
    //获取操作的地址IC_ADDR状态。
    if (iic_state == IIC_ADDR)
    {
        //IIC 接收开始
        if ( SCLBeforeState == LOW  &&  SCLCurrentState == HIGH)
        {
            bit_count++;
            ReceiveAddr = ReceiveAddr << 1;
            ReceiveAddr |= GET_I2C_SDA();//或者直接等于当前的SDACurrentState;
            // printk(KERN_WARNING "Data %02x ", ReceiveAddr);
            if (bit_count == 8)//如果读取了八次。那么就进入下一个状态。
            {
                // 判断是否是正确的地址。
                if ((ReceiveAddr & 0xFE) == SI5351B_IIC_ADDR || (ReceiveAddr & 0xFE) == MCP47CX_IIC_ADDR)
                {
                    //判断是读还是写
                    iic_data.dev_addr = (ReceiveAddr & 0xFE); /* 保存从机的地址 */
                    if (ReceiveAddr & 0x01)//读写位 1，主机读数据。从机发送数据。
                    {
                        // printk(KERN_WARNING "Data %02x ", ReceiveAddr);
                        iic_data.op = I2C_KERNEL_READ;
                        iic_state = IIC_SENDING;
                        bit_count = 0;
                        Receive_data_count = 0; //清除接收数据的大小。
                    }
                    else//读写位 0，主机写数据。从机接收数据
                    {
                        iic_data.op = I2C_KERNEL_WRITE;
                        iic_state = IIC_RECEIVING;
                        bit_count = 0;
                        Receive_data_count = 0; 
                    }
                    IIC_SendAck(0);//回复ACK。
                    goto fast_return;
                }
                else//如果地址错误。那么就返回NACK。
                {
                    IIC_SendAck(1);//回复NACK
                    iic_state = IIC_IDLE;//这里是输出的状态，
                }
            }
        }
    }
    //iic_state = IIC_RECEIVING;
    //如果是写模式那么这里第一个就是地址后面是数据
    //如果是读模式那么就需要一直发送。读模式也是用的写模式写进来的第一个地址。
    if (iic_state == IIC_RECEIVING)
    {
        if (SCLBeforeState == LOW && SCLCurrentState == HIGH)
        {
            // printk("inter\n");
            bit_count++;
            received_data = received_data << 1;
            received_data |= GET_I2C_SDA();//received_data |= SDACurrentState;//
            if (bit_count == 8)
            {
                Receive_data_count++;
                if (Receive_data_count == 1)
                {
                    // Opt_Addr = received_data;
                    iic_data.reg_addr = received_data;//更新操作的寄存器地址。
                }
                else
                {
                    if (Receive_data_count - 2 < sizeof(iic_data.data))
                    {
                        iic_data.data[Receive_data_count - 2] = received_data;//将接收的的数据保存起来。
                    }
                }
                IIC_SendAck(0);//回复0；
                if((Receive_data_count - 1) <= sizeof(iic_data.data))
                {
                    iic_data.data_len = Receive_data_count - 1;//每次回复完成之后都更新结构体的数据长度。
                }
                else
                {
                    iic_data.data_len = sizeof(iic_data.data);
                }
                // iic_data.data_len = Receive_data_count - 1; 
                bit_count = 0;
                received_data = 0;
                // if (Receive_data_count > 1)
                // {
                    // printk(KERN_WARNING "Data %02x\n", iic_data.data[Receive_data_count - 1]);
                // }
                //这里将数据写进入iic_ipc之中。
            }
        }
    }
    //iic_state = IIC_SENDING等待回复错误然后就是发送数据完成了。
    //主机读的时候先发送地址，后面会再次发送读请求。只需要使用最后接收的的地址作为发送的地址即可.
    // if (SCLBeforeState == LOW && SCLCurrentState == HIGH)
    // {
    //     bit_count++;
    //     count = 0;//
    // }
    //一直发送直到接收到NACK为止。这时候就会是发送数据完成。
    // int ret = 0;
    if (iic_state == IIC_SENDING)
    {
        // while (1)
        // {
        //     // ret = Send_Host_data(&Data_Buffer[Opt_Addr],1);
        //     Opt_Addr++;
        //     if (ret < 0)
        //     {
        //         break;
        //     }
        // }
        iic_state = IIC_IDLE;
    }
fast_return:
    return ;
}
//发送数据
// int Send_Host_data(uint8_t *arry,uint8_t len)
// {
//     uint8_t i;
//     SDA_Out();//IO口切换为输出
//     for(i=0;i<len;i++){
//        uint8_t j;
//        for(j=0;j<8;j++){  //单个字节的读取
//          while(IIC_R_SCL()==1);//等待SCL稳定在低电平  
//          IIC_W_SDA((arry[i] & (0x80 >> j)));
//          while( IIC_R_SCL()==0); //等待主机升高SCL    
//        }           
       
//        //接收应答
//        while(IIC_R_SCL()==1); //等待下一个低电平
//        IIC_W_SDA(1);//释放SDA的控制权，SDA空闲
//        while(IIC_R_SCL()==0);//等待SCL拉高来接收应答
       
//        //读取SDA上的ACK电平
//        SDA_IN();
//        if (IIC_R_SDA())//如果读到的是高电平，说明回复的是NACK, 则进入SIOP状态。
//        {
//             return -1;//如果回复的是NACJ;
            
//        }//如果读到的是低电平，则说明接收成功，那么就继续发送
//        else
//        {
//             return 0;//继续发送下一个字节
//        }
//     }
// }
// void IIC_SendData(unsigned char data)
// {
     
// }

// 此iic为输出的iic
/**
 * /iic_slave {
 *   compatible = "iic_slave";
 *   status = "okay";
 *   scl-gpios = <&gpio1 RK_PC0 GPIO_ACTIVE_LOW>;
 *   sda-gpios = <&gpio1 RK_PC1 GPIO_ACTIVE_LOW>;
 * };
 * 
 */
struct file_operations iic_slave_dev_fops = {
    .owner = THIS_MODULE,
    // .open = iic_slave_chrdev_open,
    // .release = iic_slave_chrdev_release,
    // .read = iic_slave_chrdev_read,
    // .write = iic_slave_chrdev_write,
};
static int iic_slave_chrdev_init(void)
{
    int ret = 0;
    const char *str;

    /* 设置GPIO引脚 */
    /* 获取设备节点 */
    iic_slave_dev.iic_slave_node = of_find_node_by_path("/iic_slave");
    if (iic_slave_dev.iic_slave_node == NULL)
    {
        printk(KERN_ERR "Can't find iic_slave node.\n");
        return -EINVAL;
    }
    /* 读取status状态属性 */
    ret = of_property_read_string(iic_slave_dev.iic_slave_node, "status", &str);
    if (ret < 0) {
        printk(KERN_ERR "Can't get status property.\n");
        of_node_put(iic_slave_dev.iic_slave_node);
        return -EINVAL;
    }
    /* 判断状态属性 */
    if (strcmp(str, "okay"))
    {
        printk(KERN_ERR "status property is not okay.\n");
        of_node_put(iic_slave_dev.iic_slave_node);
        return -EINVAL;
    }
    /* 获取company属性 */
    ret = of_property_read_string(iic_slave_dev.iic_slave_node, "compatible", &str);
    if (ret < 0)
    {
        printk(KERN_ERR "Can't get compatible property.\n");
        of_node_put(iic_slave_dev.iic_slave_node);
        return -EINVAL;
    }
    /* 判断compatible属性*/
    if (strcmp(str, "Si5351B_IIC_RX"))
    {
        printk(KERN_ERR "compatible property is not Si5351B_IIC_RX.\n");
        of_node_put(iic_slave_dev.iic_slave_node);
        return -EINVAL;
    }

    /**
     * @brief LAST ADD IRQ TEST
     * 
     */
    iic_slave_dev.SCL_gpio = of_get_named_gpio(iic_slave_dev.iic_slave_node, "scl-gpios", 0);
    if (iic_slave_dev.SCL_gpio < 0)
    {   
        printk(KERN_ERR "Can't get SCL gpio.\n");
        of_node_put(iic_slave_dev.iic_slave_node);
        return -EINVAL;
    }

    int irq = gpio_to_irq(iic_slave_dev.SCL_gpio);
    ret = request_irq(irq, scl_gpio_handler, IRQF_TRIGGER_FALLING | IRQF_TRIGGER_RISING , "SCL_irq", NULL);
    if(ret < 0 )
    {
        printk("request—irq is failed\n");
        return ret;
    }
    // iic_slave_dev.SCL_gpio = of_get_named_gpio(iic_slave_dev.iic_slave_node, "scl-gpios", 0);
    // if (iic_slave_dev.SCL_gpio < 0)
    // {   
    //     printk(KERN_ERR "Can't get SCL gpio.\n");
    //     of_node_put(iic_slave_dev.iic_slave_node);
    //     return -EINVAL;
    // }
    
    // iic_slave_dev.SDA_gpio = of_get_named_gpio(iic_slave_dev.iic_slave_node, "sda-gpios", 0);
    // if (iic_slave_dev.SDA_gpio < 0)
    // {
    //     printk(KERN_ERR "Can't get SDA gpio.\n");
    //     of_node_put(iic_slave_dev.iic_slave_node);
    //     return -EINVAL;
    // }
    
    // ret = gpio_request(iic_slave_dev.SCL_gpio, "SCL-GPIO");
    // if (ret)
    // {
    //     printk(KERN_ERR "Can't request SCL gpio.\n");
    //     of_node_put(iic_slave_dev.iic_slave_node);
    //     return -EINVAL;
    // }
    // ret = gpio_request(iic_slave_dev.SDA_gpio, "SDA-GPIO");
    // if (ret)
    // {
    //     printk(KERN_ERR "Can't request SDA gpio.\n");
    //     of_node_put(iic_slave_dev.iic_slave_node);
    //     gpio_free(iic_slave_dev.SCL_gpio);
    //     return -EINVAL;
    // }
    /* 设置两个引脚为输入 */

    
    //设置引脚
    ret = i2c_gpio_remap_init();
    if (ret) {
        printk(KERN_ERR "i2c_gpio_remap_init failed: %d\n", ret);
        of_node_put(iic_slave_dev.iic_slave_node);
        return ret;
    }
    /* 字符设备创建 */

    if (iic_slave_dev.major)
    {
        iic_slave_dev.dev_id = MKDEV(iic_slave_dev.major, 0);
        ret = register_chrdev_region(iic_slave_dev.dev_id, 1, "Si5351B_IIC_RX");
        if (ret < 0)
        {
            printk(KERN_ERR "Can't register Si5351B IIC RX dev.\n");
            goto free_iic_gpio;
        }
    }
    else
    {
        ret = alloc_chrdev_region(&iic_slave_dev.dev_id, 0, 1, "Si5351B_IIC_RX");
        if (ret < 0)
        {
            printk(KERN_ERR "Can't alloc Si5351B IIC RX dev.\n");
            goto free_iic_gpio;
        }
        iic_slave_dev.major = MAJOR(iic_slave_dev.dev_id);
        iic_slave_dev.minor = MINOR(iic_slave_dev.dev_id);
    }
    iic_slave_dev.cdev.owner = THIS_MODULE;
    cdev_init(&iic_slave_dev.cdev, &iic_slave_dev_fops);
    ret = cdev_add(&iic_slave_dev.cdev, iic_slave_dev.dev_id, 1);
    if (ret < 0 )
    {
        goto unregister_iic_slave_chrdev;
    }
    iic_slave_dev.class = class_create(THIS_MODULE, "Si5351B_IIC_RX");
    if (IS_ERR(iic_slave_dev.class))
    {
        goto del_iic_slave_cdev;
    }
    iic_slave_dev.device = device_create(iic_slave_dev.class, NULL, iic_slave_dev.dev_id, NULL, "Si5351B_IIC_RX");
    if (IS_ERR(iic_slave_dev.device))
    {
        goto destroy_iic_slave_class;
    }
    return 0;
destroy_iic_slave_class:
    class_destroy(iic_slave_dev.class);
del_iic_slave_cdev:
    cdev_del(&iic_slave_dev.cdev);
unregister_iic_slave_chrdev:
    unregister_chrdev_region(iic_slave_dev.dev_id, 1);
free_iic_gpio:
    i2c_gpio_unmap();
    // gpio_free(iic_slave_dev.SCL_gpio);
    // gpio_free(iic_slave_dev.SDA_gpio);
    return ret;
}
static void iic_slave_chrdev_exit(void)
{
    
    device_destroy(iic_slave_dev.class, iic_slave_dev.dev_id);
    class_destroy(iic_slave_dev.class);
    cdev_del(&iic_slave_dev.cdev);
    unregister_chrdev_region(iic_slave_dev.dev_id, 1);
    i2c_gpio_unmap();
}

static int __init Si5351_IIC_Rx_init(void) {
    //先进行硬件设备相关的获取，
    int ret = 0;

    printk(KERN_INFO "Frontend: Starting IIC slave module\n");

    ret = iic_slave_chrdev_init();
    if (ret)
    {
        printk(KERN_INFO "Si5351B IIC RX module chrdev init fail !!!\n");
        goto iic_slave_chrdev_init_failed;
    }
    wait_for_ipc = get_ipc_ready(); 
    if (!wait_for_ipc) {
        printk(KERN_ERR "Si5351_IIC_Rx_init: Failed to get IPC ready completion\n");
        ret = -EFAULT;
        goto iic_slave_chrdev_init_failed;
    }
    
    // wait_for_completion(wait_for_ipc);
    unsigned long timeout = wait_for_completion_timeout(wait_for_ipc, 
                                                    msecs_to_jiffies(10000));
    if (timeout == 0) {
        printk(KERN_ERR "Si5351_IIC_Rx_init: Timeout waiting for probe\n");
        ret = -ETIMEDOUT;
        goto iic_slave_chrdev_init_failed;
    }

    printk(KERN_INFO "Si5351B IIC RX module chrdev init successful !!!\n");
    /* 这里需要注意其他模块初始化的顺序 */
    /* 通信模块必须先比 si5351a 模块先启动， 而 si5351a 模块必须比 iic_slave 模块先启动 ，这里可以先引用其他模块让其他模块先启动*/
    printk(KERN_INFO "Start load Si5351B IIC RX rtthread.\n");
    IICRX_task = kthread_run(IIC_Rx_rtthread_func, NULL, "IIC_Rx_rtthread");
    if (IS_ERR(IICRX_task)) {
        printk(KERN_ERR "Failed to create Si5351B IIC RX RT thread.\n");
        ret = PTR_ERR(IICRX_task);
        goto iic_rx_rtthread_func_failed;
    }
    printk(KERN_INFO "Si5351B IIC RX module loaded\n");
    return 0;

iic_rx_rtthread_func_failed:
    iic_slave_chrdev_exit();
iic_slave_chrdev_init_failed:
    return ret;
}

static void __exit Si5351_IIC_Rx_exit(void) {
    // rt_thread_stop(IICRX_task);
    if (IICRX_task) {
        kthread_stop(IICRX_task);
    }
    iic_slave_chrdev_exit();
    printk("Si5351B IIC RX module unload.\n");
}

module_init(Si5351_IIC_Rx_init);
module_exit(Si5351_IIC_Rx_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Harn");
MODULE_DESCRIPTION("A simple Si5351B to Si5351A module");
MODULE_VERSION("1.0.0");
