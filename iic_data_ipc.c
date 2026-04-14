
#include <linux/module.h>
#include <linux/init.h>
#include <linux/kthread.h>
#include <linux/jiffies.h>
#include <linux/mutex.h>
#include <linux/rcupdate.h>
#include "iic_data_ipc.h"


/**
 * @warning 此实现采用无锁编程,所以只支持单生产者,单消费者的实现.
 * 如果需要多生产者多消费者访问,需要加上mutex锁或者 使用信号量进行同步.
 * 
 */

//必须保证其他两个模块在此模块加载之后再加载。
static DECLARE_COMPLETION(wait_init_completion);
static iic_ipc_t __rcu *iic_ipc = NULL;
static DEFINE_MUTEX(ipc_mutex); // 保护iic_ipc的互斥锁
struct completion *get_ipc_ready(void)
{
    return &wait_init_completion;
}
EXPORT_SYMBOL(get_ipc_ready);
static void init_ring_buffer(iic_ring_buffer_t * ring_buffer)
{
    atomic_set(&ring_buffer->head, 0);
    atomic_set(&ring_buffer->tail, 0);
    atomic_set(&ring_buffer->count, 0);
    spin_lock_init(&ring_buffer->lock);
    init_waitqueue_head(&ring_buffer->waitqueue);
    memset(ring_buffer->iic_buffer, 0, sizeof(ring_buffer->iic_buffer));
}
static inline int ring_buffer_is_full(iic_ring_buffer_t *ring_buffer)
{
    return (atomic_read(&ring_buffer->count) >= IIC_RING_BUFFER_SIZE);
}

static inline int ring_buffer_is_empty(iic_ring_buffer_t *ring_buffer)
{
    return (atomic_read(&ring_buffer->count) <= 0);
}
/**
 * @brief 发送信号到环形缓冲区的实现
 * 
 * @param send 
 * @return int 
 */
int iic_kernel_send_request(iic_data_t *send)
{
    int ret = 0;
    int head, next_head;
    unsigned long flags;
    iic_ipc_t *ipc;
    iic_ring_buffer_t *ring_buffer;

    if (!send) {
        return -EINVAL;
    }

    rcu_read_lock();
    ipc = rcu_dereference(iic_ipc);
    if (!ipc) {
        ret = -ENODEV;
        goto iic_send_exit_unlock;
    }
    if (atomic_read(&ipc->shutdown)) {
        ret = -ESHUTDOWN;
        goto iic_send_exit_unlock;
    }

    ring_buffer = &ipc->request_buffer;
    spin_lock_irqsave(&ring_buffer->lock, flags);
    if (ring_buffer_is_full(ring_buffer)) {
        ret = -EBUSY;
        spin_unlock_irqrestore(&ring_buffer->lock, flags);
        goto iic_send_exit_unlock;
    }
    head = atomic_read(&ring_buffer->head);
    next_head = (head + 1) % IIC_RING_BUFFER_SIZE;

    memcpy(&ring_buffer->iic_buffer[head], send, sizeof(iic_data_t));
    ring_buffer->iic_buffer[head].timestamp = get_jiffies_64();

    smp_wmb();//内存屏障

    atomic_set(&ring_buffer->head, next_head);
    atomic_inc(&ring_buffer->count);
    spin_unlock_irqrestore(&ring_buffer->lock, flags);

    wake_up_interruptible(&ring_buffer->waitqueue);//唤醒等待队列

    ret = 0;
iic_send_exit_unlock:
    rcu_read_unlock();
    return ret;
}
EXPORT_SYMBOL(iic_kernel_send_request);
/**
 * @brief 从环形缓冲区接收数据。
 * 
 * @param receive 
 * @return int 
 */
int iic_kernel_receive_request(iic_data_t *receive)
{
    int ret = 0;
    int tail, next_tail;
    unsigned long flags;
    iic_ipc_t *ipc;
    iic_ring_buffer_t *ring_buffer;

    if (!receive) {
        return -EINVAL;
    }

    rcu_read_lock();
    ipc = rcu_dereference(iic_ipc);
    if (!ipc) {
        ret = -ENODEV;
        goto iic_receive_exit_unlock;
    }
    if (atomic_read(&ipc->shutdown)) {
        ret = -ESHUTDOWN;
        goto iic_receive_exit_unlock;
    }

    ring_buffer = &ipc->request_buffer;
    spin_lock_irqsave(&ring_buffer->lock, flags);

    if (ring_buffer_is_empty(ring_buffer)) {
        ret = -ENODATA;
        spin_unlock_irqrestore(&ring_buffer->lock, flags);
        goto iic_receive_exit_unlock;
    }
    
    tail = atomic_read(&ring_buffer->tail);
    next_tail = (tail + 1) % IIC_RING_BUFFER_SIZE;

    memcpy(receive, &ring_buffer->iic_buffer[tail], sizeof(iic_data_t));

    smp_wmb();
    atomic_set(&ring_buffer->tail, next_tail);
    atomic_dec(&ring_buffer->count);
    spin_unlock_irqrestore(&ring_buffer->lock, flags);

    ret = 0;
iic_receive_exit_unlock:
    rcu_read_unlock();
    return ret;
}
EXPORT_SYMBOL(iic_kernel_receive_request);

int iic_ipc_register_consumer(struct task_struct *consumer_thread)
{
    int ret = 0;
    iic_ipc_t *ipc;
    
    mutex_lock(&ipc_mutex);
    ipc = rcu_dereference_protected(iic_ipc, lockdep_is_held(&ipc_mutex));
    if (!ipc) {
        ret = -EINVAL;
        mutex_unlock(&ipc_mutex);
        goto exit;
    }
    ipc->consumer_thread = consumer_thread;
    mutex_unlock(&ipc_mutex);
    
    printk(KERN_INFO "iic_ipc: Consumer thread registered\n");
    
exit:
    return ret;
}
EXPORT_SYMBOL(iic_ipc_register_consumer);
int iic_ipc_init(void)
{
     int ret = 0;
     iic_ipc_t *ipc;

     mutex_lock(&ipc_mutex);

     ipc = rcu_dereference_protected(iic_ipc, lockdep_is_held(&ipc_mutex));
     if (ipc)
     {
        ret = 0;
        printk(KERN_ERR "iic_ipc_init: IPC already initialized\n");
        complete_all(&wait_init_completion);
        mutex_unlock(&ipc_mutex);
        return 0;
     }

     printk(KERN_INFO "iic_ipc_init: Start IPC init\n");

     ipc = kzalloc(sizeof(iic_ipc_t), GFP_KERNEL);
     if (!ipc)
     {
        ret = -ENOMEM;
        printk(KERN_ERR "iic_ipc_init: kzalloc failed\n");
        goto ipc_init_exit;
     }
     
     //这里怎么将消费者线程的task_struct 结构进行初始化。

     init_ring_buffer(&ipc->request_buffer);
     init_ring_buffer(&ipc->response_buffer);
     atomic_set(&ipc->shutdown, 0);
    //  init_completion(&iic_ipc->completion);
     ipc->consumer_thread = NULL;
     //这里将消费者进程进行唤醒。
     rcu_assign_pointer(iic_ipc, ipc);
     complete_all(&wait_init_completion);
     printk(KERN_INFO "iic_ipc_init: IPC initialized successfully\n");

     mutex_unlock(&ipc_mutex);
     return 0;

ipc_init_exit:
    complete_all(&wait_init_completion);
    kfree(ipc);
    RCU_INIT_POINTER(iic_ipc, NULL);
    mutex_unlock(&ipc_mutex);
    return ret;
}
EXPORT_SYMBOL(iic_ipc_init);

void iic_ipc_exit(void)
{
    iic_ipc_t *ipc;

    mutex_lock(&ipc_mutex);
    ipc = rcu_dereference_protected(iic_ipc, lockdep_is_held(&ipc_mutex));
    if (!ipc) {
        mutex_unlock(&ipc_mutex);
        return;
    }

    printk(KERN_INFO "Cleaning up iic Kernel IPC\n");

    atomic_set(&ipc->shutdown, 1);
    wake_up_interruptible_all(&ipc->request_buffer.waitqueue);
    wake_up_interruptible_all(&ipc->response_buffer.waitqueue);
    RCU_INIT_POINTER(iic_ipc, NULL);
    mutex_unlock(&ipc_mutex);

    synchronize_rcu();
    kfree(ipc);
    printk(KERN_INFO "iic_ipc:IPC cleaned up\n");
}
EXPORT_SYMBOL(iic_ipc_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Harn");
MODULE_DESCRIPTION("IIC Kernel IPC Module");
MODULE_VERSION("1.0.0a");
