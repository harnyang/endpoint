export ARCH=arm64  
export CROSS_COMPILE=/home/harn/HZ-RK3562-LINUX_5.10_SDK_250930_V1.5/prebuilts/gcc/linux-x86/aarch64/gcc-arm-10.3-2021.07-x86_64-aarch64-none-linux-gnu/bin/aarch64-none-linux-gnu-
KDIR := /home/harn/HZ-RK3562-LINUX_5.10_SDK_250930_V1.5/kernel
PWD ?= $(shell pwd)
obj-m += Si5351A_control.o
# obj-m += IICKernelAPP.o
# obj-m += iic_data_ipc.o
build: kernel_modules

kernel_modules:
	$(MAKE) -C $(KDIR) M=$(PWD) modules
clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
# export ARCH=arm64  
# export CROSS_COMPILE=aarch64-linux-gnu-  
# obj-m += IICKernelAPP.o    #helloworld.c对应.o文件的名称。名称要保持一致。
# KDIR := /home/harn/rk3562/kernel   #内核源码所在虚拟机ubuntu的实际路径
# PWD ?= $(shell pwd)
# all:
#     make -C $(KDIR) M=$(PWD) modules    #make操作
# clean:
#     make -C $(KDIR) M=$(PWD) clean    #make clean操作
