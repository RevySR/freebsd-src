.PATH:		${SRCTOP}/sys/dev/iicbus/rtc
KMOD		= ds13rtc
SRCS		= ds13rtc.c bus_if.h clock_if.h device_if.h iicbus_if.h ofw_bus_if.h opt_platform.h
SRCS		+= clknode_if.h nvmem_if.h opt_clk.h opt_nvmem.h

.include <bsd.kmod.mk>
