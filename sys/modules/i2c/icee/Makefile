.PATH:	${SRCTOP}/sys/dev/iicbus
KMOD=	icee
SRCS=	icee.c

SRCS+=	\
	bus_if.h \
	device_if.h \
	iicbus_if.h \
	nvmem_if.h \
	ofw_bus_if.h \
	opt_nvmem.h \
	opt_platform.h \

.include <bsd.kmod.mk>
