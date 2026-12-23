TOP=..
include $(TOP)/configure/CONFIG
#=======================================
LIBRARY_IOC_RTEMS += bcm
LIBRARY_IOC_vxWorks += bcm
# simulator only, where asyn is built for the host
ifneq ($(wildcard $(ASYN)/lib/$(EPICS_HOST_ARCH)),)
LIBRARY_IOC_Linux += bcm
LIBRARY_IOC_Darwin += bcm
endif

bcm_SRCS += bcmCore.cpp
bcm_SRCS += bcmSim.cpp
bcm_SRCS += drvBcm.cpp
bcm_SRCS += ntpModel.cpp
bcm_SRCS += ntpClock.cpp

bcm_LIBS += asyn
bcm_LIBS += $(EPICS_BASE_IOC_LIBS)

DBD += bcm.dbd
DB += bcm.template
DB += bcmMonitor.template
#=======================================
include $(TOP)/configure/RULES
