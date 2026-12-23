TOP = .
include $(TOP)/configure/CONFIG
DIRS := configure bcmSup
bcmSup_DEPEND_DIRS = configure
include $(TOP)/configure/RULES_TOP
