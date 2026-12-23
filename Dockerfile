# RTEMS-pc686 generic IOC with the beam charge monitors, for dante064.
#   docker build --platform linux/amd64 -t infn-epics-ioc-rtems-pc686:bcm .
ARG DEVELOPER=ghcr.io/infn-epics/infn-epics-ioc-rtems-pc686-developer:rtems-v0.1.1
ARG RUNTIME=ghcr.io/infn-epics/infn-epics-ioc-rtems-pc686:rtems-v0.2.0

FROM ${DEVELOPER} AS build
COPY configure ${SUPPORT}/DafneBcm/configure
COPY bcmSup ${SUPPORT}/DafneBcm/bcmSup
COPY Makefile ${SUPPORT}/DafneBcm/
COPY ibek/DafneBcm.ibek.support.yaml /epics/ibek-defs/
RUN cd ${SUPPORT} && \
    cp CaenV965/configure/RELEASE.local DafneBcm/configure/ && \
    make -C DafneBcm && \
    test -f DafneBcm/lib/RTEMS-pc686/libbcm.a && \
    echo "DAFNEBCM = ${SUPPORT}/DafneBcm" >> configure/RELEASE && \
    { test ! -f configure/RELEASE.shell || \
      echo "export DAFNEBCM=${SUPPORT}/DafneBcm" >> configure/RELEASE.shell; } && \
    echo bcm.dbd >> configure/dbd_list && \
    echo bcm >> configure/lib_list && \
    make -C /epics/ioc clean && make -C /epics/ioc && \
    test -f /epics/ioc/bin/RTEMS-pc686/ioc.boot

FROM ${RUNTIME} AS runtime
# the whole IOC of the build stage: binary, dbd and module list belong together
COPY --from=build --chown=1000:1000 /epics/ioc/bin /epics/ioc/bin
COPY --from=build --chown=1000:1000 /epics/ioc/dbd /epics/ioc/dbd
COPY --from=build --chown=1000:1000 /epics/support/configure /epics/support/configure
COPY --from=build --chown=1000:1000 /epics/support/DafneBcm/db /epics/support/DafneBcm/db
COPY --from=build --chown=1000:1000 /epics/ibek-defs /epics/ibek-defs
