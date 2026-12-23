/* Register level simulation of the boards of dante064 */
#ifndef BCM_SIM_H
#define BCM_SIM_H

#include "bcmCore.h"

namespace bcm {

class SimTsw : public BusIo {
public:
    SimTsw() : word(0), present(true) {}
    bool read16(unsigned offset, uint16_t *value);
    bool write16(unsigned, uint16_t) { return false; }
    bool read8(unsigned, uint8_t *) { return false; }
    bool write8(unsigned, uint8_t) { return false; }
    uint16_t word;
    bool present;
};

/* IP carrier with HiADC modules in slots 0 and 1 */
class SimAdc : public BusIo {
public:
    SimAdc();
    bool read16(unsigned offset, uint16_t *value);
    bool write16(unsigned offset, uint16_t value);
    bool read8(unsigned, uint8_t *) { return false; }
    bool write8(unsigned, uint8_t) { return false; }
    void strobe(int module, const int16_t counts[kAdcChannels]);
    bool present, swapped;
private:
    struct Module {
        uint16_t control, strobeEnable;
        unsigned held, strobed;         /* groups of four channels */
        int selected;
        int16_t input[kAdcChannels];
    } module_[2];
};

/* VMIO12 carrier: four Z8536 */
class SimCarrier : public BusIo {
public:
    SimCarrier();
    bool read16(unsigned, uint16_t *) { return false; }
    bool write16(unsigned, uint16_t) { return false; }
    bool read8(unsigned offset, uint8_t *value);
    bool write8(unsigned offset, uint8_t value);
    void settle() { settled_ = true; }
    /* what the Bergoz modules see; 0 on the lines that are not driven */
    unsigned port(int number) const;
    bool present;
    int glitches;                       /* lines enabled with all outputs at 0 */
    int tooFast;                        /* accesses without a pause: wrong data */
    int noise;                          /* an extra bit about every noise readings, 0 never */
private:
    bool settled_;
    uint32_t seed_;
    struct Cio { uint8_t reg[64], pointer; bool selected, reset; } cio_[4];
};

/* pulses of the LINAC: a charge on the monitors of the current path */
class SimBeam {
public:
    SimBeam() : seed_(1) {}
    void shoot(uint16_t tsw, const uint8_t lines[kMonitors], int16_t mon[kAdcChannels],
               int16_t cal[kAdcChannels]);
private:
    double noise();
    uint32_t seed_;
};

} /* namespace bcm */
#endif
