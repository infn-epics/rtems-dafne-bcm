#include "bcmSim.h"

#include <math.h>
#include <string.h>

namespace bcm {

bool SimTsw::read16(unsigned offset, uint16_t *value)
{
    *value = present ? word : 0xffff;
    return present && offset == 0;
}

/* ---- HiADC ---- */

SimAdc::SimAdc() : present(true), swapped(false) { memset(module_, 0, sizeof module_); }

void SimAdc::strobe(int number, const int16_t counts[kAdcChannels])
{
    Module &m = module_[number];
    for (int g = 0; g < 4; g++) {
        if (!(m.strobeEnable >> (2 * g) & 2)) continue;     /* 0xaa: external strobe */
        if (m.held >> g & 1) { m.strobed |= 1u << g; continue; }
        m.held |= 1u << g;
        memcpy(m.input + 4 * g, counts + 4 * g, 4 * sizeof *counts);
    }
}

bool SimAdc::read16(unsigned offset, uint16_t *value)
{
    *value = 0xffff;
    if (!present || offset >= 0x200) return false;
    Module &m = module_[offset >> 8];
    unsigned reg = offset & 0xff;
    uint16_t v = 0;
    if (reg < 0x40) {
        v = (uint16_t) m.input[m.selected];
        if (!(m.control & 0x04)) v &= 0x0fff;               /* no sign extension */
        m.selected = (reg & 0x1f) >> 1;
        if (reg >= 0x20) {                                  /* back to tracking */
            m.held &= ~(1u << (m.selected / 4));
            /* the driver tracks each group with one access, at 0x38..0x3e */
            if (reg >= 0x38) m.held &= ~(1u << ((reg - 0x38) >> 1));
        }
    } else if (reg == 0x40) {
        v = m.held << 8 | m.strobed << 12;
    } else if (reg == 0x42) {
        v = m.control;
    } else if (reg == 0x50) {
        v = m.strobeEnable;
    }
    *value = swapped ? (uint16_t) (v << 8 | v >> 8) : v;
    return true;
}

bool SimAdc::write16(unsigned offset, uint16_t value)
{
    if (!present || offset >= 0x200) return false;
    Module &m = module_[offset >> 8];
    unsigned reg = offset & 0xff;
    if (reg < 0x20) m.selected = reg >> 1;
    else if (reg == 0x40 && value & 0x10) memset(&m, 0, sizeof m);
    else if (reg == 0x40 && value & 0x20) m.held = m.strobed = 0;
    else if (reg == 0x42) m.control = value;
    else if (reg == 0x50) m.strobeEnable = value;
    return true;
}

/* ---- VMIO12 ---- */

SimCarrier::SimCarrier() : present(true), glitches(0), tooFast(0), noise(40), settled_(true), seed_(1)
{
    memset(cio_, 0, sizeof cio_);
    for (int i = 0; i < 4; i++) cio_[i].reset = true;
}

/* data registers: A 0x0d, B 0x0e, C 0x0f */
static int dataRegister(unsigned offset)
{
    switch (offset & 0x3f) {
    case 0x21: return 0x0d;
    case 0x11: return 0x0e;
    case 0x01: return 0x0f;
    }
    return -1;
}

bool SimCarrier::read8(unsigned offset, uint8_t *value)
{
    *value = 0xff;
    if (!present || offset >= 0x100) return false;
    if (!settled_) tooFast++;
    bool wrong = !settled_;
    settled_ = false;
    Cio &c = cio_[offset >> 6];
    int data = dataRegister(offset);
    if (wrong) return true;
    if (data >= 0) {
        *value = c.reg[data] | (data == 0x0f ? 0xf0 : 0);   /* high nibble reads as 1 */
    } else if ((offset & 0x3f) == 0x31) {
        *value = c.reset ? 1 : c.reg[c.pointer];
        c.selected = false;
    } else {
        return false;
    }
    seed_ = seed_ * 1103515245u + 12345u;       /* as the real board */
    if (noise && (seed_ >> 16) % noise == 0) *value |= 1u << (seed_ >> 28 & 7);
    return true;
}

bool SimCarrier::write8(unsigned offset, uint8_t value)
{
    if (!present || offset >= 0x100) return false;
    if (!settled_) tooFast++;
    settled_ = false;
    Cio &c = cio_[offset >> 6];
    int data = dataRegister(offset);
    if (data == 0x0f) {
        uint8_t writable = ~(value >> 4) & 0x0f;
        c.reg[data] = (c.reg[data] & ~writable) | (value & writable);
    } else if (data >= 0) {
        c.reg[data] = value;
    } else if ((offset & 0x3f) != 0x31) {
        return false;
    } else if (!c.selected && !c.reset) {
        c.pointer = value & 0x3f;
        c.selected = true;
    } else if (c.reset) {                                   /* only the reset bit works */
        if (!(value & 1)) { c.reset = false; c.selected = false; }
    } else {
        c.selected = false;
        if (c.pointer == 0 && value & 1) {
            memset(c.reg, 0, sizeof c.reg);
            c.reset = true;
            c.pointer = 0;
        } else {
            if (c.pointer == 1 && value == 0x94 && !c.reg[0x0d] && !c.reg[0x0e] && !c.reg[0x0f])
                glitches++;
            c.reg[c.pointer] = value;
        }
    }
    return true;
}

unsigned SimCarrier::port(int number) const
{
    const Cio &c = cio_[number / 2];
    if (c.reg[1] != 0x94) return 0;
    if (number % 2) return (uint8_t) ((c.reg[0x0e] ^ c.reg[0x2a]) & ~c.reg[0x2b]);
    return (uint8_t) ((c.reg[0x0d] ^ c.reg[0x22]) & ~c.reg[0x23]) |
           ((c.reg[0x0f] ^ c.reg[0x05]) & ~c.reg[0x06] & 0x0f) << 8;
}

/* ---- beam ---- */

double SimBeam::noise()
{
    seed_ = seed_ * 1103515245u + 12345u;
    return (seed_ >> 16 & 0x7fff) / 32768.0 - 0.5;
}

void SimBeam::shoot(uint16_t tsw, const uint8_t lines[kMonitors], SimAdc *adc, int monModule,
                    int calModule)
{
    Timing t = decodeTsw(tsw);
    unsigned path = monitorsOnPath(t.state, t.mode);
    int16_t mon[kAdcChannels] = {0}, cal[kAdcChannels] = {0};
    for (int m = 0; m < kMonitors; m++) {
        /* about 1 nC, 0.45 V/nC at 20 dB, 10 V full scale; other gains scale it */
        int dB = bitsToGain(lines[m]);
        double gain = dB < 0 ? 0.0 : 0.45 * pow(10.0, (dB - 20) / 20.0);
        double volts = path >> m & 1 ? (1.0 + 0.1 * noise()) * gain : 0.0;
        if (lines[m] >> LineInvert & 1) volts = -volts;
        double counts = -volts * 204.8 - 2.0 + noise();
        mon[m] = (int16_t) (counts < -2048 ? -2048 : counts > 2047 ? 2047 : counts);
        cal[m] = (int16_t) (6.5 * gain * 204.8 + noise());
    }
    adc->strobe(monModule, mon);
    adc->strobe(calModule, cal);
}

} /* namespace bcm */
