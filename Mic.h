#ifndef MIC_H
#define MIC_H

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <cstdlib>
#include <iostream>

// Everything lives in namespace mic so it cannot clash with names that
// Spider.cpp may already define (e.g. its own DE1SoCfpga class).
namespace mic
{

// Physical base of the lightweight HPS-to-FPGA bridge and its size
const unsigned int LW_BRIDGE_BASE = 0xFF200000;
const unsigned int LW_BRIDGE_SPAN = 0x00200000;

// Offset of the ADC controller from the bridge base.
// MUST match the Base address of the ADC in Platform Designer.
const unsigned int ADC_OFFSET = 0x00001000;

// ADC channels the two sound detectors (ENVELOPE pins) are wired to
const unsigned int FRONT_CH = 1;
const unsigned int BACK_CH  = 0;

// RAII wrapper around /dev/mem + mmap of the lightweight bridge
class Bridge
{
    char *pBase;
    int fd;

public:
    Bridge()
    {
        fd = open("/dev/mem", (O_RDWR | O_SYNC));
        if (fd == -1)
        {
            std::cout << "ERROR: could not open /dev/mem (run as root)..." << std::endl;
            exit(1);
        }

        pBase = (char *)mmap(NULL, LW_BRIDGE_SPAN, (PROT_READ | PROT_WRITE),
                             MAP_SHARED, fd, LW_BRIDGE_BASE);
        if (pBase == MAP_FAILED)
        {
            std::cout << "ERROR: mmap() failed..." << std::endl;
            close(fd);
            exit(1);
        }
    }

    ~Bridge()
    {
        if (munmap(pBase, LW_BRIDGE_SPAN) != 0)
            std::cout << "ERROR: munmap() failed..." << std::endl;
        close(fd);
    }

    Bridge(const Bridge &) = delete;
    Bridge &operator=(const Bridge &) = delete;

    void write(unsigned int offset, int value)
    {
        *(volatile unsigned int *)(pBase + offset) = value;
    }

    int read(unsigned int offset)
    {
        return *(volatile unsigned int *)(pBase + offset);
    }
};

// ADC controller: channel N result at offset 4*N, write 1 to offset 4
// to keep converting all channels continuously
class AdcPort
{
    Bridge &bus;
    unsigned int off;

public:
    AdcPort(Bridge &b, unsigned int offset) : bus(b), off(offset)
    {
        bus.write(off + 0x4, 1);
        usleep(1000);   // give the first conversion time to finish
    }

    // Raw 12-bit result (0 to 4095)
    unsigned int readRaw(unsigned int channel)
    {
        return bus.read(off + 4 * (channel & 0x7)) & 0xFFF;
    }

    // Average of several readings, to smooth out the envelope ripple
    unsigned int average(unsigned int channel, unsigned int samples = 8)
    {
        unsigned int sum = 0;
        for (unsigned int i = 0; i < samples; ++i)
        {
            sum += readRaw(channel);
            usleep(1000);
        }
        return sum / samples;
    }
};

} // namespace mic

#endif