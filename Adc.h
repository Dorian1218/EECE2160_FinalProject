#ifndef ADC_H
#define ADC_H

#include <unistd.h>
#include <stdlib.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <iostream>

// Reads the memory-mapped ADC (adc_slave at 0x1000 on the lightweight bridge).
// It makes its own mapping of /dev/mem, so it does not depend on MMap.h.
class AdcReader
{
    static const unsigned int LW_BASE = 0xFF200000;   // lightweight bridge base
    static const unsigned int LW_SPAN = 0x00200000;
    static const unsigned int ADC_OFF = 0x00001000;   // adc_slave base in Platform Designer

    char *pBase;
    int fd;

public:
    AdcReader()
    {
        fd = open("/dev/mem", (O_RDWR | O_SYNC));
        if (fd == -1)
        {
            std::cout << "ERROR: could not open /dev/mem (run with sudo)" << std::endl;
            exit(1);
        }
        pBase = (char *)mmap(NULL, LW_SPAN, (PROT_READ | PROT_WRITE),
                             MAP_SHARED, fd, LW_BASE);
        if (pBase == MAP_FAILED)
        {
            std::cout << "ERROR: mmap() failed" << std::endl;
            close(fd);
            exit(1);
        }
        // Continuous conversion on all channels (write 1 to the CH1 register)
        *(volatile unsigned int *)(pBase + ADC_OFF + 0x4) = 1;
        usleep(1000);
    }

    ~AdcReader()
    {
        munmap(pBase, LW_SPAN);
        close(fd);
    }

    // Raw 12-bit value (0 to 4095) of channel 0 to 7
    unsigned int read(unsigned int channel)
    {
        return *(volatile unsigned int *)(pBase + ADC_OFF + 4 * (channel & 0x7)) & 0xFFF;
    }
};

#endif
