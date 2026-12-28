#include <stdio.h>
#include <unistd.h>
#include <stdlib.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <iostream>
using namespace std;

// Physical base address of FPGA Devices
const unsigned int LW_BRIDGE_BASE = 0xFF200000; // Base offset

// Length of memory-mapped IO window
const unsigned int LW_BRIDGE_SPAN = 0x00200000; // Address map size

// Cyclone V FPGA device addresses
const unsigned int LEDR_BASE = 0x00000000; // Leds offset
const unsigned int SW_BASE = 0x00000040; // Switches offset
const unsigned int KEY_BASE = 0x00000050; // Push buttons offset
const unsigned int JP1_OFFSET = 0x00000070; // JP1 offset
const unsigned int ADC_OFFSET = 0x0001000; // ADC offset

const unsigned int SOUND_THRESHOLD = 91; //idle ADC value
/**
 * DE1SoCfpga: handles access to the FPGA's memory-mapped I/O.
 * The constructor and destructor do the work of Initialize() and
 * Finalize(). pBase and fd are private members, so they no longer have
 * to be passed between functions.
 */
class DE1SoCfpga
{
    char *pBase; // virtual address where the I/O is mapped
    int fd;      // file descriptor returned by open()

public:
    /**
     * Constructor (replaces Initialize())
     * Opens access to physical memory /dev/mem
     * Maps memory into virtual address space
     */
    DE1SoCfpga()
    {
        // Open /dev/mem to give access to physical addresses
        fd = open( "/dev/mem", (O_RDWR | O_SYNC));
        if (fd == -1) // check for errors in opening /dev/mem
        {
            cout << "ERROR: could not open /dev/mem..." << endl;
            exit(1);
        }

        pBase = (char *)mmap (NULL, LW_BRIDGE_SPAN, (PROT_READ | PROT_WRITE),
                              MAP_SHARED, fd, LW_BRIDGE_BASE);
        if (pBase == MAP_FAILED) // check for errors
        {
            cout << "ERROR: mmap() failed..." << endl;
            close (fd); // close memory before exiting
            exit(1); // Returns 1 to the operating system;
        }
    }

    ~DE1SoCfpga()
    {
        if (munmap (pBase, LW_BRIDGE_SPAN) != 0)
        {
            cout << "ERROR: munmap() failed..." << endl;
            exit(1);
        }
        close (fd); // close memory
    }

    void RegisterWrite(unsigned int offset, int value)
    {
        * (volatile unsigned int *)(pBase + offset) = value;
    }


    int RegisterRead(unsigned int offset)
    {
        return * (volatile unsigned int *)(pBase + offset);
    }
};

//   0x8 .. 0x1C  read: channels 2 to 7
class AdcPort
{
    DE1SoCfpga &fpga;
    unsigned int off;

public:
    AdcPort(DE1SoCfpga &board, unsigned int offset) : fpga(board), off(offset)
    {
        fpga.RegisterWrite(off + 0x4, 1);   // keep converting all channels continuously
        usleep(1000);                       // give the first conversion time to finish
    }

    // Raw 12-bit result (0 to 4095) for channel 0 to 7
    unsigned int readRaw(unsigned int channel)
    {
        return fpga.RegisterRead(off + 4 * (channel & 0x7)) & 0xFFF;
    }
};

// One bit of a parallel port (JP1 / JP2 ports are bidirectional)
//   offset 0x0  data       offset 0x4  direction (1 = output)
class PioPin
{
    static const unsigned int REG_DATA = 0x0;
    static const unsigned int REG_DIR  = 0x4;

    DE1SoCfpga &fpga;
    unsigned int off;
    unsigned int mask;
    unsigned int shadow;   // last value written to the data register

public:
    PioPin(DE1SoCfpga &board, unsigned int offset, unsigned int bit)
        : fpga(board), off(offset), mask(1u << bit), shadow(0) {}

    void setOutput(bool output)
    {
        unsigned int dir = fpga.RegisterRead(off + REG_DIR);
        dir = output ? (dir | mask) : (dir & ~mask);
        fpga.RegisterWrite(off + REG_DIR, dir);
    }

    // Uses the shadow copy, because reading the data register returns
    // the pin levels, not what was last written
    void write(bool high)
    {
        shadow = high ? (shadow | mask) : (shadow & ~mask);
        fpga.RegisterWrite(off + REG_DATA, shadow);
    }

    bool readPin()
    {
        return (fpga.RegisterRead(off + REG_DATA) & mask) != 0;
    }
};

/*
int main()
{
    DE1SoCfpga fpga;
    AdcPort adc(fpga, ADC_OFFSET);
    PioPin gate(fpga, JP1_OFFSET, 1);   // bit 1 of the JP1 port = GPIO_0[1]

    gate.setOutput(false);

    // Demo: GPIO_0[1] goes high when ADC_IN1 is above half scale
    for (int i = 0; i < 100; ++i)
    {
        unsigned int raw = adc.readRaw(1);   // ADC_IN1
        bool level = gate.read(raw);

        cout << "front = " << raw << " / 4095   Gate = "
             << (level ? "SOUND" : "quiet") << endl;
        usleep(100000);  // 100 ms
    }

    gate.write(false);
    return 0;
}
*/

int main()
{
    DE1SoCfpga fpga;
    AdcPort adc(fpga, ADC_OFFSET);

    // Calibrate for 3 seconds in the normal room noise (no claps).
    // Calibrate 3 s: collect samples, use the 90th percentile as "room noise"
    unsigned int samples[300];
    for (int i = 0; i < 300; ++i)
    {
        samples[i] = adc.readRaw(1);
        usleep(10000);
    }
    // simple sort
    for (int i = 0; i < 299; ++i)
        for (int j = i + 1; j < 300; ++j)
            if (samples[j] < samples[i])
            { unsigned int t = samples[i]; samples[i] = samples[j]; samples[j] = t; }

    unsigned int ambient = samples[269];            // 90th percentile
    const unsigned int ON_LEVEL  = ambient + 60;
    const unsigned int OFF_LEVEL = ambient + 20;
    cout << "ambient(p90) = " << ambient
         << "  on > " << ON_LEVEL << endl;

    bool sound = false;
    while (true)
    {
        unsigned int v = adc.readRaw(1);
        if (!sound && v > ON_LEVEL)  { sound = true;  cout << "SOUND  (" << v << ")" << endl; }
        if (sound  && v < OFF_LEVEL) { sound = false; cout << "quiet" << endl; }
        usleep(10000);
    }
    return 0;
}



