/*!
 *  @file       uCtrl.h
 *  Project     Arduino Library API interface for uMODULAR projects
 *  @brief      ...
 *  @version    1.1.0
 *  @author     Romulo Silva
 *  @date       30/10/22
 *  @license    MIT - (c) 2022 - Romulo Silva - contact@midilab.co
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included
 * in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS
 * OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */

#ifndef __U_CTRL_H__
#define __U_CTRL_H__

#include <Arduino.h>
#include <SPI.h>

// comment any non used module to reduce code size.
//
// Or leave this file untouched and pick the modules from build flags: define
// UCTRL_CUSTOM_MODULES plus the USE_*_MODULE you want, e.g. for an expander
//   -DUCTRL_CUSTOM_MODULES -DUSE_DIN_MODULE -DUSE_DOUT_MODULE -DUSE_LINK_MODULE
#if !defined(UCTRL_CUSTOM_MODULES)
#define USE_OLED_MODULE
#define USE_MIDI_MODULE
#define USE_DOUT_MODULE
#define USE_DIN_MODULE
#define USE_AIN_MODULE
#define USE_TOUCH_MODULE
//#define USE_RAM_MODULE
#define USE_STORAGE_MODULE
#define USE_SDCARD_MODULE
#define USE_PAGE_MODULE
#define USE_PAGE_MODULE_COMPONENT
//#define USE_DEVICE_MODULE
// uMODULAR modules over I2C (uLink), off by default. A brain uses remote
// modules as din/dout/ain ports, an expander publishes its own ports.
// it can also come from a build flag: -DUSE_LINK_MODULE
//#define USE_LINK_MODULE
#endif // !defined(UCTRL_CUSTOM_MODULES)

// For serial print of any ISR processing overflow
//#define DEBUG_HANDLER
//#define TOUCH_DEBUG_HANDLER 

// modules classes includes
#if defined(USE_OLED_MODULE)
#include "module/oled/oled.hpp"
#endif

#if defined(USE_MIDI_MODULE)
#include "module/midi/midi.hpp"
#endif

#if defined(USE_DOUT_MODULE)
// dout 595 or single output for arduino only
#include "module/dout/dout.hpp"
#endif

#if defined(USE_DIN_MODULE)
#include "module/din/din.hpp"
#endif

#if defined(USE_AIN_MODULE)
#include "module/ain/ain.hpp"
#endif

#if defined(USE_TOUCH_MODULE)
#include "module/touch/touch.hpp"
#endif

#if defined(USE_RAM_MODULE)
#include "module/ram/ram.hpp"
#endif

#if defined(USE_STORAGE_MODULE)
#include "module/storage/storage.hpp"
#endif

#if defined(USE_SDCARD_MODULE)
#include "module/sdcard/sdcard.hpp"
#endif

#if defined(USE_PAGE_MODULE)
#include "module/page/page.hpp"
#endif

#if defined(USE_DEVICE_MODULE)
#include "module/device/device.hpp"
#endif

#if defined(USE_LINK_MODULE)
#include "module/link/link.hpp"
#endif

// tools
#define BLINK_TIME 250

namespace uctrl {

typedef struct
{
	uint16_t port;
	uint16_t value;
} EVENT_QUEUE_DATA;

typedef struct
{
	volatile EVENT_QUEUE_DATA event[8];
	volatile uint8_t head;
	volatile uint8_t tail;
	uint8_t size; //of the buffer
} EVENT_QUEUE;

class uCtrlClass
{

  public:

	uCtrlClass();
	~uCtrlClass();

	//
	// Grab config data and create all memory data layout
	//
	void init();

	//
	// modules access
	//
#if defined(USE_RAM_MODULE)
	// external ram module
	bool initRam(SPIClass * device, uint8_t chip_select = 2, bool is_shared = false);
	uctrl::module::Ram * ram = nullptr;
#endif

#if defined(USE_STORAGE_MODULE)
	// generic storage module for epprom and sdcard
	bool initStorage(SPIClass * spi_device = nullptr, bool is_shared = false);
	uctrl::module::Storage * storage = nullptr;
#endif

#if defined(USE_OLED_MODULE)
	// oled module
#if defined(USE_OLED_U8G2)
	bool initOled(U8G2 * display);
#else // defined(USE_OLED_U8G2)
	bool initOled(U8X8 * display);
#endif // defined(USE_OLED_U8G2)

//#if defined(USE_EXT_RAM)
//#if defined(USE_DEVICE)
	void processDisplay();
//#endif // defined(USE_DEVICE)
//#endif // defined(USE_EXT_RAM)
	uctrl::module::Oled * oled = nullptr;
#endif

#if defined(USE_MIDI_MODULE)
	// midi module
	bool initMidi();
	uctrl::module::Midi * midi = nullptr;
#endif

#if defined(USE_DOUT_MODULE)
	// dout module
	bool initDout(SPIClass * spi_device = nullptr, uint8_t latch_pin = 2);
	uctrl::module::Dout * dout = nullptr;
#endif

#if defined(USE_DIN_MODULE)
	// din module
	bool initDin(SPIClass * spi_device = nullptr, uint8_t latch_pin = 2);
	uctrl::module::Din * din = nullptr;
#endif

#if defined(USE_AIN_MODULE)
	// ain module
	bool initAin(int8_t pin1 = -1, int8_t pin2 = -1, int8_t pin3 = -1, int8_t pin4 = -1);
	void processAin();
	uctrl::module::Ain * ain = nullptr;
    volatile EVENT_QUEUE _ain_event_queue;
	uint8_t _ain_port_read = 0;
#endif

#if defined(USE_TOUCH_MODULE)
	// capacitive touch module
	bool initCapTouch(int8_t pin1 = -1, int8_t pin2 = -1, int8_t pin3 = -1, int8_t pin4 = -1);
	uctrl::module::CapTouch * touch = nullptr;
#endif

#if defined(USE_AIN_MODULE) && defined(USE_TOUCH_MODULE)
	// ain and touch sharing the same mux control lines?
	// auto detected at init() from the pins the port header registered and when
	// true uCtrl takes over the pre select of the next mux port after every read
	bool _shared_mux_ctrl = false;
	void preSelectSharedMuxNext();
#endif

#if defined(USE_SDCARD_MODULE)
	// sdcard module
	bool initSdCard(SPIClass * spi_device = nullptr, uint8_t chip_select = 2, bool is_shared = false);
	uctrl::module::SdCard * sdcard = nullptr;
#endif

#if defined(USE_PAGE_MODULE)
	// page module
	bool initPage(uint8_t pages_size);
	void processPage();
	uctrl::module::Page * page = nullptr;
#endif

#if defined(USE_DEVICE_MODULE)
	// device module
	bool initDevice(uint8_t device_number, uint16_t event_buffer_size, uint8_t sysex_buffer_size = 0, uint16_t device_label_buffer_size = 0);
	uctrl::module::Device * device = nullptr;
#endif

#if defined(USE_LINK_MODULE)
	// uLink bus: call once per I2C bus, first the realtime one (I2C-A), before
	// any plugLink(). The bus must already be begun. irq_pin -1 = polled bus.
	// returns the bus index, -1 on error
	int8_t initLink(TwoWire * wire, int8_t irq_pin = -1);
	// or: this board is an expander. module: LINK_MODULE(vendor, type)
	// then link->exportDin()/exportDout()/exportAin()/param() before init()
	bool initLinkNode(TwoWire * wire, int8_t irq_pin, uint32_t module, uint8_t hw_rev = 1,
	                  uint8_t fw_major = 0, uint8_t fw_minor = 1, uint8_t fw_patch = 0);
	uctrl::module::Link * link = nullptr;
#endif

	//
	// Registred Ports query
	//
	uint8_t getOutputPorts();
	uint8_t getAnalogPorts();
	uint8_t getDigitalPorts();

	// runtime handler
	void run();

	void setLoopCallback(void (*callback)()) {
		loopCallback = callback;
	}

	void setOn250usCallback(void (*callback)()) {
		on250usCallback = callback;
	}

	void setOn1msCallback(void (*callback)()) {
		on1msCallback = callback;
	}

	void (*loopCallback)();
	void (*on250usCallback)();
	void (*on1msCallback)();

	// frequency setup for ISR controlled resources and processing
	// multiple of base frequency (250us or 1ms)
	uint8_t ms1Frequency = 4; // 1ms
	uint8_t dinFrequency = 8; // 2ms
	// 1ms period: 32 touch channels / burst 8 = 4 shots = ~4ms full pass
	uint8_t touchFrequency = 4; // 1ms
	uint8_t doutFrequency = 20; // 5ms
	// pots: 32 mux channels swept at 1ms = 32ms full pass, plenty for pots,
	// and it keeps tick headroom for touch/din (one task runs per 250us tick)
	uint8_t ainFrequency = 4; // 1ms

	// event dispatch shared by local and remote (uLink) ports, run() context
	void dispatchDigital(uint8_t port, uint16_t value, void (*callback)(uint8_t, uint16_t), bool & discard_ain_data);
	void dispatchAnalog(uint8_t port, uint16_t value, bool & discard_ain_data);
#if defined(USE_LINK_MODULE)
	void processLink(bool & discard_ain_data);
#endif
};

}

extern uctrl::uCtrlClass uCtrl;

#endif // __U_CTRL_H__
