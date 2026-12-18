/*!
 *  @file       link.hpp
 *  Project     Arduino Library API interface for uMODULAR projects
 *  @brief      uLink brain side: remote uMODULAR modules as ordinary din/dout/ain ports
 *  @version    0.1.0
 *  @author     Romulo Silva
 *  @date       18/12/26
 *  @license    MIT - (c) 2026 - Romulo Silva - contact@midilab.co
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
 *
 * One module, two roles, picked at init:
 *
 * Brain (uCtrl.initLink): remote modules are plugged into the port drivers the
 * same way a pin or a shift register is, numbered after the local ports:
 *
 *   uCtrl.initLink(&Wire, I2C_A_IRQ);                       // bus 0
 *   uCtrl.initDin(&SPI, 2);  uCtrl.din->plugSR(2);           // local ports 0..15
 *   uCtrl.din->plugLink(LINK_TRACK_STRIP, 24);               // remote ports 16..39
 *   uCtrl.dout->plugLink(LINK_TRACK_STRIP, 24, 32);          // led params 32..55
 *   uCtrl.init();                                            // enumerates the bus
 *
 *   Ports are reserved even when the module is missing, so an app's port
 *   numbering never shifts. Remote din/ain events reach the same callbacks,
 *   page and device handlers as local ones, from run().
 *
 *   ESP32: one FreeRTOS task per bus, woken by the falling edge of the bus IRQ
 *   line and every linkPeriodMs otherwise. Other platforms: from run().
 *
 * Expander (uCtrl.initLinkNode): the board answers on the bus as a uLink node
 * and publishes its local ports as parameters:
 *
 *   uCtrl.initLinkNode(&Wire, IRQ_PIN, LINK_TRACK_STRIP);
 *   ...init din/dout/ain as usual...
 *   uCtrl.link->exportDin(0);      // buttons -> params 0.., events to the brain
 *   uCtrl.link->exportDout(32);    // params 32.. -> leds, written by the brain
 *   uCtrl.init();
 *
 * The bus (pins, clock, a finite Wire timeout on a brain) is set up by the app.
 */

#ifndef __U_CTRL_LINK_HPP__
#define __U_CTRL_LINK_HPP__

#include <Arduino.h>
#include <Wire.h>
#include "uLink/hal/arduino/ULinkWire.hpp"

#if defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#define LINK_USE_TASK
#endif

namespace uctrl { namespace module {

// module ids: vendor << 16 | module_type (see uLink/MODULES.md)
#define LINK_MODULE(vendor, type)	(((uint32_t)(vendor) << 16) | (uint16_t)(type))
#define LINK_VENDOR_UMODULAR		0x0001
#define LINK_TRACK_STRIP			LINK_MODULE(LINK_VENDOR_UMODULAR, 0x0010)
#define LINK_GATE16					LINK_MODULE(LINK_VENDOR_UMODULAR, 0x0020)
#define LINK_CV16					LINK_MODULE(LINK_VENDOR_UMODULAR, 0x0021)
#define LINK_CV8GATE8				LINK_MODULE(LINK_VENDOR_UMODULAR, 0x0022)

#if !defined(LINK_MAX_BUSES)
#define LINK_MAX_BUSES		2
#endif
#if !defined(LINK_MAX_NODES)
#define LINK_MAX_NODES		16		// per bus (ARCHITECTURE: <=6 on I2C-A, <=16 on I2C-B)
#endif
#if !defined(LINK_MAX_PLUGS)
#define LINK_MAX_PLUGS		12
#endif
#define LINK_PLUG_MAX_PORTS	32		// one SET (ULINK_SET_MAX) per plug
#define LINK_EVENT_QUEUE_SIZE	32
#if !defined(LINK_MAX_GROUPS)
#define LINK_MAX_GROUPS		8		// expander parameter groups
#endif

typedef enum {
	LINK_DIN = 0,
	LINK_DOUT,
	LINK_AIN,
	LINK_RAW	// queue only: an event no plug claims
} LINK_KIND;

typedef struct
{
	uint32_t module;		// LINK_MODULE(vendor, type)
	uint8_t bus;
	uint8_t nth;			// 0 = first module of that kind on the bus
	uint8_t first_id;		// first parameter id
	uint8_t count;			// ports == parameters
	uint8_t kind;			// LINK_KIND
	uint8_t offset;			// first port, relative to the driver's link ports
	int8_t node;			// node table index, -1 = not present
	uint8_t latched;		// parameters are LATCHED
	uint16_t min, max;		// from PARAM_DESC
	// dout plugs
	volatile uint16_t * value;
	volatile uint32_t dirty;
	// din plugs: pressed bits for getDataRaw()
	volatile uint32_t state;
} LINK_PLUG;

typedef struct
{
	uint8_t kind;			// LINK_DIN / LINK_AIN: port is the driver offset; LINK_RAW: port is the param id
	uint8_t bus;
	uint8_t node;
	uint8_t port;
	uint16_t value;
	uint32_t t_us;
} LINK_EVENT_QUEUE_DATA;

typedef struct
{
	volatile LINK_EVENT_QUEUE_DATA event[LINK_EVENT_QUEUE_SIZE];
	volatile uint8_t head;
	volatile uint8_t tail;
	volatile uint16_t drops;
} LINK_EVENT_QUEUE;

class Link
{
	public:

		Link();
		~Link();

		// ---- brain role ----
		// returns the bus index, -1 when out of buses. irq_pin -1 = polled bus
		int8_t addBus(TwoWire * wire, int8_t irq_pin = -1);
		// enumerate every bus, resolve plugs, enable notifications, start the bus tasks
		void init();
		// re enumerate (blocking, loop context only): hot plugged modules
		int rescan(uint8_t bus = 0);

		// called by din/dout/ain plugLink(); returns false when the plug table is full
		bool plug(uint8_t kind, uint8_t offset, uint32_t module, uint8_t count, uint8_t first_id, uint8_t nth, uint8_t bus);

		// one service step for a bus: read pending events, flush outputs
		void service(uint8_t bus);
		void service();

		// port driver hooks
		void write(uint8_t offset, uint16_t value);		// dout link port
		void writeAll(uint16_t value);
		int8_t readRaw(uint8_t offset);					// din link port, 1 pressed, -1 unknown
		bool popEvent(LINK_EVENT_QUEUE_DATA * event);	// run() drains this
		uint32_t eventTime() { return _event_time; }	// edge time (micros()) of the event in dispatch
		void setEventTime(uint32_t t) { _event_time = t; }

		// LATCHED outputs: by default a flush that touched latched parameters
		// sends LATCH right away. Turn it off to latch in sync with something else.
		void setAutoLatch(bool on) { _auto_latch = on; }
		int latch(uint8_t bus = 0, uint8_t group = 0xFF);
		int transport(uint8_t bus, uint8_t state);

		// raw access, for parameters no plug covers
		int8_t find(uint32_t module, uint8_t nth = 0, uint8_t bus = 0);
		int set(uint8_t bus, uint8_t node, uint8_t id, uint16_t value);
		int set(uint8_t bus, uint8_t node, uint8_t id, const uint16_t * values, uint8_t count);
		int get(uint8_t bus, uint8_t node, uint8_t id, uint16_t * values, uint8_t count = 1);
		int desc(uint8_t bus, uint8_t node, uint8_t group, ulink_desc_t * d);
		int flash(uint8_t bus, uint8_t node, const uint8_t * header, ulink_image_read_t read, void * src,
		          ulink_progress_cb_t progress = nullptr, void * user = nullptr);
		ulink::Host * host(uint8_t bus) { return bus < _buses ? &_bus[bus]->host : nullptr; }
		uint8_t buses() { return _buses; }

		// events no plug claims, called from run(): (bus, node, param id, value)
		void (*callback)(uint8_t bus, uint8_t node, uint8_t id, uint16_t value) = nullptr;
		void setCallback(void (*action_callback)(uint8_t bus, uint8_t node, uint8_t id, uint16_t value)) {
			callback = action_callback;
		}

		// tuning
		uint8_t linkPeriodMs = 1;		// idle wake period of a bus task / output flush rate
		uint8_t pollPeriodMs = 5;		// event poll period of a bus without IRQ line
		uint8_t taskPriority = 10;		// realtime bus (bus 0); others run at taskPriority - 5
		uint8_t taskCore = 0;

		// diagnostics
		uint16_t errors() { return _errors; }
		uint16_t drops() { return _queue != nullptr ? _queue->drops : 0; }

		// ---- expander role ----
		// module: LINK_MODULE(vendor, type). irq_pin -1: no IRQ line (brain polls)
		bool initNode(TwoWire * wire, int8_t irq_pin, uint32_t module, uint8_t hw_rev = 1,
		              uint8_t fw_major = 0, uint8_t fw_minor = 1, uint8_t fw_patch = 0);
		// publish every local port of a driver from first_id on. ids < 64, no overlaps
		bool exportDin(uint8_t first_id = 0);
		bool exportDout(uint8_t first_id = 32);
		bool exportAin(uint8_t first_id = 16);
		// custom parameters (LFO rate, DAC channel...): type ULINK_T_*, flags ULINK_P_*
		// note: Arduino Wire targets don't receive the general call, so LATCHED
		// parameters never go live on them. use the bare metal PY32 port for those
		bool param(uint8_t first_id, uint8_t count, uint8_t type, uint8_t flags,
		           uint16_t min, uint16_t max, const char * name);
		void post(uint8_t id, uint16_t value);		// a custom parameter changed: event to the brain
		uint16_t value(uint8_t id);					// last value of a parameter
		// 12 byte unique id. read from the chip when it has one(STM32/PY32 UID_BASE,
		// RP2040, ESP32 MAC); call before uCtrl.init() on chips without one
		void setUid(const uint8_t * uid);
		// the brain wrote a parameter no export covers, called from run()
		void (*writeCallback)(uint8_t id, uint16_t value) = nullptr;
		void setWriteCallback(void (*action_callback)(uint8_t id, uint16_t value)) {
			writeCallback = action_callback;
		}
		bool isNode() { return _node != nullptr; }
		// ports a driver actually exports (0: not exported, or its ids collided with a param())
		uint8_t exported(uint8_t kind) { return _setup != nullptr && kind <= LINK_AIN ? _setup->count[kind] : 0; }
		uint8_t address() { return _node != nullptr ? _node->address() : 0; }

		// run() hooks
		void exportEvent(uint8_t kind, uint8_t port, uint16_t value);
		void processNode();

		// internals, public for the C callbacks
		struct Bus {
			ulink::HostN<LINK_MAX_NODES> host;
			ulink::WireBus wire;
			uint8_t index;
			uint32_t last_poll;
#if defined(LINK_USE_TASK)
			TaskHandle_t task = nullptr;
			SemaphoreHandle_t lock = nullptr;
#endif
		};
		// brain, allocated by addBus()/plug() only
		Bus * _bus[LINK_MAX_BUSES];
		uint8_t _buses = 0;
		LINK_PLUG * _plug = nullptr;
		uint8_t _plugs = 0;
		LINK_EVENT_QUEUE * _queue = nullptr;
		// expander, allocated by initNode() only
		ulink::Node * _node = nullptr;
		struct NodeSetup {
			TwoWire * wire;
			int8_t irq_pin;
			ulink_identity_t ident;
			bool uid_set;
			ulink_desc_t groups[LINK_MAX_GROUPS];
			uint8_t ngroups;
			int16_t first[3];	// LINK_DIN, LINK_DOUT, LINK_AIN export first id, -1 none
			uint8_t count[3];
		} * _setup = nullptr;
		bool addGroup(uint8_t first_id, uint8_t count, uint8_t type, uint8_t flags,
		              uint16_t min, uint16_t max, const char * name);
		bool exportPorts(uint8_t kind, uint8_t first_id);
		void initNodeStart();
		volatile uint32_t _event_time = 0;
		volatile uint16_t _errors = 0;
		bool _auto_latch = true;
		bool _started = false;

		void onEvent(Bus * bus, uint8_t node, uint8_t id, uint16_t value, uint32_t t_us);
		void resolve(uint8_t bus);
		bool flush(Bus * bus);
		bool lock(uint8_t bus);
		void unlock(uint8_t bus);
		void push(uint8_t kind, uint8_t bus, uint8_t node, uint8_t port, uint16_t value, uint32_t t_us);
};

} }

#endif
